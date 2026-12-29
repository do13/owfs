/*
    OWFS -- One-Wire filesystem
    OWHTTPD -- One-Wire Web Server
    Released under the GPL
    See the header file: ow.h for full attribution
    1wire/iButton system from Dallas Semiconductor
*/

/* USB serial bus master hotplug monitor
 *
 * This "adapter" is a thread that periodically looks at the USB serial
 * ports of the system (Linux sysfs: /sys/class/tty/ttyUSB* and ttyACM*).
 * The device node is found by its device number, so it may have another
 * name than the tty (e.g. /dev/ttyPBM0 in a container).
 *
 * Bus masters that can be identified unambiguously by their USB descriptor
 * (VID:PID plus manufacturer/product strings) are detected and added while
 * the program runs. When the USB device disappears, the port and all of its
 * channels are removed again.
 *
 * On Linux the thread also listens to the kernel's uevents (netlink): a tty
 * that appears or disappears triggers a scan right away, so a bus master is
 * removed before requests run into timeouts. The periodic scan stays, for
 * systems without uevents (e.g. containers) and because the device node may
 * not be ready yet when the event comes.
 *
 * Invoked by --usbserial=scan or --usbserial=scan:<seconds>
 * (--pbm=scan is an alias)
 *
 * Note: many USB serial bus masters use the generic FTDI VID:PID, so the
 * VID:PID alone is NOT enough. Entries in the table below should also check
 * the manufacturer and/or product string.
 */

#include <config.h>
#include "owfs_config.h"
#include "ow.h"
#include "ow_connection.h"

#ifdef __linux__

#include <dirent.h>
#include <sys/socket.h>
#include <linux/netlink.h>

static const char tty_class_dir[] = "/sys/class/tty" ;
static char devices_dir[PATH_MAX] = "/sys/devices" ;
#define USB_STRING_LEN  128

/* Known USB serial bus masters */
struct usbserial_id {
	unsigned int vid ;
	unsigned int pid ;
	const char * manufacturer ;   // substring(s), case insensitive, alternatives separated by '|', NULL = don't care
	const char * product_prefix ; // prefix, case insensitive, NULL = don't care
	enum bus_mode busmode ;
	const char * name ;
	GOOD_OR_BAD (*detect)(struct port_in * pin) ; // opens and sets up the bus master
} ;

static const struct usbserial_id usbserial_table[] = {
	// ElabNET Power Bus Master (FTDI FT-X with custom strings)
	// USB descriptor: manufacturer "Elaborated Networks GmbH", product "PBM01-USB", serial "BM_xxxxxxxx"
	{ 0x0403, 0x6015, "Elaborated Networks|ElabNET", "PBM", bus_pbm, "PBM", PBM_detect, },
} ;
#define USBSERIAL_TABLE_SIZE ( sizeof(usbserial_table) / sizeof(usbserial_table[0]) )

/* One USB serial port found in sysfs */
struct usbserial_found {
	char devnode[PATH_MAX] ;   // e.g. /dev/ttyUSB0
	char key[PATH_MAX] ;       // unique identity of the physical device instance
	const struct usbserial_id * id ;
} ;

/* List of keys seen in one scan */
struct usbserial_keylist {
	char ** keys ;
	int count ;
	int allocated ;
} ;

static void USBSerial_monitor_close(struct connection_in *in);
static GOOD_OR_BAD usbserial_monitor_in_use(const struct connection_in * in_selected) ;
static void * USBSerial_monitor_loop( void * v );
static void USBSerial_scan(void) ;
static FILE_DESCRIPTOR_OR_ERROR uevent_open(void) ;
static int uevent_tty_changed( FILE_DESCRIPTOR_OR_ERROR fd ) ;
static GOOD_OR_BAD USBSerial_examine( const char * ttyname, struct usbserial_found * found ) ;
static GOOD_OR_BAD read_sysfs_string( const char * dir, const char * attr, char * buf, size_t len ) ;
static GOOD_OR_BAD read_sysfs_hex( const char * dir, const char * attr, unsigned int * value ) ;
static GOOD_OR_BAD USBSerial_devnode( const char * ttyname, char * devnode, size_t len ) ;
static int devnode_matches( const char * path, dev_t rdev ) ;
static const struct usbserial_id * USBSerial_match( const char * usbdir ) ;
static int string_contains_any( const char * haystack, const char * alternatives ) ;
static GOOD_OR_BAD USBSerial_known( const struct usbserial_found * found ) ;
static void USBSerial_add( const struct usbserial_found * found ) ;
static void USBSerial_remove_missing( const struct usbserial_keylist * kl ) ;
static GOOD_OR_BAD USBSerial_nomatch( struct port_in * trial, struct port_in * existing ) ;
static void keylist_add( struct usbserial_keylist * kl, const char * key ) ;
static int keylist_has( const struct usbserial_keylist * kl, const char * key ) ;
static void keylist_free( struct usbserial_keylist * kl ) ;
static void keylist_remove( struct usbserial_keylist * kl, const char * key ) ;
static void keylist_keep( struct usbserial_keylist * kl, const struct usbserial_keylist * keep ) ;

/* Devices that could not be added yet (no access, detection failed).
 * They are retried at every scan, but reported at CONNECT level only the
 * first time. Used by the monitor thread only. */
static struct usbserial_keylist failed_devices = { NULL, 0, 0, } ;

#define USBSERIAL_LOG(first, ...) \
	do { if (first) { LEVEL_CONNECT(__VA_ARGS__) ; } else { LEVEL_DEBUG(__VA_ARGS__) ; } } while (0)

/* Device-specific functions */
GOOD_OR_BAD USBSerial_monitor_detect(struct port_in *pin)
{
	struct connection_in * in = pin->first ;
	struct address_pair ap ;
	pthread_t thread ;

	{
		// compare against resolved paths later
		char resolved[PATH_MAX] ;
		if ( realpath( devices_dir, resolved ) != NULL ) {
			snprintf( devices_dir, sizeof(devices_dir), "%s", resolved ) ;
		}
	}

	/* init_data has form "scan" or "scan:15" (15 seconds) */
	in->master.usbserial_monitor.scan_interval = DEFAULT_USBSERIAL_SCAN_INTERVAL ;
	Parse_Address( pin->init_data, &ap ) ;
	if ( ap.entries == 2 && ap.second.type == address_numeric && ap.second.number > 0 ) {
		in->master.usbserial_monitor.scan_interval = ap.second.number ;
	}
	Free_Address( &ap ) ;

	pin->type = ct_none ;

	SAFEFREE(DEVICENAME(in)) ;
	DEVICENAME(in) = owstrdup("USB serial bus monitor") ;

	pin->file_descriptor = FILE_DESCRIPTOR_BAD;
	in->iroutines.detect = USBSerial_monitor_detect;
	in->Adapter = adapter_usbserial_monitor;
	in->iroutines.reset = NO_RESET_ROUTINE;
	in->iroutines.next_both = NO_NEXT_BOTH_ROUTINE;
	in->iroutines.PowerByte = NO_POWERBYTE_ROUTINE;
	in->iroutines.ProgramPulse = NO_PROGRAMPULSE_ROUTINE;
	in->iroutines.sendback_data = NO_SENDBACKDATA_ROUTINE;
	in->iroutines.sendback_bits = NO_SENDBACKBITS_ROUTINE;
	in->iroutines.select = NO_SELECT_ROUTINE;
	in->iroutines.select_and_sendback = NO_SELECTANDSENDBACK_ROUTINE ;
	in->iroutines.set_config = NO_SET_CONFIG_ROUTINE;
	in->iroutines.get_config = NO_GET_CONFIG_ROUTINE;
	in->iroutines.reconnect = NO_RECONNECT_ROUTINE;
	in->iroutines.close = USBSerial_monitor_close;
	in->iroutines.verify = NO_VERIFY_ROUTINE ;
	in->iroutines.flags = ADAP_FLAG_sham;
	in->adapter_name = "USB serial scan";
	pin->busmode = bus_usbserial_monitor ;

	Init_Pipe( in->master.usbserial_monitor.shutdown_pipe ) ;
	if ( pipe( in->master.usbserial_monitor.shutdown_pipe ) != 0 ) {
		ERROR_DEFAULT("Cannot allocate a shutdown pipe. The program shutdown may be messy");
		Init_Pipe( in->master.usbserial_monitor.shutdown_pipe ) ;
	}

	if ( BAD( usbserial_monitor_in_use(in) ) ) {
		LEVEL_CONNECT("Second call for USB serial scanning ignored") ;
		return gbBAD ;
	}

	if ( pthread_create(&thread, DEFAULT_THREAD_ATTR, USBSerial_monitor_loop, (void *) in) != 0 ) {
		ERROR_CALL("Cannot create the USB serial monitoring thread");
		return gbBAD ;
	}

	LEVEL_CONNECT("USB serial bus master monitor started (interval %d s)", in->master.usbserial_monitor.scan_interval) ;
	return gbGOOD ;
}

static GOOD_OR_BAD usbserial_monitor_in_use(const struct connection_in * in_selected)
{
	struct port_in * pin ;

	for ( pin = Inbound_Control.head_port ; pin != NULL ; pin = pin->next ) {
		if ( pin->busmode != bus_usbserial_monitor ) {
			continue ;
		}
		if ( pin->first != in_selected ) {
			return gbBAD ;
		}
	}
	return gbGOOD;
}

static void USBSerial_monitor_close(struct connection_in *in)
{
	if ( FILE_DESCRIPTOR_VALID( in->master.usbserial_monitor.shutdown_pipe[fd_pipe_write] ) ) {
		ignore_result = write( in->master.usbserial_monitor.shutdown_pipe[fd_pipe_write],"X",1) ; //dummy payload
	}
	Test_and_Close_Pipe(in->master.usbserial_monitor.shutdown_pipe) ;
}

/* Delay after a uevent: unplugging sends several events, and udev needs a
 * moment to create the device node and set its permissions */
#define UEVENT_SETTLE_MS     300
/* Retries at short intervals after an event, while a device cannot be added */
#define UEVENT_RETRY_MS      1000
#define UEVENT_RETRIES       5

/* Milliseconds of a clock that does not jump with the wall time */
static long long monotonic_ms(void)
{
	struct timespec ts ;
	clock_gettime( CLOCK_MONOTONIC, &ts ) ;
	return (long long) ts.tv_sec * 1000 + ts.tv_nsec / 1000000 ;
}

static void * USBSerial_monitor_loop( void * v )
{
	struct connection_in * in = v ;
	FILE_DESCRIPTOR_OR_ERROR file_descriptor = in->master.usbserial_monitor.shutdown_pipe[fd_pipe_read] ;
	FILE_DESCRIPTOR_OR_ERROR uevent_fd = uevent_open() ;
	long long interval_ms = 1000LL * in->master.usbserial_monitor.scan_interval ;
	long long next_scan ;
	int retries = 0 ;

	DETACH_THREAD;

	// first scan right away (waits for the initial setup via MONITOR lock)
	USBSerial_scan() ;
	next_scan = monotonic_ms() + interval_ms ;

	do {
		fd_set readset;
		struct timeval tv ;
		int maxfd = file_descriptor ;
		int ready ;
		long long wait_ms = next_scan - monotonic_ms() ;

		// fixed points in time: other uevents must not postpone the scan
		if ( wait_ms < 0 ) {
			wait_ms = 0 ;
		}
		tv.tv_sec = wait_ms / 1000 ;
		tv.tv_usec = ( wait_ms % 1000 ) * 1000 ;

		FD_ZERO(&readset);
		if ( FILE_DESCRIPTOR_VALID( file_descriptor ) ) {
			FD_SET(file_descriptor, &readset);
		}
		if ( FILE_DESCRIPTOR_VALID( uevent_fd ) ) {
			FD_SET(uevent_fd, &readset);
			if ( uevent_fd > maxfd ) {
				maxfd = uevent_fd ;
			}
		}

		ready = select( maxfd+1, &readset, NULL, NULL, &tv ) ;
		if ( ready < 0 ) {
			if ( errno == EINTR ) {
				continue ;
			}
			break ; // error
		}
		if ( ready > 0 && FILE_DESCRIPTOR_VALID( file_descriptor ) && FD_ISSET( file_descriptor, &readset ) ) {
			break ; // shutdown
		}
		if ( ready > 0 ) {
			// uevent: collect the burst of events, scan when it settled
			if ( uevent_tty_changed( uevent_fd ) ) {
				long long settled = monotonic_ms() + UEVENT_SETTLE_MS ;
				if ( settled < next_scan ) {
					next_scan = settled ;
				}
				retries = UEVENT_RETRIES ;
				LEVEL_DEBUG("USB serial scan: tty added or removed") ;
			}
			continue ;
		}

		// timeout
		USBSerial_scan() ;
		if ( failed_devices.count == 0 ) {
			retries = 0 ; // nothing left to wait for
		}
		if ( retries > 0 ) {
			--retries ;
			next_scan = monotonic_ms() + UEVENT_RETRY_MS ;
		} else {
			next_scan = monotonic_ms() + interval_ms ;
		}
	} while (1) ;

	Test_and_Close( &uevent_fd ) ;
	return VOID_RETURN ;
}

/* Socket for the kernel's uevents. FILE_DESCRIPTOR_BAD if not available,
 * then only the periodic scan is used */
static FILE_DESCRIPTOR_OR_ERROR uevent_open(void)
{
	struct sockaddr_nl addr ;
	FILE_DESCRIPTOR_OR_ERROR fd = socket( AF_NETLINK, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, NETLINK_KOBJECT_UEVENT ) ;

	if ( FILE_DESCRIPTOR_NOT_VALID( fd ) ) {
		LEVEL_DEBUG("USB serial scan: no uevents (%s), scan only", strerror(errno) ) ;
		return FILE_DESCRIPTOR_BAD ;
	}
	memset( &addr, 0, sizeof(addr) ) ;
	addr.nl_family = AF_NETLINK ;
	addr.nl_groups = 1 ; // kernel events
	if ( bind( fd, (struct sockaddr *) &addr, sizeof(addr) ) != 0 ) {
		LEVEL_DEBUG("USB serial scan: no uevents (%s), scan only", strerror(errno) ) ;
		close( fd ) ;
		return FILE_DESCRIPTOR_BAD ;
	}
	LEVEL_DEBUG("USB serial scan: listening to uevents") ;
	return fd ;
}

/* Read all queued uevents. True if a tty was added or removed.
 * Kernel format: "action@devpath\0KEY=value\0..." */
static int uevent_tty_changed( FILE_DESCRIPTOR_OR_ERROR fd )
{
	char buf[8192] ;
	int changed = 0 ;

	while ( 1 ) {
		struct sockaddr_nl from ;
		socklen_t fromlen = sizeof(from) ;
		ssize_t len = recvfrom( fd, buf, sizeof(buf)-1, 0, (struct sockaddr *) &from, &fromlen ) ;
		char * p ;
		int is_tty = 0 ;
		int add_remove = 0 ;

		if ( len < 0 && errno == ENOBUFS ) {
			// the socket buffer overflowed, events were lost: scan to be sure
			changed = 1 ;
			continue ;
		}
		if ( len <= 0 ) {
			break ; // queue empty (EAGAIN) or error
		}
		if ( fromlen != sizeof(from) || from.nl_pid != 0 ) {
			continue ; // not from the kernel
		}
		buf[len] = '\0' ;
		for ( p = buf ; p < buf + len ; p += strlen(p) + 1 ) {
			if ( strcmp( p, "SUBSYSTEM=tty" ) == 0 ) {
				is_tty = 1 ;
			} else if ( strcmp( p, "ACTION=add" ) == 0 || strcmp( p, "ACTION=remove" ) == 0 ) {
				add_remove = 1 ;
			}
		}
		if ( is_tty && add_remove ) {
			changed = 1 ;
		}
	}
	return changed ;
}

/* One complete pass: remove vanished devices, then add new ones.
 * Removing first: a device replugged between two scans may get the same
 * tty name, and the old port must not reopen it while the new one is
 * detected */
static void USBSerial_scan(void)
{
	DIR * dir ;
	struct dirent * de ;
	struct usbserial_keylist present = { NULL, 0, 0, } ;
	struct usbserial_found * found = NULL ;
	int found_count = 0 ;
	int found_allocated = 0 ;
	int i ;

	dir = opendir( tty_class_dir ) ;
	if ( dir == NULL ) {
		LEVEL_DEBUG("Cannot open %s", tty_class_dir ) ;
		return ;
	}

	MONITOR_RLOCK ;

	while ( (de = readdir(dir)) != NULL ) {
		if ( strncmp( de->d_name, "ttyUSB", 6 ) != 0 && strncmp( de->d_name, "ttyACM", 6 ) != 0 ) {
			continue ;
		}
		if ( found_count >= found_allocated ) {
			int n = found_allocated ? 2 * found_allocated : 4 ;
			struct usbserial_found * f = owrealloc( found, n * sizeof(struct usbserial_found) ) ;
			if ( f == NULL ) {
				break ;
			}
			found = f ;
			found_allocated = n ;
		}
		if ( BAD( USBSerial_examine( de->d_name, &found[found_count] ) ) ) {
			continue ;
		}
		keylist_add( &present, found[found_count].key ) ;
		++found_count ;
	}
	closedir(dir) ;

	USBSerial_remove_missing( &present ) ;
	keylist_keep( &failed_devices, &present ) ; // forget failures of unplugged devices

	for ( i = 0 ; i < found_count ; ++i ) {
		if ( BAD( USBSerial_known( &found[i] ) ) ) {
			USBSerial_add( &found[i] ) ;
		}
	}

	MONITOR_RUNLOCK ;

	SAFEFREE( found ) ;
	keylist_free( &present ) ;
}

/* Look at /sys/class/tty/<ttyname> and find the USB device it belongs to */
static GOOD_OR_BAD USBSerial_examine( const char * ttyname, struct usbserial_found * found )
{
	char link[PATH_MAX] ;
	char usbdir[PATH_MAX] ;
	char serial[USB_STRING_LEN] = "" ;
	char devnum[USB_STRING_LEN] = "" ;
	char * slash ;
	const struct usbserial_id * id ;

	if ( snprintf( link, sizeof(link), "%s/%s/device", tty_class_dir, ttyname ) >= (int) sizeof(link) ) {
		return gbBAD ;
	}
	if ( realpath( link, usbdir ) == NULL ) {
		return gbBAD ; // virtual tty without device
	}

	// walk up the device path until the USB device directory (has idVendor)
	while ( 1 ) {
		char test[PATH_MAX+16] ;
		snprintf( test, sizeof(test), "%s/idVendor", usbdir ) ;
		if ( access( test, R_OK ) == 0 ) {
			break ;
		}
		slash = strrchr( usbdir, '/' ) ;
		if ( slash == NULL || slash == usbdir || strlen(usbdir) <= strlen(devices_dir) ) {
			return gbBAD ; // not a USB device
		}
		*slash = '\0' ;
	}

	id = USBSerial_match( usbdir ) ;
	if ( id == NULL ) {
		return gbBAD ;
	}

	read_sysfs_string( usbdir, "serial", serial, sizeof(serial) ) ;
	read_sysfs_string( usbdir, "devnum", devnum, sizeof(devnum) ) ;
	slash = strrchr( usbdir, '/' ) ;

	// devnum changes with every enumeration, the tty name may change after a replug
	// so a quick unplug/replug is still seen as a new device
	snprintf( found->key, sizeof(found->key), "%s|%s|%s|%s", slash ? slash+1 : usbdir, devnum, serial, ttyname ) ;
	if ( BAD( USBSerial_devnode( ttyname, found->devnode, sizeof(found->devnode) ) ) ) {
		LEVEL_DEBUG("USB serial scan: no device node for %s found", ttyname ) ;
		snprintf( found->devnode, sizeof(found->devnode), "/dev/%s", ttyname ) ;
	}
	found->id = id ;
	return gbGOOD ;
}

/* Is path a character device with this device number? (symlinks followed) */
static int devnode_matches( const char * path, dev_t rdev )
{
	struct stat st ;
	return stat( path, &st ) == 0 && S_ISCHR( st.st_mode ) && st.st_rdev == rdev ;
}

/* Find the device node of a tty by its device number.
 * Usually /dev/<ttyname>, but a container may get the device under another
 * name (e.g. /dev/ttyPBM0) or only as a link in /dev/serial/by-id */
static GOOD_OR_BAD USBSerial_devnode( const char * ttyname, char * devnode, size_t len )
{
	static const char * search_dirs[] = { "/dev", "/dev/serial/by-id", "/dev/serial/by-path", } ;
	char dir[PATH_MAX] ;
	char numbers[USB_STRING_LEN] ;
	unsigned int maj, min ;
	dev_t rdev ;
	size_t i ;

	snprintf( dir, sizeof(dir), "%s/%s", tty_class_dir, ttyname ) ;
	if ( BAD( read_sysfs_string( dir, "dev", numbers, sizeof(numbers) ) ) || sscanf( numbers, "%u:%u", &maj, &min ) != 2 ) {
		return gbBAD ;
	}
	rdev = makedev( maj, min ) ;

	snprintf( devnode, len, "/dev/%s", ttyname ) ;
	if ( devnode_matches( devnode, rdev ) ) {
		return gbGOOD ;
	}

	for ( i = 0 ; i < sizeof(search_dirs) / sizeof(search_dirs[0]) ; ++i ) {
		DIR * d = opendir( search_dirs[i] ) ;
		struct dirent * de ;
		int found = 0 ;
		if ( d == NULL ) {
			continue ;
		}
		while ( (de = readdir(d)) != NULL ) {
			if ( de->d_name[0] == '.' ) {
				continue ;
			}
			if ( snprintf( devnode, len, "%s/%s", search_dirs[i], de->d_name ) >= (int) len ) {
				continue ;
			}
			if ( devnode_matches( devnode, rdev ) ) {
				found = 1 ;
				break ;
			}
		}
		closedir(d) ;
		if ( found ) {
			return gbGOOD ;
		}
	}
	return gbBAD ;
}

static const struct usbserial_id * USBSerial_match( const char * usbdir )
{
	unsigned int vid, pid ;
	char manufacturer[USB_STRING_LEN] = "" ;
	char product[USB_STRING_LEN] = "" ;
	size_t i ;

	if ( BAD( read_sysfs_hex( usbdir, "idVendor", &vid ) ) || BAD( read_sysfs_hex( usbdir, "idProduct", &pid ) ) ) {
		return NULL ;
	}
	read_sysfs_string( usbdir, "manufacturer", manufacturer, sizeof(manufacturer) ) ;
	read_sysfs_string( usbdir, "product", product, sizeof(product) ) ;

	for ( i = 0 ; i < USBSERIAL_TABLE_SIZE ; ++i ) {
		const struct usbserial_id * id = &usbserial_table[i] ;
		if ( id->vid != vid || id->pid != pid ) {
			continue ;
		}
		if ( id->manufacturer != NULL && ! string_contains_any( manufacturer, id->manufacturer ) ) {
			continue ;
		}
		if ( id->product_prefix != NULL && strncasecmp( product, id->product_prefix, strlen(id->product_prefix) ) != 0 ) {
			continue ;
		}
		return id ;
	}
	return NULL ;
}

/* case insensitive: does haystack contain one of the '|' separated alternatives? */
static int string_contains_any( const char * haystack, const char * alternatives )
{
	const char * start = alternatives ;

	while ( start != NULL && *start != '\0' ) {
		const char * bar = strchr( start, '|' ) ;
		size_t len = ( bar != NULL ) ? (size_t)( bar - start ) : strlen( start ) ;
		const char * h ;
		if ( len > 0 ) {
			for ( h = haystack ; *h != '\0' ; ++h ) {
				if ( strncasecmp( h, start, len ) == 0 ) {
					return 1 ;
				}
			}
		}
		start = ( bar != NULL ) ? bar + 1 : NULL ;
	}
	return 0 ;
}

static GOOD_OR_BAD read_sysfs_string( const char * dir, const char * attr, char * buf, size_t len )
{
	char path[PATH_MAX+64] ;
	FILE * f ;
	size_t l ;

	buf[0] = '\0' ;
	snprintf( path, sizeof(path), "%s/%s", dir, attr ) ;
	f = fopen( path, "r" ) ;
	if ( f == NULL ) {
		return gbBAD ;
	}
	if ( fgets( buf, len, f ) == NULL ) {
		buf[0] = '\0' ;
		fclose(f) ;
		return gbBAD ;
	}
	fclose(f) ;
	l = strlen(buf) ;
	while ( l > 0 && ( buf[l-1] == '\n' || buf[l-1] == '\r' ) ) {
		buf[--l] = '\0' ;
	}
	return gbGOOD ;
}

static GOOD_OR_BAD read_sysfs_hex( const char * dir, const char * attr, unsigned int * value )
{
	char buf[USB_STRING_LEN] ;
	char * end ;

	RETURN_BAD_IF_BAD( read_sysfs_string( dir, attr, buf, sizeof(buf) ) ) ;
	*value = (unsigned int) strtoul( buf, &end, 16 ) ;
	if ( end == buf ) {
		return gbBAD ;
	}
	return gbGOOD ;
}

/* Is this device already in use?
 * Either added by an earlier scan (same key) or configured statically
 * on the same tty (e.g. --pbm=/dev/serial/by-id/...).
 * Must be checked BEFORE detection: detection would reset the baud rate of a running adapter */
static GOOD_OR_BAD USBSerial_known( const struct usbserial_found * found )
{
	struct port_in * pin ;
	GOOD_OR_BAD ret = gbBAD ;
	char found_resolved[PATH_MAX] ;

	if ( realpath( found->devnode, found_resolved ) == NULL ) {
		snprintf( found_resolved, sizeof(found_resolved), "%s", found->devnode ) ;
	}

	CONNIN_RLOCK ;
	for ( pin = Inbound_Control.head_port ; pin != NULL ; pin = pin->next ) {
		char resolved[PATH_MAX] ;
		if ( pin->usb_key != NULL ) {
			if ( strcmp( pin->usb_key, found->key ) == 0 ) {
				ret = gbGOOD ;
				break ;
			}
			continue ;
		}
		if ( pin->type != ct_serial || pin->init_data == NULL ) {
			continue ;
		}
		if ( realpath( pin->init_data, resolved ) != NULL && strcmp( resolved, found_resolved ) == 0 ) {
			ret = gbGOOD ;
			break ;
		}
	}
	CONNIN_RUNLOCK ;
	return ret ;
}

static void USBSerial_add( const struct usbserial_found * found )
{
	struct port_in * pin = AllocPort(NULL) ;
	struct connection_in * in ;
	GOOD_OR_BAD detected = gbBAD ;
	int first = ! keylist_has( &failed_devices, found->key ) ;

	if ( pin == NULL ) {
		return ;
	}
	in = pin->first ;

	USBSERIAL_LOG( first, "USB serial scan: found %s at %s", found->id->name, found->devnode ) ;

	if ( access( found->devnode, R_OK | W_OK ) != 0 ) {
		// e.g. container without udev, or missing permissions (dialout group)
		USBSERIAL_LOG( first, "USB serial scan: cannot access %s (%s), will retry", found->devnode, strerror(errno) ) ;
		if ( first ) {
			keylist_add( &failed_devices, found->key ) ;
		}
		RemovePort( pin ) ;
		return ;
	}

	DEVICENAME(in) = owstrdup( found->devnode ) ;
	pin->init_data = owstrdup( found->devnode ) ;
	pin->usb_key = owstrdup( found->key ) ;
	pin->busmode = found->id->busmode ;
	pin->type = ct_serial ;

	if ( found->id->detect == NULL ) {
		USBSERIAL_LOG( first, "USB serial scan: no hotplug detection for %s at %s", found->id->name, found->devnode ) ;
		if ( first ) {
			keylist_add( &failed_devices, found->key ) ;
		}
		RemovePort( pin ) ; // not linked, just free
		return ;
	}
	detected = (found->id->detect)( pin ) ;

	if ( BAD(detected) ) {
		USBSERIAL_LOG( first, "USB serial scan: cannot open %s at %s, will retry", found->id->name, found->devnode ) ;
		if ( first ) {
			keylist_add( &failed_devices, found->key ) ;
		}
		RemovePort( pin ) ; // not linked, just free
		return ;
	}
	keylist_remove( &failed_devices, found->key ) ;

	Add_InFlight( USBSerial_nomatch, pin ) ;
	// directory and device location caches are keyed by bus index, and indexes get reused
	Cache_Clear() ;
	LEVEL_CONNECT("USB serial scan: %s at %s added", found->id->name, found->devnode ) ;
}

/* Remove all ports added by this monitor whose USB device is gone */
static void USBSerial_remove_missing( const struct usbserial_keylist * kl )
{
	struct usbserial_keylist gone = { NULL, 0, 0, } ;
	struct port_in * pin ;
	int i ;

	// collect first: Del_InFlight needs the write lock
	CONNIN_RLOCK ;
	for ( pin = Inbound_Control.head_port ; pin != NULL ; pin = pin->next ) {
		if ( pin->usb_key != NULL && ! keylist_has( kl, pin->usb_key ) ) {
			keylist_add( &gone, pin->usb_key ) ;
		}
	}
	CONNIN_RUNLOCK ;

	for ( i = 0 ; i < gone.count ; ++i ) {
		struct port_in example ;
		memset( &example, 0, sizeof(example) ) ;
		example.usb_key = gone.keys[i] ;
		LEVEL_CONNECT("USB serial scan: device %s disappeared, removing its bus master", gone.keys[i] ) ;
		Del_InFlight( USBSerial_nomatch, &example ) ;
	}
	if ( gone.count > 0 ) {
		// drop directories and device locations of the removed buses
		Cache_Clear() ;
	}

	keylist_free( &gone ) ;
}

// GOOD means no match
static GOOD_OR_BAD USBSerial_nomatch( struct port_in * trial, struct port_in * existing )
{
	if ( trial->usb_key == NULL || existing->usb_key == NULL ) {
		return gbGOOD ;
	}
	if ( strcmp( trial->usb_key, existing->usb_key ) != 0 ) {
		return gbGOOD ;
	}
	return gbBAD ;
}

static void keylist_add( struct usbserial_keylist * kl, const char * key )
{
	if ( kl->count >= kl->allocated ) {
		int n = kl->allocated ? 2 * kl->allocated : 8 ;
		char ** k = owrealloc( kl->keys, n * sizeof(char *) ) ;
		if ( k == NULL ) {
			return ;
		}
		kl->keys = k ;
		kl->allocated = n ;
	}
	kl->keys[kl->count] = owstrdup( key ) ;
	if ( kl->keys[kl->count] != NULL ) {
		++kl->count ;
	}
}

static int keylist_has( const struct usbserial_keylist * kl, const char * key )
{
	int i ;
	for ( i = 0 ; i < kl->count ; ++i ) {
		if ( strcmp( kl->keys[i], key ) == 0 ) {
			return 1 ;
		}
	}
	return 0 ;
}

static void keylist_remove( struct usbserial_keylist * kl, const char * key )
{
	int i ;
	for ( i = 0 ; i < kl->count ; ++i ) {
		if ( strcmp( kl->keys[i], key ) == 0 ) {
			owfree( kl->keys[i] ) ;
			kl->keys[i] = kl->keys[--kl->count] ;
			return ;
		}
	}
}

/* drop all keys of kl that are not in keep */
static void keylist_keep( struct usbserial_keylist * kl, const struct usbserial_keylist * keep )
{
	int i = 0 ;
	while ( i < kl->count ) {
		if ( keylist_has( keep, kl->keys[i] ) ) {
			++i ;
		} else {
			owfree( kl->keys[i] ) ;
			kl->keys[i] = kl->keys[--kl->count] ;
		}
	}
}

static void keylist_free( struct usbserial_keylist * kl )
{
	int i ;
	for ( i = 0 ; i < kl->count ; ++i ) {
		owfree( kl->keys[i] ) ;
	}
	SAFEFREE( kl->keys ) ;
	kl->count = kl->allocated = 0 ;
}

#else /* __linux__ */

GOOD_OR_BAD USBSerial_monitor_detect(struct port_in *pin)
{
	(void) pin ;
	LEVEL_DEFAULT( "USB serial hotplug monitoring is only supported on Linux" ) ;
	return gbBAD ;
}

#endif /* __linux__ */
