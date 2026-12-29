/*
    OWFS -- One-Wire filesystem
    OWHTTPD -- One-Wire Web Server
    Written 2003 Paul H Alfille
    email: paul.alfille@gmail.com
    Released under the GPL
    See the header file: ow.h for full attribution
    1wire/iButton system from Dallas Semiconductor
*/

#include <config.h>
#include "owfs_config.h"
#include "ow.h"
#include "ow_connection.h"
#include "ow_usb_msg.h"

#if OW_USB

/* This "adapter" is actually a thread that intermittently looks for new USB bus masters */

static void USB_monitor_close(struct connection_in *in);
static GOOD_OR_BAD usb_monitor_in_use(const struct connection_in * in_selected) ;
static void USB_scan_for_adapters(void) ;
static int usb_device_held(libusb_device * dev) ;
static int usb_orphans(libusb_device ** device_list, int n_devices, int reconnect) ;
static int usb_free_adapters(libusb_device ** device_list, int n_devices) ;
static void * USB_monitor_loop( void * v );

/* Device-specific functions */
GOOD_OR_BAD USB_monitor_detect(struct port_in *pin)
{
	struct connection_in * in = pin->first ;
	struct address_pair ap ;
	pthread_t thread ;
	
	/* init_data has form "scan" or "scan:15" (15 seconds) */
	Parse_Address( pin->init_data, &ap ) ;

	switch ( ap.entries ) {
		case 0:
			in->master.usb_monitor.usb_scan_interval = DEFAULT_USB_SCAN_INTERVAL ;
			break ;
		case 1:
			switch( ap.first.type ) {
				case address_numeric:
					in->master.usb_monitor.usb_scan_interval = ap.first.number ;
					break ;
				default:
					in->master.usb_monitor.usb_scan_interval = DEFAULT_USB_SCAN_INTERVAL ;
					break ;
			}
			break ;
		case 2:
			switch( ap.second.type ) {
				case address_numeric:
					in->master.usb_monitor.usb_scan_interval = ap.second.number ;
					break ;
				default:
					in->master.usb_monitor.usb_scan_interval = DEFAULT_USB_SCAN_INTERVAL ;
					break ;
			}
			break ;
	}
	Free_Address( &ap ) ;

	pin->type = ct_none ;

	// Device name will not be init_data copy
	SAFEFREE(DEVICENAME(in)) ;
	DEVICENAME(in) = owstrdup("USB bus monitor") ;

	pin->file_descriptor = FILE_DESCRIPTOR_BAD;
	in->iroutines.detect = USB_monitor_detect;
	in->Adapter = adapter_usb_monitor;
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
	in->iroutines.close = USB_monitor_close;
	in->iroutines.verify = NO_VERIFY_ROUTINE ;
	in->iroutines.flags = ADAP_FLAG_sham;
	in->adapter_name = "USB scan";
	pin->busmode = bus_usb_monitor ; // repeat since can come via usb=scan
	
	Init_Pipe( in->master.usb_monitor.shutdown_pipe ) ;
	if ( pipe( in->master.usb_monitor.shutdown_pipe ) != 0 ) {
		ERROR_DEFAULT("Cannot allocate a shutdown pipe. The program shutdown may be messy");
		Init_Pipe( in->master.usb_monitor.shutdown_pipe ) ;
	}

	if ( BAD( usb_monitor_in_use(in) ) ) {
		LEVEL_CONNECT("Second call for USB scanning ignored") ;
		return gbBAD ;
	}

	if ( pthread_create(&thread, DEFAULT_THREAD_ATTR, USB_monitor_loop, (void *) in) != 0 ) {
		ERROR_CALL("Cannot create the USB monitoring program thread");
		return gbBAD ;
	}

	return gbGOOD ;
}

static GOOD_OR_BAD usb_monitor_in_use(const struct connection_in * in_selected)
{
	struct port_in * pin ;
	
	for ( pin = Inbound_Control.head_port ; pin != NULL ; pin = pin->next ) {
		if ( pin->busmode != bus_usb_monitor ) {
			continue ;
		}
		if ( pin->first != in_selected ) {
			return gbBAD ;
		}
	}
	return gbGOOD;					// not found in the current inbound list
}

static void USB_monitor_close(struct connection_in *in)
{
	if ( FILE_DESCRIPTOR_VALID( in->master.usb_monitor.shutdown_pipe[fd_pipe_write] ) ) {
		ignore_result = write( in->master.usb_monitor.shutdown_pipe[fd_pipe_write],"X",1) ; //dummy payload
	}		
	Test_and_Close_Pipe(in->master.usb_monitor.shutdown_pipe) ;
}

static void * USB_monitor_loop( void * v )
{
	struct connection_in * in = v ;
	FILE_DESCRIPTOR_OR_ERROR file_descriptor = in->master.usb_monitor.shutdown_pipe[fd_pipe_read] ;

	DETACH_THREAD;
	
	do {
		fd_set readset;
		struct timeval tv = { in->master.usb_monitor.usb_scan_interval, 0, };
		
		/* Initialize readset */
		FD_ZERO(&readset);
		if ( FILE_DESCRIPTOR_VALID( file_descriptor ) ) {
			FD_SET(file_descriptor, &readset);
		}

		if ( select( file_descriptor+1, &readset, NULL, NULL, &tv ) != 0 ) {
			break ; // don't scan any more -- perhaps a close?
		}
		USB_scan_for_adapters() ;
	} while (1) ;
	
	return VOID_RETURN ;
}

/* Is this USB device open by one of our DS9490 connections? */
static int usb_device_held(libusb_device * dev)
{
	struct port_in * pin ;
	int held = 0 ;
	int bus_number = libusb_get_bus_number( dev ) ;
	int address = libusb_get_device_address( dev ) ;

	CONNIN_RLOCK ;
	for ( pin = Inbound_Control.head_port ; pin != NULL ; pin = pin->next ) {
		struct connection_in * in = pin->first ;
		if ( pin->busmode != bus_usb || in == NO_CONNECTION ) {
			continue ;
		}
		if ( in->master.usb.lusb_handle != NULL
			&& in->master.usb.bus_number == bus_number
			&& in->master.usb.address == address ) {
			held = 1 ;
			break ;
		}
	}
	CONNIN_RUNLOCK ;
	return held ;
}

/* Count the DS9490 connections that lost their adapter: closed, or open on a
 * USB device that is gone (unplugged, maybe back with a new address).
 * With reconnect, let each of them look for its adapter right away, as a
 * request on its bus would: on a quiet bus no request may come for long. */
static int usb_orphans(libusb_device ** device_list, int n_devices, int reconnect)
{
	struct port_in * pin ;
	int orphans = 0 ;

	CONNIN_RLOCK ;
	for ( pin = Inbound_Control.head_port ; pin != NULL ; pin = pin->next ) {
		struct connection_in * in = pin->first ;
		int present = 0 ;
		int i_device ;

		if ( pin->busmode != bus_usb || in == NO_CONNECTION ) {
			continue ;
		}
		if ( in->master.usb.lusb_handle != NULL ) {
			for ( i_device = 0 ; i_device < n_devices ; ++i_device ) {
				if ( libusb_get_bus_number( device_list[i_device] ) == in->master.usb.bus_number
					&& libusb_get_device_address( device_list[i_device] ) == in->master.usb.address ) {
					present = 1 ;
					break ;
				}
			}
		}
		if ( present ) {
			continue ;
		}
		++orphans ;
		if ( in->reconnect_state < reconnect_error ) {
			in->reconnect_state = reconnect_error ;
		}
		if ( reconnect ) {
			struct parsedname s_pn ;
			memset( &s_pn, 0, sizeof(s_pn) ) ;
			s_pn.selected_connection = in ;
			TestConnection( &s_pn ) ; // locks the bus, reconnects and logs like a request
		}
	}
	CONNIN_RUNLOCK ;
	return orphans ;
}

/* Number of DS9490 adapters that none of our connections holds */
static int usb_free_adapters(libusb_device ** device_list, int n_devices)
{
	int free_adapters = 0 ;
	int i_device ;

	for ( i_device = 0 ; i_device < n_devices ; ++i_device ) {
		if ( GOOD( USB_match( device_list[i_device] ) ) && ! usb_device_held( device_list[i_device] ) ) {
			++free_adapters ;
		}
	}
	return free_adapters ;
}

/* Scans in a row that found a free adapter while a DS9490 connection lost its own */
static unsigned int orphan_scans = 0 ;
/* A free adapter that a connection which lost its own did not take in this
 * many scans is another adapter: add it as a new bus master */
#define USB_ORPHAN_SCANS 3

/* Open a DS9490  -- low level code (to allow for repeats)  */
static void USB_scan_for_adapters(void)
{
	// discover devices
	libusb_device **device_list;
	int n_devices = libusb_get_device_list( Globals.luc, &device_list) ;
	int i_device ;
	
	if ( n_devices < 1 ) {
		LEVEL_CONNECT("Could not find a list of USB devices");
		if ( n_devices<0 ) {
			LEVEL_DEBUG("<%s>",libusb_error_name(n_devices));
		}
		return ;
	}

	LEVEL_DEBUG("USB SCAN! %d total entries",n_devices);
	MONITOR_RLOCK ;

	// A connection that lost its adapter gets it back and keeps its bus
	// number. A new bus master for the same adapter would leave the old one
	// failing with "busy" for ever. So first let such connections reconnect.
	if ( usb_free_adapters( device_list, n_devices ) == 0 ) {
		orphan_scans = 0 ;
		MONITOR_RUNLOCK ;
		libusb_free_device_list(device_list, 1);
		return ;
	}
	if ( usb_orphans( device_list, n_devices, 1 ) == 0 ) {
		orphan_scans = 0 ;
	} else if ( usb_free_adapters( device_list, n_devices ) == 0 ) {
		// a connection took its adapter back
		orphan_scans = 0 ;
		MONITOR_RUNLOCK ;
		libusb_free_device_list(device_list, 1);
		return ;
	} else if ( orphan_scans < USB_ORPHAN_SCANS ) {
		++orphan_scans ;
		LEVEL_DEBUG("USB scan: a DS9490 bus master did not find its adapter yet, add nothing new");
		MONITOR_RUNLOCK ;
		libusb_free_device_list(device_list, 1);
		return ;
	}
	// else: the free adapter is not the one a lost connection waits for

	for ( i_device = 0 ; i_device < n_devices ; ++i_device ) {
		libusb_device * current = device_list[i_device] ;
		if ( usb_device_held( current ) ) {
			// already ours: opening it again only fails with "busy"
			continue ;
		}
		if ( GOOD( USB_match( current ) ) ) {
			// Create a port and connection, fill in with name and then test for function and uniqueness
			struct port_in * pin = AllocPort(NULL) ;

			if ( pin == NULL ) {
				break ;
			}
			DS9490_port_setup( current, pin ) ;

			// Can do detect. Because the name makes this a specific adapter (USB pair)
			// we won't do a directory and won't add the directory and devices with the wrong index
			if ( BAD( DS9490_detect(pin)) ) {
				// Remove the extra connection
				RemovePort(pin);
			} else {
				// Add the device, but no need to check for bad match
				Add_InFlight( NULL, pin ) ;
				if ( BAD(DS9490_ID_this_master(pin->first)) ) {
					Del_InFlight( NULL, pin ) ;
				}
			}
		}
	}

	MONITOR_RUNLOCK ;
	
	libusb_free_device_list(device_list, 1);
}

#else /*  OW_USB */

GOOD_OR_BAD USB_monitor_detect(struct port_in *pin)
{
	(void) pin ;
	LEVEL_CALL( "USB monitoring support not enabled" ) ;
	return gbBAD ;
}

#endif /*  OW_USB */
