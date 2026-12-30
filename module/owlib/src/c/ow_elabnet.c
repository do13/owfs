/*
    OWFS -- One-Wire filesystem
    OWHTTPD -- One-Wire Web Server

*/

/* New interface from Dirk Opfer
 * Code written by Dirk Opfer with minor changes for inclusion
 * 
 * Basically it's a serial bus master with an ascii interface
 * Electrically thit's a multichannel adapter with more flexibility durring active power mode 
 * so it can on other channels while temperature measurements ("conversion") is occurring
 * */

#include <config.h>
#include "owfs_config.h"
#include "ow.h"
#include "ow_counters.h"
#include "ow_connection.h"
#include "ow_codes.h"

#ifdef __linux__
#include <sys/ioctl.h>
#include <linux/serial.h>
#endif

#define MAX_PBM_VERSION_LENGTH	36
#define MAX_SERIAL	8
#define PBM_FIFO_SIZE LINK_FIFO_SIZE
#define PBM_SEND_SIZE      32	// bytes per 'b'/'j' command, all firmware versions
#define PBM_SEND_SIZE_EXT  64	// bytes per extended \b / \S command (firmware >= 0.154)

/* Extended commands (backslash prefix) from firmware 0.154 on. They first
   appeared in 0.150, but 0.150-0.153 were never shipped and have a 64 byte
   receive FIFO, too small for the 64 data bytes per command used here.
   0.154 has a 256 byte FIFO and answers '!' if it overflows anyway. */
#define PBM_EXT_VERSION(major, minor)	( (major) > 0 || (minor) >= 154 )
#define PBM_IS_EXTENDED(in)	PBM_EXT_VERSION( (in)->master.pbm.version >> 16, (in)->master.pbm.version & 0xFFFF )

static RESET_TYPE PBM_reset(const struct parsedname *pn);
static enum search_status PBM_next_both(struct device_search *ds, const struct parsedname *pn);
static GOOD_OR_BAD PBM_sendback_data(const BYTE * data, BYTE * resp, const size_t len, const struct parsedname *pn);
static GOOD_OR_BAD PBM_sendback_bits(const BYTE * databits, BYTE * respbits, const size_t size, const struct parsedname *pn);
static GOOD_OR_BAD PBM_PowerByte(const BYTE data, BYTE * resp, const UINT delay, const struct parsedname *pn);
static GOOD_OR_BAD PBM_PowerBit(const BYTE data, BYTE * resp, const UINT delay, const struct parsedname *pn);
static GOOD_OR_BAD PBM_reconnect( const struct parsedname  *pn ) ;
static void PBM_close(struct connection_in *in) ;

static void PBM_setroutines(struct connection_in *in);

static GOOD_OR_BAD PBM_detect_serial(struct connection_in * in) ;
static GOOD_OR_BAD PBM_version(struct connection_in * in, char* type_string);
static GOOD_OR_BAD PBM_version_wake(struct connection_in * in, char* type_string);
static void PBM_wait_bootloader(struct connection_in * in);

static void PBM_set_baud(struct connection_in * in) ;
static void PBM_low_latency(struct connection_in * in) ;
static GOOD_OR_BAD PBM_read(BYTE * buf, size_t size, struct connection_in * in);
static GOOD_OR_BAD PBM_read_true_length(BYTE * buf, size_t size, struct connection_in *in) ;
static GOOD_OR_BAD PBM_write(const BYTE * buf, size_t size, struct connection_in *in);
static GOOD_OR_BAD PBM_directory(struct device_search *ds, struct connection_in * in);
static GOOD_OR_BAD PBM_search_type(struct device_search *ds, struct connection_in * in) ;

static GOOD_OR_BAD PBM_readback_data( BYTE * resp, const size_t size, struct connection_in * in);

static void PBM_flush( struct connection_in * in ) ;
static void PBM_slurp(struct connection_in *in);
static void PBM_channel_unknown(struct connection_in * in) ;
static void PBM_need_reconnect(struct connection_in * in) ;
static GOOD_OR_BAD PBM_write_channel(const BYTE * buf, size_t size, struct connection_in *in) ;

// improved communication with firmware >= 0.154
static RESET_TYPE PBM_reset_ext(const struct parsedname *pn);
static GOOD_OR_BAD PBM_select(const struct parsedname *pn);
static GOOD_OR_BAD PBM_select_and_sendback(const BYTE * data, BYTE * resp, const size_t len, const struct parsedname *pn);
static GOOD_OR_BAD PBM_sendback_data_ext(const BYTE * data, BYTE * resp, const size_t len, const struct parsedname *pn);
static GOOD_OR_BAD PBM_directory_ext(struct device_search *ds, struct connection_in * in);
static GOOD_OR_BAD PBM_eval_select_resp(BYTE resp, struct connection_in * in);
static void PBM_use_extended(struct connection_in * in);
static void PBM_use_basic(struct connection_in * in);
static GOOD_OR_BAD PBM_firmware(struct connection_in * in, unsigned int * version);
static void PBM_set_firmware(struct connection_in * in, unsigned int version);

static void PBM_setroutines(struct connection_in *in)
{
	in->iroutines.detect = PBM_detect;
	in->iroutines.reset = PBM_reset;
	in->iroutines.next_both = PBM_next_both;
	in->iroutines.PowerByte = PBM_PowerByte;
	in->iroutines.PowerBit = PBM_PowerBit;
	in->iroutines.ProgramPulse = NO_PROGRAMPULSE_ROUTINE;
	in->iroutines.sendback_data = PBM_sendback_data;
	in->iroutines.sendback_bits = PBM_sendback_bits;
	in->iroutines.select = NO_SELECT_ROUTINE;
	in->iroutines.select_and_sendback = NO_SELECTANDSENDBACK_ROUTINE;
	in->iroutines.set_config = NO_SET_CONFIG_ROUTINE;
	in->iroutines.get_config = NO_GET_CONFIG_ROUTINE;
	in->iroutines.reconnect = PBM_reconnect;
	in->iroutines.close = PBM_close;
	in->iroutines.verify = NO_VERIFY_ROUTINE ;
	in->iroutines.flags = ADAP_FLAG_no2409path | ADAP_FLAG_no2404delay | ADAP_FLAG_unlock_during_delay;
	in->bundling_length = PBM_FIFO_SIZE;
	in->master.pbm.directory = PBM_directory;
}

#define PBM_string(x)  ((BYTE *)(x))

// bus locking done at a higher level
GOOD_OR_BAD PBM_detect(struct port_in *pin)
{
	struct connection_in * in = pin->first ;

	/* By definition, this is the head adapter on this port */
	in->master.pbm.head = in ;
	PBM_channel_unknown(in) ;

	if (pin->init_data == NULL) {
		// requires input string
		LEVEL_DEFAULT("PBM busmaster requires port name");
		return gbBAD;
	}

	COM_set_standard( in ) ; // standard COM port settings

	switch( pin->type ) {

		case ct_serial:
			pin->baud = B9600 ;

			pin->flow = flow_first ;
			RETURN_GOOD_IF_GOOD( PBM_detect_serial(in) ) ;

			LEVEL_DEBUG("Second attempt at serial PBM setup");
			pin->flow = flow_second ;
			RETURN_GOOD_IF_GOOD( PBM_detect_serial(in) ) ;

			LEVEL_DEBUG("Third attempt at serial PBM setup");
			pin->flow = flow_first ;
			RETURN_GOOD_IF_GOOD( PBM_detect_serial(in) ) ;

			LEVEL_DEBUG("Fourth attempt at serial PBM setup");
			pin->flow = flow_second ;
			RETURN_GOOD_IF_GOOD( PBM_detect_serial(in) ) ;
			break ;

		default:
			return gbBAD ;
	}
	return gbBAD ;
}

static GOOD_OR_BAD PBM_detect_serial(struct connection_in * in)
{
	int i;
	static char *name[] = { "PBM(0)", "PBM(1)", "PBM(2)"};
	char tmp[MAX_PBM_VERSION_LENGTH+1];
	char * search;
	struct port_in * pin = in->pown ;
	unsigned int serial_number = 0;
	unsigned int version;
	/* Set up low-level routines */
	PBM_setroutines(in);
	pin->timeout.tv_sec = Globals.timeout_serial ;
	pin->timeout.tv_usec = 0 ;

	/* Open the com port */
	RETURN_BAD_IF_BAD(COM_open(in)) ;
	PBM_low_latency(in) ;
	
	//COM_break( in ) ;
	LEVEL_DEBUG("Slurp in initial bytes");
	PBM_slurp( in ) ;
	UT_delay(100) ; // based on http://morpheus.wcf.net/phpbb2/viewtopic.php?t=89&sid=3ab680415917a0ebb1ef020bdc6903ad
	PBM_slurp( in ) ;

	if ( BAD( PBM_version_wake(in, tmp) )) {
		COM_close(in) ;
		LEVEL_DEFAULT("PBM detection error");
		return gbBAD;
	}

	search = strchr(tmp, '[');
	if (search) {
	    sscanf(search+1, "%d", &serial_number);
	}

	pin->baud = B115200;
	PBM_set_baud(in);

	if ( BAD( PBM_firmware(in, &version) ) ) {
		COM_close(in) ;
		LEVEL_DEFAULT("PBM detection error");
		return gbBAD;
	}

	LEVEL_DEBUG("Adding child ports version");
	in->adapter_name = name[0];
	in->Adapter = adapter_pbm;
	in->master.pbm.channel = 0;
	in->master.pbm.serial_number = serial_number;
	/* set before the channels are added: they are copied from this connection */
	PBM_set_firmware(in, version);
	/* stay at 115200, also with the extended commands: at 230400 the firmware
	   loses chars of long commands, because it blocks interrupts for every
	   1-Wire bit (about 75 us) while a char arrives every 43 us. The 1-Wire
	   bus is the limit anyway. */

	for (i = 1; i < 3; ++i) {
		LEVEL_DEBUG("Trying to add PBM port: %d",i);
		struct connection_in * added = AddtoPort(in->pown);
		LEVEL_DEBUG("Success adding PBM port: %d",i);
		if (added == NO_CONNECTION) {
			return gbBAD;
		}
		added->adapter_name = name[i];
		added->master.pbm.channel = i;
	}

	return gbGOOD;
}

/* Improved communication functions for firmware >= 0.154 */
static void PBM_use_extended(struct connection_in * in)
{
	in->iroutines.flags |= ADAP_FLAG_bundle;
	in->iroutines.reset = PBM_reset_ext;
	in->iroutines.select = PBM_select;
	in->iroutines.select_and_sendback = PBM_select_and_sendback;
	in->iroutines.sendback_data = PBM_sendback_data_ext;
	in->master.pbm.directory = PBM_directory_ext;
}

/* Back to the commands every firmware knows */
static void PBM_use_basic(struct connection_in * in)
{
	in->iroutines.flags &= ~ADAP_FLAG_bundle;
	in->iroutines.reset = PBM_reset;
	in->iroutines.select = NO_SELECT_ROUTINE;
	in->iroutines.select_and_sendback = NO_SELECTANDSENDBACK_ROUTINE;
	in->iroutines.sendback_data = PBM_sendback_data;
	in->master.pbm.directory = PBM_directory;
}

/* Read the firmware version: (major << 16) | minor, 0 if the answer is not recognized */
static GOOD_OR_BAD PBM_firmware(struct connection_in * in, unsigned int * version)
{
	char info[MAX_PBM_VERSION_LENGTH+1];
	unsigned int majorvers = 0, minorvers = 0;

	LEVEL_DEBUG("Checking PBM advanced infos");
	RETURN_BAD_IF_BAD( PBM_write(PBM_string("i"), 1, in) ) ;

	memset( info, 0, sizeof(info) ) ;
	if ( COM_read_with_timeout(PBM_string(info), sizeof(info)-1, in) <= 0 ) {
		LEVEL_DEBUG("No answer from device!!!");
		return gbBAD;
	}
	PBM_slurp( in ) ;

	if ( sscanf(info, "Version:%u.%u;", &majorvers, &minorvers) != 2 ) {
		LEVEL_DEBUG("PBM: firmware version not recognized");
	}
	*version = (majorvers<<16) | minorvers;
	return gbGOOD;
}

/* Choose the commands by the firmware version, for all channels of the port.
   The port must be locked (or not in use yet). */
static void PBM_set_firmware(struct connection_in * in, unsigned int version)
{
	struct connection_in * channel ;

	for ( channel = in->pown->first ; channel != NO_CONNECTION ; channel = channel->next ) {
		channel->master.pbm.version = version;
		if ( PBM_IS_EXTENDED(channel) ) {
			PBM_use_extended(channel);
		} else {
			PBM_use_basic(channel);
		}
	}
	LEVEL_DEBUG("PBM firmware %u.%u: using %s commands", version >> 16, version & 0xFFFF, PBM_IS_EXTENDED(in) ? "extended" : "basic");
}

/* After a reset the PBM starts its bootloader, which waits for commands
   and starts the firmware only after about 1 s without input; every char
   received meanwhile keeps it waiting. The firmware restarts on a BREAK,
   and also on any char sent at 9600 baud while it runs at 19200 or more
   (it sees 0x00 with a framing error). So after power-up, replug or a
   left-over higher rate the first version request gets no answer. */
#define PBM_BOOTLOADER_WAIT_MS 1200
#define PBM_FIRST_ANSWER_US 500000	// the version answer takes about 30 ms at 9600 baud

static void PBM_wait_bootloader(struct connection_in * in)
{
	UT_delay(PBM_BOOTLOADER_WAIT_MS) ;	// stay silent until the firmware runs
	PBM_slurp(in) ;
	PBM_flush(in) ;
}

/* Request the version; if there is no answer, let the bootloader start the
   firmware and ask once more */
static GOOD_OR_BAD PBM_version_wake(struct connection_in * in, char* type_string)
{
	struct port_in * pin = in->pown ;
	struct timeval timeout = pin->timeout ;
	GOOD_OR_BAD ret ;

	pin->timeout.tv_sec = 0 ;
	pin->timeout.tv_usec = PBM_FIRST_ANSWER_US ;
	ret = PBM_version(in, type_string) ;
	pin->timeout = timeout ;
	if ( GOOD(ret) ) {
		return gbGOOD ;
	}

	LEVEL_DEBUG("PBM: no answer, waiting for the bootloader to start the firmware");
	PBM_wait_bootloader(in) ;
	return PBM_version(in, type_string) ;
}

static GOOD_OR_BAD PBM_version(struct connection_in * in, char* type_string)
{
	char version_string[MAX_PBM_VERSION_LENGTH+1] = {0};

	if ( BAD( PBM_write(PBM_string(" "), 1, in) ) ) {
		LEVEL_DEFAULT("PBM version string cannot be requested");
		return gbBAD ;
	}
		
	/* read the version string */
	/* 1W BM (3 Port) [xxxxxxxx]*/
	LEVEL_DEBUG("Checking PBM version");
	if ( BAD(PBM_read(PBM_string((version_string)), 26, in)) ) {
		LEVEL_DEBUG("No answer from PBM!");
		return gbBAD;
	}
	
	if (type_string)
	    strcpy(type_string, version_string);

	return gbGOOD;
}

/* The PBM is an FTDI chip: by default it holds back short answers for its
   latency timer (16 ms). Every command waits for an answer, so ask the
   serial driver for low latency (ftdi_sio: 1 ms). Not fatal if refused.
   The setting stays with the device until it is unplugged, so with
   --pbm_stdlatency clear it explicitly. */
static void PBM_low_latency(struct connection_in * in)
{
#if defined(__linux__) && defined(TIOCGSERIAL) && defined(ASYNC_LOW_LATENCY)
	struct serial_struct ss ;
	FILE_DESCRIPTOR_OR_ERROR fd = in->pown->file_descriptor ;

	if ( ioctl( fd, TIOCGSERIAL, &ss ) != 0 ) {
		LEVEL_DEBUG("PBM: cannot read serial settings") ;
		return ;
	}
	if ( Globals.pbm_lowlatency ) {
		ss.flags |= ASYNC_LOW_LATENCY ;
	} else {
		ss.flags &= ~ASYNC_LOW_LATENCY ;
	}
	if ( ioctl( fd, TIOCSSERIAL, &ss ) != 0 ) {
		LEVEL_DEBUG("PBM: cannot change the latency setting") ;
	}
#else
	(void) in ;
#endif
}

/* Open the port again after an error. Often the PBM still runs at the same
   rate (only an answer was lost): then do not restart it, another channel may
   be busy with a conversion. */
static GOOD_OR_BAD PBM_still_running(struct connection_in * in, unsigned int * version)
{
	struct port_in * pin = in->pown ;
	struct timeval timeout = pin->timeout ;
	GOOD_OR_BAD ret ;

	if ( pin->baud == B9600 ) {
		return gbBAD ; // not set up yet
	}
	RETURN_BAD_IF_BAD( COM_open(in->master.pbm.head) ) ;
	PBM_low_latency(in->master.pbm.head) ;
	PBM_slurp(in) ;

	pin->timeout.tv_sec = 0 ;
	pin->timeout.tv_usec = PBM_FIRST_ANSWER_US ;
	ret = PBM_firmware(in, version) ;
	pin->timeout = timeout ;

	return ( GOOD(ret) && *version != 0 ) ? gbGOOD : gbBAD ;
}

/* Open the port, start the PBM from the beginning and set the rate */
static GOOD_OR_BAD PBM_restart(struct connection_in * in, unsigned int * version)
{
	struct port_in * pin = in->pown ;

	pin->baud = B9600;
	RETURN_BAD_IF_BAD( COM_open(in->master.pbm.head ) ) ;
	PBM_low_latency(in->master.pbm.head) ;
	PBM_channel_unknown(in) ;
	RETURN_BAD_IF_BAD( PBM_version_wake(in, NULL) ) ;

	// same rate as chosen at detection, also for the extended commands
	pin->baud = B115200;
	PBM_set_baud(in);
	return PBM_firmware(in, version) ;
}

static GOOD_OR_BAD PBM_reconnect( const struct parsedname  *pn )
{
	struct connection_in * in = pn->selected_connection ;
	struct port_in * pin = in->pown ;
	struct connection_in * channel ;
	unsigned int version ;

	COM_close(in->master.pbm.head ) ;
	if ( BAD( PBM_still_running(in, &version) ) ) {
		COM_close(in->master.pbm.head) ;
		if ( BAD( PBM_restart(in, &version) ) ) {
			COM_close(in->master.pbm.head) ;
			pin->baud = B9600 ;
			LEVEL_DEFAULT("PBM: detection error");
			return gbBAD;
		}
	}

	// the firmware may have been updated, or another PBM connected
	if ( version != 0 && version != in->master.pbm.version ) {
		LEVEL_CONNECT("PBM firmware changed from %u.%u to %u.%u", in->master.pbm.version >> 16, in->master.pbm.version & 0xFFFF, version >> 16, version & 0xFFFF);
		PBM_set_firmware(in, version);
	}

	// one reconnect is enough for all channels of the port
	for ( channel = pin->first ; channel != NO_CONNECTION ; channel = channel->next ) {
		channel->reconnect_state = reconnect_ok ;
		channel->AnyDevices = anydevices_unknown ;
	}
	return gbGOOD;
}

static void PBM_set_baud(struct connection_in * in)
{
	struct port_in * pin = in->pown ;
	char * speed_code ;

	if ( pin->type == ct_telnet ) {
		// telnet pinned at 115200
		return ;
	}
	LEVEL_DEBUG("PBM baud set to %d" ,COM_BaudRate(pin->baud));

	COM_BaudRestrict( &(pin->baud), B9600, B19200, B38400, B57600, B115200, B230400 ) ;

	LEVEL_DEBUG("PBM baud checked, now %d",COM_BaudRate(pin->baud));
	// Find rate parameter
	switch ( pin->baud ) {
		case B9600:
			// the BREAK restarts the PBM: it comes back at 9600 baud
			PBM_channel_unknown(in) ;
			COM_break(in) ;
			COM_change(in) ;
			PBM_wait_bootloader(in) ;
			return ;
		case B19200:
			speed_code = "," ;
			break ;
		case B38400:
			speed_code = "`" ;
			break ;
#ifdef B57600
		/* MacOSX support max 38400 in termios.h ? */
		case B57600:
			speed_code = "^" ;
			break ;
#endif
		case B115200:
			speed_code = "=" ;
			break ;
		case B230400:
			speed_code = "$" ;
			break ;
		default:
			LEVEL_DEBUG("PBM: Unrecognized baud rate");
			return ;
	}

	LEVEL_DEBUG("PBM change baud string <%s>",speed_code);
	PBM_flush(in);
	if ( BAD( PBM_write(PBM_string(speed_code), 1, in) ) ) {
		LEVEL_DEBUG("PBM change baud error -- will return to 9600");
		pin->baud = B9600 ;
		++in->changed_bus_settings ;
		return ;
	}


	// Send configuration change
	PBM_flush(in);

	// Change OS view of rate
	UT_delay(5);
	COM_change(in) ;
	UT_delay(5);
	PBM_slurp(in);

	return ;
}

static void PBM_flush( struct connection_in * in )
{
	COM_flush(in->master.pbm.head) ;
}

static GOOD_OR_BAD PBM_SelectChannel(struct connection_in * in)
{
	BYTE buf[2+in->CRLF_size] ;
	char resp[1+in->CRLF_size];

	if ( in->master.pbm.head->master.pbm.selected_channel == in->channel ) {
		return gbGOOD ; // already selected, the firmware keeps it
	}

	buf[0] = 'c';			//select port
	buf[1] = '1' + in->channel;
	LEVEL_DEBUG("PBM channel: %d",in->channel);
	if ( BAD( PBM_write(buf, 2, in) ) || BAD( PBM_read(PBM_string(resp), 1, in) ) ) {
		PBM_channel_unknown(in) ;
		return gbBAD ;
	}
	in->master.pbm.head->master.pbm.selected_channel = in->channel ;
	return gbGOOD ;
}

/* The firmware changes its channel only with 'c' and with the channel of an
 * extended command (and at a restart). After an error the state is unknown */
static void PBM_channel_unknown(struct connection_in * in)
{
	in->master.pbm.head->master.pbm.selected_channel = -1 ;
}

/* Write an extended command, which carries the channel and selects it */
static GOOD_OR_BAD PBM_write_channel(const BYTE * buf, size_t size, struct connection_in *in)
{
	if ( BAD( PBM_write(buf, size, in) ) ) {
		PBM_channel_unknown(in) ;
		return gbBAD ;
	}
	in->master.pbm.head->master.pbm.selected_channel = in->channel ;
	return gbGOOD ;
}

// Evaluate response from master and map into OWFS codes
static RESET_TYPE PBM_eval_reset_resp(BYTE resp, struct connection_in * in)
{
	switch (resp) {

	case 'P':
		in->AnyDevices = anydevices_yes;
		return BUS_RESET_OK;
	case 'N':
		in->AnyDevices = anydevices_no;
		return BUS_RESET_OK;
	case 'S':
		return BUS_RESET_SHORT;
	case 'V':	// line connected with VCC
	case 'Q':	// error supplying VCC
		LEVEL_CONNECT("PBM reports bus problem '%c' on channel %d", resp, in->channel + 1);
		return BUS_RESET_SHORT;
	default:
		LEVEL_DEBUG("Unknown PBM response %c", resp);
		PBM_slurp(in);
		return BUS_RESET_ERROR;
	}
}

static RESET_TYPE PBM_reset(const struct parsedname *pn)
{
	struct connection_in * in = pn->selected_connection;
	BYTE resp[1+in->CRLF_size];

	if (in->changed_bus_settings > 0) {
		--in->changed_bus_settings ;
		PBM_set_baud(in);	// reset paramters
	} else {
		PBM_flush(in);
	}

	if ( BAD(PBM_SelectChannel(in)) ) {
		return BUS_RESET_ERROR ;
	};
	
	if ( BAD( PBM_write(PBM_string("r"), 1, in) ) || BAD( PBM_read(resp, 1, in) ) ) {
		LEVEL_DEBUG("Error resetting PBM device");
		PBM_slurp(in);
		return BUS_RESET_ERROR;
	}

	// Evaluate response
	return PBM_eval_reset_resp(resp[0], in);
}

static RESET_TYPE PBM_reset_ext(const struct parsedname *pn)
{
	struct connection_in * in = pn->selected_connection;
	BYTE resp[1+in->CRLF_size];
	BYTE buf[4];

	if (in->changed_bus_settings > 0) {
		--in->changed_bus_settings ;
		PBM_set_baud(in);	// reset paramters
	} else {
		PBM_flush(in);
	}

	LEVEL_DEBUG("PBM channel: %d",in->channel);

	buf[0] = '\\';			//put in extended mode
	buf[1] = 'S';			//put in select cmd
	buf[2] = '1' + in->channel;	//put in channel
	buf[3] = '\r';			//end

	if ( BAD( PBM_write_channel(buf, 4, in) ) || BAD( PBM_read(resp, 1, in) ) ) {
		LEVEL_DEBUG("Error resetting PBM device");
		PBM_slurp(in);
		return BUS_RESET_ERROR;
	}

	// Evaluate response
	return PBM_eval_reset_resp(resp[0], in);
}

static enum search_status PBM_next_both(struct device_search *ds, const struct parsedname *pn)
{
	struct connection_in * in = pn->selected_connection ;

	//Special case for DS2409 hub, use low-level code
	if ( pn->ds2409_depth>0 ) {
		return search_error ;
	}

	if (ds->LastDevice) {
		return search_done;
	}

	if (ds->index == -1) {
		/* Call version specific directoy function */
		if ( BAD(in->master.pbm.directory(ds, in)) ) {
			return search_error;
		}
	}

	// LOOK FOR NEXT ELEMENT
	++ds->index;
	LEVEL_DEBUG("PBM slave index %d", ds->index);

	switch ( DirblobGet(ds->index, ds->sn, &(ds->gulp) ) ) {
		case 0:
			LEVEL_DEBUG("SN found: " SNformat, SNvar(ds->sn));
			return search_good;
		case -ENODEV:
		default:
			ds->LastDevice = 1;
			LEVEL_DEBUG("SN finished");
			return search_done;
	}
}

static void PBM_slurp(struct connection_in *in)
{
	PBM_channel_unknown(in) ; // called after errors: state of the firmware unknown
	if ( FILE_DESCRIPTOR_NOT_VALID( in->pown->file_descriptor ) ) {
		return ; // COM_slurp would open the port again
	}
	COM_slurp(in->master.pbm.head);
}

static GOOD_OR_BAD PBM_read(BYTE * buf, size_t size, struct connection_in *in)
{
	return PBM_read_true_length( buf, size+in->CRLF_size, in) ;
}

static GOOD_OR_BAD PBM_read_true_length(BYTE * buf, size_t size, struct connection_in *in)
{
	return COM_read( buf, size, in->master.pbm.head ) ;
}

// Write a string to the serial port
// return 0=good,
//          -EIO = error
//Special processing for the remote hub (add 0x0A)
static GOOD_OR_BAD PBM_write(const BYTE * buf, size_t size, struct connection_in *in)
{
	// not COM_write: it opens a lost port again without a word, but then the
	// PBM may be at 9600 baud or have another firmware
	if ( GOOD( COM_write_simple( buf, size, in->master.pbm.head ) ) ) {
		return gbGOOD ;
	}
	if ( FILE_DESCRIPTOR_NOT_VALID( in->pown->file_descriptor ) ) {
		PBM_need_reconnect(in) ;
	}
	return gbBAD ;
}

/* The port was closed after an error: all channels need PBM_reconnect */
static void PBM_need_reconnect(struct connection_in * in)
{
	struct connection_in * channel ;

	for ( channel = in->pown->first ; channel != NO_CONNECTION ; channel = channel->next ) {
		if ( channel->reconnect_state < reconnect_error ) {
			channel->reconnect_state = reconnect_error ;
		}
	}
}

static GOOD_OR_BAD PBM_search_type(struct device_search *ds, struct connection_in * in)
{
	char resp[3+in->CRLF_size];
	int response_length ;

	response_length = 2 ;

	//Depending on the search type, the PBM search function
	//needs to be selected
	//tEC -- Conditional searching
	//tF0 -- Normal searching
	
	RETURN_BAD_IF_BAD(PBM_SelectChannel(in));

	// Send the configuration command and check response
	if (ds->search == _1W_CONDITIONAL_SEARCH_ROM) {
		RETURN_BAD_IF_BAD(PBM_write(PBM_string("tEC"), 3, in)) ;
		RETURN_BAD_IF_BAD(PBM_read(PBM_string(resp), response_length, in)) ;
		if (memcmp(resp, "EC", 2) != 0) {
			LEVEL_DEBUG("PBM did not change to conditional search");
			return gbBAD;
		}
		LEVEL_DEBUG("PBM set for conditional search");
	} else {
		RETURN_BAD_IF_BAD( PBM_write(PBM_string("tF0"), 3, in));
		RETURN_BAD_IF_BAD(PBM_read(PBM_string(resp), response_length, in));
		if (memcmp(resp, "F0", 2) != 0) {
			LEVEL_DEBUG("PBM did not change to normal search");
			return gbBAD;
		}
		LEVEL_DEBUG("PBM set for normal search");
	}
	return gbGOOD ;
}

// parse sn, check crc and add into directory
static GOOD_OR_BAD PBM_directory_add_sn(struct device_search *ds, ASCII * resp)
{
	BYTE sn[SERIAL_NUMBER_SIZE];

	sn[7] = string2num(&resp[0]);
	sn[6] = string2num(&resp[2]);
	sn[5] = string2num(&resp[4]);
	sn[4] = string2num(&resp[6]);
	sn[3] = string2num(&resp[8]);
	sn[2] = string2num(&resp[10]);
	sn[1] = string2num(&resp[12]);
	sn[0] = string2num(&resp[14]);
	LEVEL_DEBUG("SN found: " SNformat, SNvar(sn));

	// CRC check
	if (CRC8(sn, SERIAL_NUMBER_SIZE) || (sn[0] == 0x00)) {
		LEVEL_DEBUG("BAD family or CRC8");
		// remember error and read the rest
		return gbBAD;
	} else {
		DirblobAdd(sn, &(ds->gulp) );
	}
	return gbGOOD;
}

/************************************************************************/
/*									*/
/*	PBM_directory: searches the Directory stores it in a dirblob	*/
/*			& stores in in a dirblob object depending if it */
/*			Supports conditional searches of the bus for 	*/
/*			/alarm directory					*/
/*                                                                      */
/* Only called for the first element, everything else comes from dirblob*/
/* returns 0 even if no elements, errors only on communication errors   */
/*									*/
/************************************************************************/
#define DEVICE_LENGTH  16
#define COMMA_LENGTH 1
#define PLUS_LENGTH 1

static GOOD_OR_BAD PBM_directory(struct device_search *ds, struct connection_in * in)
{
	char resp[DEVICE_LENGTH+COMMA_LENGTH+PLUS_LENGTH+in->CRLF_size];

	DirblobClear( &(ds->gulp) );

	// Send the configuration command and check response
	RETURN_BAD_IF_BAD( PBM_search_type( ds, in )) ;

	LEVEL_DEBUG("PBM channel: %d",in->channel);

	// send the first search
	RETURN_BAD_IF_BAD(PBM_write(PBM_string("f"), 1, in)) ;

	//One needs to check the first character returned.
	//If nothing is found, the link will timeout rather then have a quick
	//return.  This happens when looking at the alarm directory and
	//there are no alarms pending
	//So we grab the first character and check it.  If not an E leave it
	//in the resp buffer and get the rest of the response from the PBM
	//device

	RETURN_BAD_IF_BAD(PBM_read(PBM_string(resp), 1, in)) ;
	
	switch (resp[0]) {
		case 'E':
			LEVEL_DEBUG("PBM returned E: No devices in alarm");
			// pass through
			__attribute__ ((fallthrough));
		case 'N':
			// the CRLF was read together with the first character
			LEVEL_DEBUG("PBM returned E or N: Empty bus");
			if (ds->search != _1W_CONDITIONAL_SEARCH_ROM) {
				in->AnyDevices = anydevices_no;
			}
			return gbGOOD ;
		case 'R':
			// search data error (firmware >= 0.153). In a conditional search
			// it is also the answer when no device is in alarm state.
			if (ds->search == _1W_CONDITIONAL_SEARCH_ROM) {
				LEVEL_DEBUG("PBM returned R: No devices in alarm");
				return gbGOOD ;
			}
			LEVEL_DEBUG("PBM returned R: search data error");
			return gbBAD ;
		default:
			break ;
	}
	
	if ( BAD(PBM_read(PBM_string(&resp[1+in->CRLF_size]), DEVICE_LENGTH+COMMA_LENGTH+PLUS_LENGTH-1-in->CRLF_size, in)) ) {
		return gbBAD;
	}

	// Check if we should start scanning
	switch (resp[0]) {
	case '*':
	case '-':
	case '+':
		if (ds->search != _1W_CONDITIONAL_SEARCH_ROM) {
			in->AnyDevices = anydevices_yes;
		}
		break;
	default:
		LEVEL_DEBUG("PBM_search unrecognized case");
		return gbBAD;
	}

	/* Join the loop after the first query -- subsequent handled differently */
	while ((resp[0] == '+') || (resp[0] == '-') || (resp[0] == '*')) {

		RETURN_BAD_IF_BAD(PBM_directory_add_sn(ds, &resp[2]));

		switch (resp[0]) {
		case '+':
			// get next element
			if ( BAD(PBM_write(PBM_string("n"), 1, in))) {
				return gbBAD;
			}
			if ( BAD(PBM_read(PBM_string((resp)), DEVICE_LENGTH+COMMA_LENGTH+PLUS_LENGTH, in)) ) {
				return gbBAD;
			}
			break;
		case '-':
			return gbGOOD;
		case '*':
			// More devices detected
			return gbGOOD;
		default:
			break;
		}
	}

	return gbGOOD;
}

/* Extended version, does not poll for further id's */
static GOOD_OR_BAD PBM_directory_ext(struct device_search *ds, struct connection_in * in)
{
	char resp[DEVICE_LENGTH+COMMA_LENGTH+PLUS_LENGTH+in->CRLF_size];
	BYTE buf[10];
	GOOD_OR_BAD crcerr = gbGOOD;
	int poll_devs = 1;

	DirblobClear( &(ds->gulp) );

	LEVEL_DEBUG("PBM channel: %d",in->channel);

	buf[0] = '\\';
	buf[1] = ds->search == _1W_CONDITIONAL_SEARCH_ROM ? 'F' : 'f';
	buf[2] = '1' + in->channel;

	// send the first search
	RETURN_BAD_IF_BAD(PBM_write_channel(buf, 3, in)) ;

	//One needs to check the first character returned.
	//If nothing is found, the master will timeout rather then have a quick
	//return.  This happens when looking at the alarm directory and
	//there are no alarms pending
	//So we grab the first character and check it.  If not an E leave it
	//in the resp buffer and get the rest of the response from the PBM
	//device

	if ( BAD(PBM_read(PBM_string(resp), 1, in)) ) {
		++in->reconnect_state ;	// like a failed reset
		return gbBAD ;
	}

	switch (resp[0]) {
		case 'E':
			LEVEL_DEBUG("PBM returned E: No devices in alarm");
			// pass through
			__attribute__ ((fallthrough));
		case 'N':
			// the CRLF was read together with the first character
			LEVEL_DEBUG("PBM returned E or N: Empty bus");
			if (ds->search != _1W_CONDITIONAL_SEARCH_ROM) {
				in->AnyDevices = anydevices_no;
			}
			return gbGOOD ;
		case 'R':
			// search data error (firmware >= 0.153). In a conditional search
			// it is also the answer when no device is in alarm state.
			if (ds->search == _1W_CONDITIONAL_SEARCH_ROM) {
				LEVEL_DEBUG("PBM returned R: No devices in alarm");
				return gbGOOD ;
			}
			LEVEL_DEBUG("PBM returned R: search data error");
			return gbBAD ;
		default:
			break ;
	}

	if ( BAD(PBM_read(PBM_string(&resp[1+in->CRLF_size]), DEVICE_LENGTH+COMMA_LENGTH+PLUS_LENGTH-1-in->CRLF_size, in)) ) {
		return gbBAD;
	}
//	Debug_Bytes( "PBM returned", resp, DEVICE_LENGTH+COMMA_LENGTH+PLUS_LENGTH) ;
	// Check if we should start scanning
	switch (resp[0]) {
		case '*':
		case '-':
		case '+':
			if (ds->search != _1W_CONDITIONAL_SEARCH_ROM) {
				in->AnyDevices = anydevices_yes;
			}
			break;
		default:
			LEVEL_DEBUG("PBM_search unrecognized case");
			return gbBAD;
	}

	/* Join the loop after the first query -- subsequent handled differently */
	while (poll_devs) {
		// parse sn, check crc and add into directory
		crcerr |= PBM_directory_add_sn(ds, &resp[2]);

		switch (resp[0]) {
			case '+':
				// get next element: first marker and CRLF only, the firmware
				// ends the list with a short "R" if the search fails midway
				if ( BAD(PBM_read(PBM_string(resp), 1, in)) ) {
					return gbBAD;
				}
				if ( resp[0] == 'R' || resp[0] == 'N' ) {
					LEVEL_DEBUG("PBM search aborted with %c", resp[0]);
					return gbBAD;
				}
				if ( BAD(PBM_read(PBM_string(&resp[1+in->CRLF_size]), DEVICE_LENGTH+COMMA_LENGTH+PLUS_LENGTH-1-in->CRLF_size, in)) ) {
					return gbBAD;
				}
//				Debug_Bytes( "PBM returned", resp, DEVICE_LENGTH+COMMA_LENGTH+PLUS_LENGTH) ;
				break;
			case '-':
				// no more devices detected
			case '*':
				// More devices detected
				poll_devs = 0;
				break;
			default:
				poll_devs = 0;
				crcerr = gbBAD;
				break;
		}
	}

	return crcerr;
}

static void PBM_close(struct connection_in *in)
{
	// the standard COM_free routine cleans up the connection
	(void) in ;
}

static GOOD_OR_BAD PBM_PowerByte(const BYTE data, BYTE * resp, const UINT delay, const struct parsedname *pn)
{
	struct connection_in * in = pn->selected_connection ;
	ASCII buf[3] = "pxx";
	BYTE respond[2+in->CRLF_size] ;
	
	num2string(&buf[1], data);

	RETURN_BAD_IF_BAD(PBM_SelectChannel(in));
	
	RETURN_BAD_IF_BAD(PBM_write(PBM_string(buf), 3, in) ) ;

	// flush the buffers
	RETURN_BAD_IF_BAD(PBM_write(PBM_string("\r"), 1, in) ) ;
	
	RETURN_BAD_IF_BAD( PBM_readback_data( PBM_string(respond), 2, in) ) ;
	
	resp[0] = string2num((const ASCII *) respond);

	/* Release port mutex to give others a chance to access buses on the same port */
	PORTUNLOCKIN(in);

	/* delay */
	UT_delay(delay);

	/* lock the port again, the channel stayed locked: no other request
	   can come between the power byte and the rest of the transaction */
	PORTLOCKIN(in);

	return gbGOOD ;
}

//  _sendback_bits
//  Send data and return response block
//  return 0=good
static GOOD_OR_BAD PBM_PowerBit(const BYTE data, BYTE * resp, const UINT delay, const struct parsedname *pn)
{
	struct connection_in * in = pn->selected_connection ;
	BYTE buf[2+1+1+in->CRLF_size] ;
	
	buf[0] = '~';			//put in power bit mode
	buf[1] = data ? '1' : '0' ;
	
	// send to PBM (wait for final CR)
	RETURN_BAD_IF_BAD(PBM_SelectChannel(in));
	RETURN_BAD_IF_BAD(PBM_write(buf, 2, in) ) ;

	/* Release port mutex to give others a chance to access buses on the same port */
	PORTUNLOCKIN(in);

	// delay
	UT_delay(delay);

	/* lock the port again, the channel stayed locked */
	PORTLOCKIN(in);

	// // take out of power bit mode
	RETURN_BAD_IF_BAD(PBM_write(PBM_string("\r"), 1, in) ) ;
		
	// read back
	RETURN_BAD_IF_BAD( PBM_readback_data(buf, 1, in) ) ;
	
	// place data (converted back to hex) in resp
	resp[0] = (buf[0]=='0') ? 0x00 : 0xFF ;
	return gbGOOD;
}

// Evaluate the status character of a select (\S with ROM id): only 'P' (presence) is good
static GOOD_OR_BAD PBM_eval_select_resp(BYTE resp, struct connection_in * in)
{
	switch (resp) {
	case 'P':
		in->AnyDevices = anydevices_yes;
		in->reconnect_state = reconnect_ok;
		return gbGOOD;
	case 'N':
		in->AnyDevices = anydevices_no;
		in->reconnect_state = reconnect_ok;
		LEVEL_DEBUG("PBM select: no presence pulse");
		return gbBAD;
	case 'S':	// line shorted
	case 'V':	// line connected with VCC
	case 'Q':	// error supplying VCC
		STAT_ADD1_BUS(e_bus_short_errors, in);
		LEVEL_CONNECT("PBM select: bus problem '%c' on channel %d", resp, in->channel + 1);
		return gbBAD;
	default:
		LEVEL_DEBUG("PBM select: unknown response %c", resp);
		PBM_slurp(in);
		return gbBAD;
	}
}

//  _sendback_data
//  Send data and return response block
//  return 0=good
static GOOD_OR_BAD PBM_sendback_data(const BYTE * data, BYTE * resp, const size_t size, const struct parsedname *pn)
{
	struct connection_in * in = pn->selected_connection ;
	size_t left = size;
	size_t location = 0 ;
	BYTE buf[1+PBM_SEND_SIZE*2+1+1+in->CRLF_size] ;

	if (size == 0) {
		return gbGOOD;
	}
	
	RETURN_BAD_IF_BAD(PBM_SelectChannel(in));

	//Debug_Bytes( "PBM sendback send", data, size) ;
	while (left > 0) {
		// Loop through taking only 32 bytes at a time
		size_t this_length = (left > PBM_SEND_SIZE) ? PBM_SEND_SIZE : left;
		size_t this_length2 = 2 * this_length ; // doubled for switch from hex to ascii
		
		buf[0] = 'b';			//put in byte mode
		bytes2string((char *) &buf[1], &data[location], this_length); // load in data as ascii data
		buf[1+this_length2] = '\r';	// take out of byte mode
		
		// send to PBM
		RETURN_BAD_IF_BAD(PBM_write(buf, 1+this_length2+1, in) ) ;
		
		// read back
		RETURN_BAD_IF_BAD( PBM_readback_data(buf, this_length2, in) ) ;
		
		// place data (converted back to hex) in resp
		string2bytes((char *) buf, &resp[location], this_length);
		left -= this_length;
		location += this_length ;
	}
	//Debug_Bytes( "PBM sendback get", resp, size) ;
	return gbGOOD;
}

//  _sendback_data
//  Send data and return response block
//  return 0=good
static GOOD_OR_BAD PBM_sendback_data_ext(const BYTE * data, BYTE * resp, const size_t size, const struct parsedname *pn)
{
	struct connection_in * in = pn->selected_connection ;
	size_t left = size;
	size_t location = 0 ;
	BYTE buf[3+PBM_SEND_SIZE_EXT*2+1+in->CRLF_size] ;	// \b, channel, data, CR

	if (size == 0) {
		return gbGOOD;
	}

	//Debug_Bytes( "PBM sendback send", data, size) ;
	while (left > 0) {
		// Loop through taking only PBM_SEND_SIZE_EXT bytes at a time
		size_t this_length = (left > PBM_SEND_SIZE_EXT) ? PBM_SEND_SIZE_EXT : left;
		size_t this_length2 = 2 * this_length ; // doubled for switch from hex to ascii

		buf[0] = '\\';			//put in extended mode
		buf[1] = 'b';			//put in byte mode
		buf[2] = '1' + in->channel;	//put in channel
		bytes2string((char *) &buf[3], &data[location], this_length); // load in data as ascii data
		buf[3+this_length2] = '\r';	// take out of byte mode

		// send to PBM
		RETURN_BAD_IF_BAD(PBM_write_channel(buf, 1+this_length2+3, in) ) ;

		// read back
		RETURN_BAD_IF_BAD( PBM_readback_data(buf, this_length2, in) ) ;

		// place data (converted back to hex) in resp
		string2bytes((char *) buf, &resp[location], this_length);
		left -= this_length;
		location += this_length ;
	}
	//Debug_Bytes( "PBM sendback get", resp, size) ;
	return gbGOOD;
}

//  _select_and_sendback
//  Select, Send data and return response block
//  return 0=good
static GOOD_OR_BAD PBM_select_and_sendback(const BYTE * data, BYTE * resp, const size_t len, const struct parsedname *pn)
{
	struct connection_in * in = pn->selected_connection ;
	size_t this_length = (len > PBM_SEND_SIZE_EXT) ? PBM_SEND_SIZE_EXT : len;
	size_t this_length2 = 2 * this_length ; // doubled for switch from hex to ascii
	size_t offset = 3 + 2 * SERIAL_NUMBER_SIZE; // \S, channel, ROM id as ascii
	// command: offset + data + '\r'   answer: status + data + CRLF
	BYTE buf[3 + 2*SERIAL_NUMBER_SIZE + 2*PBM_SEND_SIZE_EXT + 1 + in->CRLF_size] ;

	LEVEL_DEBUG("PBM channel: %d",in->channel);

	if ( pn->selected_device == NO_DEVICE || pn->selected_device == DeviceThermostat ) {
		// no ROM id to match (e.g. skip ROM for all devices): reset, then plain data
		RETURN_BAD_IF_BAD( PBM_select(pn) ) ;
		return PBM_sendback_data_ext(data, resp, len, pn) ;
	}

	buf[0] = '\\';			//Extended command
	buf[1] = 'S';
	buf[2] = '1' + in->channel;
	bytes2string((char *) &buf[3],  pn->sn, SERIAL_NUMBER_SIZE); // load in data as ascii data
	bytes2string((char *) &buf[offset], data, this_length); // load in data as ascii data
	buf[offset+this_length2] = '\r';	// take out of select mode

	RETURN_BAD_IF_BAD(PBM_write_channel(buf, offset+this_length2+1, in) ) ;

	// read back: status character, then the data
	if ( BAD( PBM_readback_data(buf, 1+this_length2, in) ) ) {
		++in->reconnect_state ;	// like a failed reset
		return gbBAD ;
	}
	RETURN_BAD_IF_BAD( PBM_eval_select_resp(buf[0], in) ) ;
	string2bytes((char *) &buf[1], resp, this_length);

	// rest of a long transaction: device stays selected, channel given explicitly
	return PBM_sendback_data_ext( &data[this_length], &resp[this_length], len-this_length, pn ) ;
}

static GOOD_OR_BAD PBM_select(const struct parsedname *pn)
{
	struct connection_in * in = pn->selected_connection ;
	BYTE buf[3+2*SERIAL_NUMBER_SIZE+1+in->CRLF_size] ;	// \S, channel, ROM id, CR

	if ( pn->selected_device == NO_DEVICE || pn->selected_device == DeviceThermostat ) {
		// reset only, like the generic BUS_select
		return PBM_reset_ext(pn)==BUS_RESET_OK ? gbGOOD : gbBAD ;
	}

	buf[0] = '\\';			//Extended command
	buf[1] = 'S';
	buf[2] = '1' + in->channel;
	bytes2string((char *) &buf[3],  pn->sn, SERIAL_NUMBER_SIZE); // load in data as ascii data
	buf[3+2*SERIAL_NUMBER_SIZE] = '\r';
	RETURN_BAD_IF_BAD(PBM_write_channel(buf, 3+2*SERIAL_NUMBER_SIZE+1, in) ) ;

	// read back the status character
	if ( BAD( PBM_readback_data(buf, 1, in) ) ) {
		++in->reconnect_state ;	// like a failed reset
		return gbBAD ;
	}
	return PBM_eval_select_resp(buf[0], in) ;
}

//  _sendback_bits
//  Send data and return response block
//  return 0=good
static GOOD_OR_BAD PBM_sendback_bits(const BYTE * databits, BYTE * respbits, const size_t size, const struct parsedname *pn)
{
	struct connection_in * in = pn->selected_connection ;
	size_t left = size;
	size_t location = 0 ;
	BYTE buf[1+PBM_SEND_SIZE+1+1+in->CRLF_size] ;
	
	if (size == 0) {
		return gbGOOD;
	}

	RETURN_BAD_IF_BAD(PBM_SelectChannel(in));

	Debug_Bytes( "PBM sendback bits send", databits, size) ;
	while (left > 0) {
		// Loop through taking only 32 bytes at a time
		size_t this_length = (left > PBM_SEND_SIZE) ? PBM_SEND_SIZE : left;
		size_t i ;
		
		buf[0] = 'j';			//put in bit mode
		for ( i=0 ; i<this_length ; ++i ) {
			buf[i+1] = databits[i+location] ? '1' : '0' ;
		}
		buf[1+this_length] = '\r';	// take out of bit mode
		
		// send to PBM
		RETURN_BAD_IF_BAD(PBM_write(buf, 1+this_length+1, in) ) ;
		
		// read back
		RETURN_BAD_IF_BAD( PBM_readback_data(buf, this_length, in) ) ;
		
		// place data (converted back to hex) in resp
		for ( i=0 ; i<this_length ; ++i ) {
			respbits[i+location] = (buf[i]=='0') ? 0x00 : 0xFF ;
		}
		left -= this_length;
		location += this_length ;
	}
	Debug_Bytes( "PBM sendback bits success", respbits, size) ;
	return gbGOOD;
}

static GOOD_OR_BAD PBM_readback_data( BYTE * buf, const size_t size, struct connection_in * in)
{
	// read back
	RETURN_BAD_IF_BAD( PBM_read(buf, size, in) ) ;
	// '!' never belongs to an answer: the firmware (>= 0.154) dropped
	// the command because its receive buffer overflowed
	if ( memchr( buf, '!', size + in->CRLF_size ) != NULL ) {
		LEVEL_CONNECT("PBM receive buffer overflow, command dropped on channel %d", in->channel + 1);
		PBM_slurp(in);
		return gbBAD;
	}
	return gbGOOD;
}

SIZE_OR_ERROR PBM_SendCMD(BYTE * tx, const size_t size, BYTE * rx, const size_t rxsize, struct connection_in * in, int tout)
{
	size_t actual_size;
	struct port_in * pin = in->pown ;

	pin->timeout.tv_sec = tout / 1000;
	pin->timeout.tv_usec = 1000 * (tout % 1000);

	/* write string */
	if (size && BAD( PBM_write(PBM_string(tx), size, in) ) ) {
		LEVEL_DEFAULT("PBM: error sending cmd");
		return 0;
	}

	actual_size = COM_read_with_timeout(PBM_string((rx)), rxsize, in);
	if ( actual_size <= 0) {
		LEVEL_DEBUG("PBM: no answer from device!");
	}
	PBM_slurp( in ) ;
	pin->timeout.tv_sec = Globals.timeout_serial ;
	pin->timeout.tv_usec = 0 ;

	return actual_size;
}
