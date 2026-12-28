/*
    OWFS -- One-Wire filesystem
    OWHTTPD -- One-Wire Web Server
    Written 2003 Paul H Alfille
	email: paul.alfille@gmail.com
	Released under the GPL
	See the header file: ow.h for full attribution
	1wire/iButton system from Dallas Semiconductor
*/

/* locks are to handle multithreading */

#include <config.h>
#include "owfs_config.h"
#include "ow.h"
#include "ow_counters.h"
#include "ow_connection.h"

/* ------- Globals ----------- */

  #ifdef __UCLIBC__
    #if ((__UCLIBC_MAJOR__ << 16)+(__UCLIBC_MINOR__ << 8)+(__UCLIBC_SUBLEVEL__) < 0x00091D)
	/* If uClibc < 0.9.29, then re-initialize internal pthread-structs */
	extern char *__pthread_initial_thread_bos;
	void __pthread_initialize(void);
    #endif							/* UCLIBC_VERSION */
 #endif							/* __UCLIBC__ */

// Global structure holding mutexes
struct mutexes Mutex ;

/* Essentially sets up mutexes to protect global data/devices */
void LockSetup(void)
{
	/* global mutex attribute */
	_MUTEX_ATTR_INIT(Mutex.mattr);

#ifdef __UCLIBC__
#if ((__UCLIBC_MAJOR__ << 16)+(__UCLIBC_MINOR__ << 8)+(__UCLIBC_SUBLEVEL__) < 0x00091D)
	/* If uClibc < 0.9.29, then re-initialize internal pthread-structs
	 * pthread and mutexes doesn't work after daemon() is called and
	 *   the main-process is gone.
	 *
	 * This workaround will probably be fixed in uClibc-0.9.28
	 * Other uClibc developers have noticed similar problems which are
	 * trigged when pthread functions are used in shared libraries. */
	__pthread_initial_thread_bos = NULL;
	__pthread_initialize();

	/* global mutex attribute */
	_MUTEX_ATTR_SET(Mutex.mattr, PTHREAD_MUTEX_ADAPTIVE_NP);
#else /* UCLIBC_VERSION */
	_MUTEX_ATTR_SET(Mutex.mattr, PTHREAD_MUTEX_DEFAULT);
#endif							/* UCLIBC_VERSION */
#define MUTEX_ATTR_INIT_DONE
	_MUTEX_INIT(Mutex.uclibc_mutex);
#endif							/* __UCLIBC__ */

#ifndef MUTEX_ATTR_INIT_DONE
#define MUTEX_ATTR_INIT_DONE
	if ( Globals.locks ) {
		_MUTEX_ATTR_SET(Mutex.mattr, PTHREAD_MUTEX_ERRORCHECK);
	} else {
		_MUTEX_ATTR_SET(Mutex.mattr, PTHREAD_MUTEX_DEFAULT);
	}
#endif
	
	_MUTEX_INIT(Mutex.stat_mutex);
	_MUTEX_INIT(Mutex.controlflags_mutex);
	_MUTEX_INIT(Mutex.fstat_mutex);
	_MUTEX_INIT(Mutex.dir_mutex);
#if OW_USB
	_MUTEX_INIT(Mutex.libusb_mutex);
#endif							/* OW_USB */
	_MUTEX_INIT(Mutex.typedir_mutex);
	_MUTEX_INIT(Mutex.externaldir_mutex);
	_MUTEX_INIT(Mutex.namefind_mutex);
	_MUTEX_INIT(Mutex.aliaslist_mutex);
	_MUTEX_INIT(Mutex.externalcount_mutex);
	_MUTEX_INIT(Mutex.timegm_mutex);
	_MUTEX_INIT(Mutex.detail_mutex);

	RWLOCK_INIT(Mutex.lib);
	RWLOCK_INIT(Mutex.cache);
	RWLOCK_INIT(Mutex.persistent_cache);
	RWLOCK_INIT(Mutex.connin);
	RWLOCK_INIT(Mutex.monitor);
}

/* Connection list lock with a gate for writers.
 *
 * A request holds the read lock from parsing its path until the end, and
 * takes it again for nested paths (siblings, directories). The rwlock
 * prefers readers, so under steady load a writer (USB serial monitor,
 * browse) waits until no request at all is running, which may take many
 * seconds. A writer-preferring rwlock would deadlock on the nested read
 * locks instead.
 *
 * So a waiting writer closes a gate for new requests only: a thread that
 * already holds the read lock passes, the running requests finish, and the
 * writer gets the lock. Helper threads of a request (directory, simultaneous
 * write, presence) call CONNIN_inherit() and pass as well. As a safeguard a
 * reader waits at the gate for at most CONNIN_GATE_MAX_MS. */
#define CONNIN_GATE_MAX_MS 1000
static pthread_mutex_t connin_gate_mutex = PTHREAD_MUTEX_INITIALIZER ;
static pthread_cond_t connin_gate_cond = PTHREAD_COND_INITIALIZER ;
static int connin_writers_waiting = 0 ;
static __thread int connin_depth = 0 ;	// read locks held by this thread

/* The gate waits by a clock that does not jump with the wall time, where
 * available: a time set back must not stretch the wait */
#if defined(__linux__) && defined(CLOCK_MONOTONIC)
#define CONNIN_GATE_CLOCK CLOCK_MONOTONIC
static pthread_once_t connin_gate_once = PTHREAD_ONCE_INIT ;
static void connin_gate_init(void)
{
	pthread_condattr_t attr ;
	if ( pthread_condattr_init( &attr ) == 0 ) {
		if ( pthread_condattr_setclock( &attr, CONNIN_GATE_CLOCK ) == 0 ) {
			pthread_cond_init( &connin_gate_cond, &attr ) ;
		}
		pthread_condattr_destroy( &attr ) ;
	}
}
#else
#define CONNIN_GATE_CLOCK CLOCK_REALTIME
#endif

void CONNIN_read_lock(void)
{
	if ( connin_depth <= 0 ) {
		connin_depth = 0 ;
#if defined(__linux__) && defined(CLOCK_MONOTONIC)
		pthread_once( &connin_gate_once, connin_gate_init ) ;
#endif
		pthread_mutex_lock( &connin_gate_mutex ) ;
		if ( connin_writers_waiting > 0 ) {
			struct timespec until ;
			clock_gettime( CONNIN_GATE_CLOCK, &until ) ;
			until.tv_sec += CONNIN_GATE_MAX_MS / 1000 ;
			until.tv_nsec += (CONNIN_GATE_MAX_MS % 1000) * 1000000L ;
			if ( until.tv_nsec >= 1000000000L ) {
				until.tv_nsec -= 1000000000L ;
				++until.tv_sec ;
			}
			while ( connin_writers_waiting > 0 ) {
				if ( pthread_cond_timedwait( &connin_gate_cond, &connin_gate_mutex, &until ) == ETIMEDOUT ) {
					break ; // never wait longer than without the gate
				}
			}
		}
		pthread_mutex_unlock( &connin_gate_mutex ) ;
	}
	RWLOCK_RLOCK( Mutex.connin ) ;
	++connin_depth ;
}

void CONNIN_read_unlock(void)
{
	if ( connin_depth > 0 ) {
		--connin_depth ;
	}
	RWLOCK_RUNLOCK( Mutex.connin ) ;
}

void CONNIN_write_lock(void)
{
#if defined(__linux__) && defined(CLOCK_MONOTONIC)
	pthread_once( &connin_gate_once, connin_gate_init ) ;
#endif
	pthread_mutex_lock( &connin_gate_mutex ) ;
	++connin_writers_waiting ;
	pthread_mutex_unlock( &connin_gate_mutex ) ;

	RWLOCK_WLOCK( Mutex.connin ) ;

	// holding the lock now: open the gate, new requests wait on the lock itself
	pthread_mutex_lock( &connin_gate_mutex ) ;
	--connin_writers_waiting ;
	pthread_cond_broadcast( &connin_gate_cond ) ;
	pthread_mutex_unlock( &connin_gate_mutex ) ;
}

void CONNIN_write_unlock(void)
{
	RWLOCK_WUNLOCK( Mutex.connin ) ;
}

// a helper thread of a request that holds the read lock
void CONNIN_inherit(void)
{
	if ( connin_depth < 1 ) {
		connin_depth = 1 ;
	}
}
