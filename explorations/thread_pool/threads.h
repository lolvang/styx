// What the pool needs from the system: sleeping until a value changes, a pause while spinning,
// and a thread's priority. Threads themselves are std::thread's, as this is an exploration.
#pragma once
#include <atomic>
#include <thread>

#include "../../src/styx.h"

#if defined( _WIN32 )
extern "C" {
__declspec( dllimport ) void *__stdcall GetCurrentThread( void );
__declspec( dllimport ) int __stdcall   SetThreadPriority( void *thread, int priority );
__declspec( dllimport ) void *__stdcall LoadLibraryA( const char *name );
__declspec( dllimport ) void *__stdcall GetProcAddress( void *module, const char *name );
}
#else
#include <climits>
#include <linux/futex.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>
#endif

namespace trial {
  using namespace styx;

  enum priority : uint32 {
    priority_normal,
    priority_low,  // for work that nobody waits for: gives way to normal threads
    priority_high, // on Linux only with the right to it, otherwise normal
  };

#if defined( _WIN32 )
  // WaitOnAddress and its wakes are in a library of their own, that not every build links.
  struct address_waits {
    int( __stdcall *wait )( volatile void *at, void *expected, usize size, unsigned long ms );
    void( __stdcall *wake_one )( void *at );
    void( __stdcall *wake_all )( void *at );
  };
  inline address_waits load_address_waits() {
    void         *m = LoadLibraryA( "api-ms-win-core-synch-l1-2-0.dll" );
    address_waits w;
    w.wait = reinterpret_cast<decltype( w.wait )>( GetProcAddress( m, "WaitOnAddress" ) );
    w.wake_one =
      reinterpret_cast<decltype( w.wake_one )>( GetProcAddress( m, "WakeByAddressSingle" ) );
    w.wake_all =
      reinterpret_cast<decltype( w.wake_all )>( GetProcAddress( m, "WakeByAddressAll" ) );
    return w;
  }
  inline const address_waits &waits() {
    static const address_waits w = load_address_waits();
    return w;
  }
  // Sleeps while `at` holds `seen`. May return early.
  inline void sleep_on( std::atomic<uint32> &at, uint32 seen ) {
    waits().wait( &at, &seen, sizeof( seen ), 0xffffffffu );
  }
  // These only use the address: what was there may be gone.
  inline void wake_one( std::atomic<uint32> *at ) { waits().wake_one( at ); }
  inline void wake_all( std::atomic<uint32> *at ) { waits().wake_all( at ); }
  inline void set_priority( priority p ) {
    const int levels[] = { 0, -2, 2 };
    SetThreadPriority( GetCurrentThread(), levels[p] );
  }
#else
  inline void sleep_on( std::atomic<uint32> &at, uint32 seen ) {
    syscall( SYS_futex, &at, FUTEX_WAIT_PRIVATE, seen, nullptr, nullptr, 0 );
  }
  inline void wake_one( std::atomic<uint32> *at ) {
    syscall( SYS_futex, at, FUTEX_WAKE_PRIVATE, 1, nullptr, nullptr, 0 );
  }
  inline void wake_all( std::atomic<uint32> *at ) {
    syscall( SYS_futex, at, FUTEX_WAKE_PRIVATE, INT_MAX, nullptr, nullptr, 0 );
  }
  inline void set_priority( priority p ) {
    const int levels[] = { 0, 10, -5 };
    setpriority( PRIO_PROCESS, id_t( syscall( SYS_gettid ) ), levels[p] );
  }
#endif

  inline void pause() {
#if defined( __aarch64__ ) || defined( _M_ARM64 )
    std::this_thread::yield();
#else
    _mm_pause();
#endif
  }

  // Asks for the cache lines of `bytes` at p, without waiting for them.
  inline void fetch( const void *p, usize bytes = 1 ) {
    const uintptr first = reinterpret_cast<uintptr>( p ) / 64 * 64;
    for( uintptr at = first; at < reinterpret_cast<uintptr>( p ) + bytes; at += 64 ) {
#if defined( __clang__ ) || defined( __GNUC__ )
      __builtin_prefetch( reinterpret_cast<const void *>( at ) );
#else
      _mm_prefetch( reinterpret_cast<const char *>( at ), _MM_HINT_T0 );
#endif
    }
  }

  // Seconds of spinning, looked up now and then only, as reading the clock takes longer than a
  // pause.
  struct spin_clock {
    timer::Timer clock;
    uint32       turns = 0;
    fp64         spent = 0;

    // Pauses once; false when `most` seconds have gone.
    bool turn( fp64 most ) {
      if( most <= 0 ) {
        return false;
      }
      pause();
      if( ++turns % 16 == 0 ) {
        spent += clock.tick();
      }
      return spent < most;
    }
  };
} // namespace trial
