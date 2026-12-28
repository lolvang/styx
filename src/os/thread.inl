#if defined( _WIN32 )
#include "helpers/win32.h"
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h> // _mm_pause, __yield
#endif

namespace styx {
  namespace os {
    namespace helpers {
      inline unsigned long __stdcall thread_main( void *p ) {
        const thread *t = static_cast<const thread *>( p );
        t->fn( t->data );
        return 0;
      }
    } // namespace helpers

    inline bool start_thread( thread &t ) {
      t.handle = reinterpret_cast<uintptr>(
        CreateThread( nullptr, 0, helpers::thread_main, &t, 0, nullptr )
      );
      return t.handle != 0;
    }

    inline void join_thread( thread &t ) {
      WaitForSingleObject( reinterpret_cast<void *>( t.handle ), helpers::win32_infinite );
      CloseHandle( reinterpret_cast<void *>( t.handle ) );
    }

    inline uint32 cpu_count() {
      styx_win32_size own = 0, all = 0;
      GetProcessAffinityMask( GetCurrentProcess(), &own, &all );
      uint32 n = 0;
      for( ; own != 0; own &= own - 1 ) {
        ++n;
      }
      return n != 0 ? n : 1;
    }

    inline void set_priority( priority p ) {
      const int levels[] = { 0, helpers::win32_priority_lowest, helpers::win32_priority_highest };
      SetThreadPriority( GetCurrentThread(), levels[p] );
    }

    inline semaphore::semaphore()
    : handle( reinterpret_cast<uintptr>( CreateSemaphoreA( nullptr, 0, 0x7fffffff, nullptr ) ) ),
      posts( 0 ) {}
    inline semaphore::~semaphore() { CloseHandle( reinterpret_cast<void *>( handle ) ); }
    inline void semaphore::wait() {
      WaitForSingleObject( reinterpret_cast<void *>( handle ), helpers::win32_infinite );
    }
    inline void semaphore::post( uint32 count ) {
      ReleaseSemaphore( reinterpret_cast<void *>( handle ), long( count ), nullptr );
    }
  } // namespace os
} // namespace styx

#else
#include <pthread.h>
#include <unistd.h>

#include <cstring>

#if defined( __APPLE__ )
#include <mach/mach.h>
#include <mach/semaphore.h>
#elif defined( __linux__ )
#include <linux/futex.h>
#include <sched.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#else
#error "styx: no semaphore for this system; add it to os/thread.inl"
#endif

namespace styx {
  namespace os {
    static_assert( sizeof( pthread_t ) <= sizeof( uintptr ), "thread::handle holds it" );

    namespace helpers {
      inline void *thread_main( void *p ) {
        const thread *t = static_cast<const thread *>( p );
        t->fn( t->data );
        return nullptr;
      }
    } // namespace helpers

    inline bool start_thread( thread &t ) {
      pthread_t h;
      if( pthread_create( &h, nullptr, helpers::thread_main, &t ) != 0 ) {
        t.handle = 0;
        return false;
      }
      std::memcpy( &t.handle, &h, sizeof( h ) );
      return true;
    }

    inline void join_thread( thread &t ) {
      pthread_t h;
      std::memcpy( &h, &t.handle, sizeof( h ) );
      pthread_join( h, nullptr );
    }

#if defined( __APPLE__ )
    inline uint32 cpu_count() {
      const long n = sysconf( _SC_NPROCESSORS_ONLN );
      return n > 0 ? uint32( n ) : 1;
    }

    inline void set_priority( priority ) {}

    static_assert( sizeof( semaphore_t ) <= sizeof( uintptr ), "semaphore::handle holds it" );

    inline semaphore::semaphore() : handle( 0 ), posts( 0 ) {
      semaphore_t s = 0;
      semaphore_create( mach_task_self(), &s, SYNC_POLICY_FIFO, 0 );
      handle = uintptr( s );
    }
    inline semaphore::~semaphore() { semaphore_destroy( mach_task_self(), semaphore_t( handle ) ); }
    inline void semaphore::wait() {
      while( semaphore_wait( semaphore_t( handle ) ) == KERN_ABORTED ) { // by a signal
      }
    }
    inline void semaphore::post( uint32 count ) {
      for( uint32 i = 0; i < count; ++i ) {
        semaphore_signal( semaphore_t( handle ) );
      }
    }
#else
    inline uint32 cpu_count() {
      cpu_set_t own;
      CPU_ZERO( &own );
      if( sched_getaffinity( 0, sizeof( own ), &own ) == 0 && CPU_COUNT( &own ) > 0 ) {
        return uint32( CPU_COUNT( &own ) );
      }
      const long n = sysconf( _SC_NPROCESSORS_ONLN ); // more CPUs than a cpu_set_t holds
      return n > 0 ? uint32( n ) : 1;
    }

    inline void set_priority( priority p ) {
      const int levels[] = { 0, 10, -5 }; // nice values, which Linux has per thread
      setpriority( PRIO_PROCESS, id_t( syscall( SYS_gettid ) ), levels[p] );
    }

    inline semaphore::semaphore() : handle( 0 ), posts( 0 ) {}
    inline semaphore::~semaphore() {}
    inline void semaphore::wait() {
      uint32 seen = posts.load( std::memory_order_relaxed );
      for( ;; ) {
        while( seen != 0 ) {
          if(
            posts.compare_exchange_weak(
              seen, seen - 1, std::memory_order_acquire, std::memory_order_relaxed
            )
          ) {
            return;
          }
        }
        // Returns at once if there was a post since.
        syscall( SYS_futex, &posts, FUTEX_WAIT_PRIVATE, 0, nullptr, nullptr, 0 );
        seen = posts.load( std::memory_order_relaxed );
      }
    }
    inline void semaphore::post( uint32 count ) {
      posts.fetch_add( count, std::memory_order_release );
      syscall( SYS_futex, &posts, FUTEX_WAKE_PRIVATE, count, nullptr, nullptr, 0 );
    }
#endif
  } // namespace os
} // namespace styx
#endif

namespace styx {
  namespace os {
    inline void pause() {
#if defined( __aarch64__ )
      __asm__ __volatile__( "isb" ); // yield does nothing on most ARM cores
#elif defined( _M_ARM64 )
      __isb( _ARM64_BARRIER_SY );
#elif defined( __clang__ ) || defined( __GNUC__ )
      __builtin_ia32_pause();
#elif defined( _MSC_VER )
      _mm_pause();
#else
#error "styx: no pause for this compiler; add it to os/thread.inl"
#endif
    }
  } // namespace os
} // namespace styx
