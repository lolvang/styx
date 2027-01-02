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

    namespace helpers {
      inline cpu_set own_cpus() {
        styx_win32_size own = 0, all = 0;
        GetProcessAffinityMask( GetCurrentProcess(), &own, &all );
        cpu_set s = {};
        s.bits[0] = own;
        return s;
      }

      // Which CPUs share what, as Windows tells it: asked once for a whole search.
      struct topology {
        win32_processor_info info[512]; // 64 CPUs at most, and what they share
        uint32               count;
      };
      inline topology read_topology() {
        topology      t;
        unsigned long bytes = sizeof( t.info );
        if( !GetLogicalProcessorInformation(
              reinterpret_cast<struct _SYSTEM_LOGICAL_PROCESSOR_INFORMATION *>( t.info ), &bytes
            ) ) {
          bytes = 0;
        }
        t.count = uint32( bytes / sizeof( t.info[0] ) );
        return t;
      }

      // The CPUs that share this one's core, with itself.
      inline cpu_set siblings_of( uint32 cpu, const topology &t ) {
        const styx_win32_size bit = styx_win32_size( 1 ) << cpu;
        cpu_set               s   = {};
        s.bits[0]                 = bit;
        for( uint32 i = 0; i < t.count; ++i ) {
          if( t.info[i].relation == 0 && ( t.info[i].cpus & bit ) != 0 ) {
            s.bits[0] = t.info[i].cpus;
          }
        }
        return s;
      }
    } // namespace helpers

    inline uint32 cpu_count() {
      uint32 n = 0;
      for( uint64 own = helpers::own_cpus().bits[0]; own != 0; own &= own - 1 ) {
        ++n;
      }
      return n != 0 ? n : 1;
    }

    inline cpu_set stay_on( const cpu_set &cpus ) {
      cpu_set before = {};
      if( cpus.bits[0] != 0 ) {
        before.bits[0] =
          SetThreadAffinityMask( GetCurrentThread(), styx_win32_size( cpus.bits[0] ) );
      }
      return before;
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

#include <cstdio>
#include <cstring>

#if defined( __APPLE__ )
#include <mach/mach.h>
#include <mach/semaphore.h>
#include <sys/sysctl.h>
#elif defined( __linux__ )
#include <fcntl.h>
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

    inline uint32 core_count() {
      int    n     = 0;
      size_t bytes = sizeof( n );
      return sysctlbyname( "hw.physicalcpu", &n, &bytes, nullptr, 0 ) == 0 && n > 0 ? uint32( n ) :
                                                                                      cpu_count();
    }
    inline cpu_set core_cpus( uint32 ) { return cpu_set{}; }
    inline cpu_set stay_on( const cpu_set & ) { return cpu_set{}; }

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

    static_assert( sizeof( cpu_set ) == sizeof( cpu_set_t ), "one is copied to the other" );

    namespace helpers {
      inline cpu_set own_cpus() {
        cpu_set_t own;
        cpu_set   s = {};
        if( sched_getaffinity( 0, sizeof( own ), &own ) == 0 ) {
          std::memcpy( &s, &own, sizeof( s ) );
        }
        return s;
      }

      struct topology {}; // each CPU has a file of its own, read when it is asked for
      inline topology read_topology() { return {}; }

      // The CPUs that share this one's core, with itself; from a list such as "0,16" or "0-1".
      inline cpu_set siblings_of( uint32 cpu, const topology & ) {
        cpu_set s = {};
        char    text[256];
        std::snprintf(
          text, sizeof( text ), "/sys/devices/system/cpu/cpu%u/topology/thread_siblings_list", cpu
        );
        const int     file = ::open( text, O_RDONLY | O_CLOEXEC );
        const ssize_t n    = file >= 0 ? ::read( file, text, sizeof( text ) ) : 0;
        if( file >= 0 ) {
          ::close( file );
        }
        uint32 from = 0, now = 0;
        bool   digits = false, range = false;
        for( ssize_t i = 0; i <= n; ++i ) {
          const char c = i < n ? text[i] : ',';
          if( c >= '0' && c <= '9' ) {
            now    = digits ? now * 10 + uint32( c - '0' ) : uint32( c - '0' );
            digits = true;
            continue;
          }
          if( digits && c == '-' ) {
            from  = now;
            range = true;
          } else if( digits ) {
            for( uint32 k = range ? from : now; k <= now && k < 1024; ++k ) {
              s.bits[k / 64] |= uint64( 1 ) << ( k % 64 );
            }
            range = false;
          }
          digits = false;
        }
        s.bits[cpu / 64] |= uint64( 1 ) << ( cpu % 64 );
        return s;
      }
    } // namespace helpers

    inline cpu_set stay_on( const cpu_set &cpus ) {
      const cpu_set before = helpers::own_cpus();
      cpu_set_t     s;
      std::memcpy( &s, &cpus, sizeof( s ) );
      if( CPU_COUNT( &s ) == 0 || sched_setaffinity( 0, sizeof( s ), &s ) != 0 ) {
        return cpu_set{};
      }
      return before;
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
#if !defined( __APPLE__ )
    namespace helpers {
      inline bool has_cpu( const cpu_set &s, uint32 cpu ) {
        return ( s.bits[cpu / 64] >> ( cpu % 64 ) & 1 ) != 0;
      }

      struct core {
        cpu_set cpus;
        uint32  below; // how many cores come before it; all of them when there is no such core
      };

      inline core find_core( uint32 index ) {
        core           c      = { {}, 0 };
        cpu_set        left   = own_cpus();
        const topology shares = read_topology();
        for( uint32 cpu = 0; cpu < 1024; ++cpu ) {
          if( !has_cpu( left, cpu ) ) {
            continue;
          }
          cpu_set shared = siblings_of( cpu, shares );
          for( uint32 i = 0; i < 16; ++i ) {
            shared.bits[i] &= left.bits[i];
            left.bits[i] &= ~shared.bits[i];
          }
          if( c.below == index ) {
            c.cpus = shared;
            return c;
          }
          ++c.below;
        }
        return c;
      }
    } // namespace helpers

    inline uint32 core_count() {
      const uint32 n = helpers::find_core( ~0u ).below;
      return n != 0 ? n : cpu_count();
    }
    inline cpu_set core_cpus( uint32 core ) { return helpers::find_core( core ).cpus; }
#endif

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
