#pragma once

namespace styx {
  namespace os_thread_test {
    struct shared {
      os::semaphore       gate, back;
      std::atomic<uint32> passed;
      uint32              plain; // written by one thread at a time
    };

    inline void pass_gate( void *p ) {
      shared &s = *static_cast<shared *>( p );
      s.gate.wait();
      s.passed.fetch_add( 1 );
      s.back.post( 1 );
    }

    // Threads run with their data and can be waited for, and each post lets one of them through.
    TEST_CASE( "os_threads_and_semaphore" ) {
      CHECK( os::cpu_count() >= 1 );
      shared s;
      s.passed = 0;
      os::thread t[5];
      for( os::thread &one : t ) {
        one = os::thread{ pass_gate, &s, 0 };
        REQUIRE( os::start_thread( one ) );
      }
      s.gate.post( 2 );
      s.back.wait();
      s.back.wait();
      CHECK( s.passed.load() == 2 ); // the other three can't have passed
      s.gate.post( 3 );
      for( os::thread &one : t ) {
        os::join_thread( one );
      }
      CHECK( s.passed.load() == 5 );
    }

    inline void answer( void *p ) {
      shared &s = *static_cast<shared *>( p );
      os::set_priority( os::priority_low );
      for( uint32 i = 0; i < 200; ++i ) {
        s.gate.wait();
        ++s.plain;
        s.back.post( 1 );
      }
    }

    // What was written before a post is seen after the wait it ends, both ways. Posts made before
    // anyone waits are kept.
    TEST_CASE( "os_semaphore_there_and_back" ) {
      shared s;
      s.plain      = 0;
      os::thread t = { answer, &s, 0 };
      REQUIRE( os::start_thread( t ) );
      bool in_turn = true;
      for( uint32 i = 0; i < 100; ++i ) {
        s.plain += 10;
        s.gate.post( 1 );
        s.back.wait();
        in_turn = in_turn && s.plain == ( i + 1 ) * 11;
        os::pause();
      }
      CHECK( in_turn );
      s.gate.post( 100 );
      os::join_thread( t );
      CHECK( s.plain == 1200 );
    }

    inline uint32 cpus_in( const os::cpu_set &s ) {
      uint32 n = 0;
      for( uint64 bits : s.bits ) {
        for( ; bits != 0; bits &= bits - 1 ) {
          ++n;
        }
      }
      return n;
    }

    inline bool same_cpus( const os::cpu_set &a, const os::cpu_set &b ) {
      return std::memcmp( &a, &b, sizeof( a ) ) == 0;
    }

    struct tied {
      os::cpu_set last, before, during, after;
    };
    inline void tie( void *p ) {
      tied &t  = *static_cast<tied *>( p );
      t.last   = os::core_cpus( os::core_count() - 1 );
      t.before = os::stay_on( t.last );
      t.during = os::stay_on( t.before );
      t.after  = os::stay_on( t.before );
      os::stay_on( os::cpu_set{} ); // changes nothing
    }

    // Every CPU of the process is in one core, and a thread can be tied to one and let go again.
    TEST_CASE( "os_cores" ) {
      const uint32 cores = os::core_count();
      CHECK( cores >= 1 );
      CHECK( cores <= os::cpu_count() );
      CHECK( cpus_in( os::core_cpus( cores ) ) == 0 );
      tied       t   = {};
      os::thread one = { tie, &t, 0 }; // a thread of its own, so that this one stays as it is
      REQUIRE( os::start_thread( one ) );
      os::join_thread( one );
#if !defined( __APPLE__ )
      os::cpu_set all    = {};
      uint32      n      = 0;
      bool        apart  = true;
      bool        filled = true;
      for( uint32 i = 0; i < cores; ++i ) {
        const os::cpu_set c = os::core_cpus( i );
        filled              = filled && cpus_in( c ) != 0;
        n += cpus_in( c );
        for( uint32 k = 0; k < 16; ++k ) {
          apart = apart && ( all.bits[k] & c.bits[k] ) == 0;
          all.bits[k] |= c.bits[k];
        }
      }
      CHECK( apart );
      CHECK( filled );
      CHECK( n == os::cpu_count() );
      CHECK( same_cpus( t.before, all ) );
      CHECK( same_cpus( t.during, t.last ) );
      CHECK( same_cpus( t.after, t.before ) );
#endif
    }
  } // namespace os_thread_test
} // namespace styx
