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
  } // namespace os_thread_test
} // namespace styx
