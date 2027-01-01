#pragma once

namespace styx {
  namespace pool_test {
    constexpr uint32 most_items = 256;

    inline uint64 turn_over( uint64 x, uint32 turns ) {
      for( uint32 i = 0; i < turns; ++i ) {
        x = styx::helpers::mix( x + 1 );
      }
      return x;
    }

    inline void wait_a_while( fp64 seconds ) {
      timer::Timer clock;
      for( fp64 waited = 0; waited < seconds; waited += clock.tick() ) {
        os::pause();
      }
    }

    // ---- Work ----

    struct item_data {
      uint64              *out;
      std::atomic<uint32> *seen;
      uint32               turns;
    };
    inline void do_items( void *data, uint32 from, uint32 to, thr::worker & ) {
      const item_data d = *static_cast<const item_data *>( data );
      for( uint32 i = from; i < to; ++i ) {
        d.out[i] = turn_over( i, d.turns );
        d.seen[i].fetch_add( 1, std::memory_order_relaxed );
      }
    }

    struct slight_args { // goes along with the message
      uint64 x;
      uint32 turns;
    };
    inline uint64 slight( const slight_args &a, thr::worker & ) {
      return turn_over( a.x, a.turns );
    }

    struct wide_args { // doesn't fit in it
      uint64 x[7];
      uint32 turns;
    };
    struct wide_result {
      uint64 sum;
      uint32 index;
    };
    inline wide_result wide( const wide_args &a, thr::worker &me ) {
      uint64 *room = me.scratch.push_array<uint64>( 7 );
      for( uint32 i = 0; i < 7; ++i ) {
        room[i] = turn_over( a.x[i], a.turns );
      }
      uint64 sum = 0;
      for( uint32 i = 0; i < 7; ++i ) {
        sum += room[i];
      }
      return { sum, me.index };
    }

    inline void count_up( std::atomic<uint32> *const &at, thr::worker & ) { at->fetch_add( 1 ); }

    // Jobs that start jobs.
    struct tree_args {
      uint32 at, depth;
    };
    inline uint64 tree_alone( const tree_args &a ) {
      return a.depth == 0 ? turn_over( a.at, 3 ) :
                            tree_alone( { a.at * 2, a.depth - 1 } ) +
                              tree_alone( { a.at * 2 + 1, a.depth - 1 } );
    }
    inline uint64 tree( const tree_args &a, thr::worker &me ) {
      if( a.depth == 0 ) {
        return turn_over( a.at, 3 );
      }
      if( a.depth % 3 == 0 ) {
        const tree_args both[2]    = { { a.at * 2, a.depth - 1 }, { a.at * 2 + 1, a.depth - 1 } };
        const col::slice<uint64> r = thr::run_all( me, tree, { both, 2 }, me.scratch );
        return r[0] + r[1];
      }
      if( a.depth % 3 == 1 ) {
        const thr::two<uint64> r =
          thr::both( me, tree, { a.at * 2, a.depth - 1 }, { a.at * 2 + 1, a.depth - 1 } );
        return r.a + r.b;
      }
      const thr::job<uint64> other =
        thr::start( me, tree, { a.at * 2 + 1, a.depth - 1 }, me.scratch );
      const uint64 mine = tree( { a.at * 2, a.depth - 1 }, me );
      return mine + thr::wait( me, other );
    }

    // Halves that split again: a tree that is as deep as `depth`, with results or without.
    inline wide_result halves( const tree_args &a, thr::worker &me ) {
      uint64 *room = me.scratch.push_array<uint64>( 1 );
      *room        = a.at;
      if( a.depth == 0 ) {
        return { turn_over( *room, 3 ), me.index };
      }
      const thr::two<wide_result> r =
        thr::both( me, halves, { a.at * 2, a.depth - 1 }, { a.at * 2 + 1, a.depth - 1 } );
      return { r.a.sum + r.b.sum + ( *room - a.at ), me.index };
    }
    struct chain_args {
      std::atomic<uint32> *n;
      uint32               length; // one half is a chain again, the other a single link
    };
    inline void chain( const chain_args &a, thr::worker &me ) {
      if( a.length <= 1 ) {
        a.n->fetch_add( a.length );
      } else {
        thr::both( me, chain, { a.n, a.length - 1 }, { a.n, 1 } );
      }
    }

    // ---- Checks ----

    // Whether the job gets done without anyone waiting for it.
    template <class J> bool done_in_time( thr::worker &me, const J &j ) {
      timer::Timer clock;
      fp64         waited = 0;
      while( waited < 5 && !thr::is_done( me, j ) ) {
        os::pause();
        waited += clock.tick();
      }
      return waited < 5;
    }

    // Loops, jobs of all kinds, several at once, trees of jobs, threads that sleep, look for work
    // or are kept awake, in pools that end meanwhile. Everything must be done once, with the right
    // result. Returns how much wasn't.
    // All but the one that made the pool sleep or are about to.
    inline bool others_sleep( const thr::pool &p ) {
      return p.dozing.load() == ( ~uint64( 0 ) >> ( 64 - p.threads ) & ~uint64( 1 ) );
    }

    inline uint32 count_faults( uint32 threads, fp64 spin, uint32 rounds, uint64 seed ) {
      mem::growing_arena   memory( 1 << 16, 1 << 16, 1 << 28 );
      mem::arena_ref       arena( memory );
      uint32               faults = 0;
      uint64              *out    = arena.push_array<uint64>( most_items );
      std::atomic<uint32> *seen   = static_cast<std::atomic<uint32> *>(
        arena.push_bytes( most_items * sizeof( std::atomic<uint32> ), 64 )
      );
      for( uint32 i = 0; i < most_items; ++i ) {
        new( seen + i ) std::atomic<uint32>( 0 );
      }
      const usize start = arena.pos();
      for( uint32 round = 0; round < rounds; ) {
        thr::pool_options o;
        o.threads      = threads;
        o.spin         = spin;
        o.scratch_room = 1 << 24;
        thr::pool    p( arena, o );
        thr::worker &me = p.outside;
        faults += p.threads != threads;
        const usize mark = arena.pos();
        for( uint32 k = 0; k < 40 && round < rounds; ++k, ++round ) {
          const uint64 r = styx::helpers::mix( seed + round );
          if( r % 8 == 0 ) {
            thr::keep_awake( p, true );
          }
          // a loop
          const uint32    count = uint32( r >> 3 ) % most_items;
          const item_data d     = { out, seen, uint32( r >> 12 ) % 8 };
          thr::run_pieces( me, do_items, d, count, 1 + uint32( r >> 16 ) % 40 );
          for( uint32 i = 0; i < most_items; ++i ) {
            faults += seen[i].exchange( 0 ) != ( i < count ? 1u : 0u );
            faults += i < count && out[i] != turn_over( i, d.turns );
          }
          if( ( r >> 22 ) % 8 == 0 ) {
            wait_a_while( spin < 1e-4 ? spin * 1.5 + 1e-5 : 1e-5 ); // some fall asleep
          }
          // single jobs, of which some must get done without help
          thr::job<uint64>      a[6];
          thr::job<wide_result> b[6];
          const uint32          single = uint32( r >> 25 ) % 6;
          wide_args             w      = { { r, 1, 2, 3, 4, 5, 6 }, uint32( r >> 29 ) % 16 };
          for( uint32 i = 0; i < single; ++i ) {
            a[i] = thr::start( me, slight, { r + i, w.turns }, arena );
            b[i] = thr::start( me, wide, w, arena );
          }
          thr::job<void> v = thr::start( me, count_up, seen, arena );
          // many at once, with the others under way
          wide_args *many = arena.push_array<wide_args>( count + 1 );
          for( uint32 i = 0; i <= count; ++i ) {
            many[i]      = w;
            many[i].x[6] = i;
          }
          const thr::jobs<wide_result> js = thr::start_all( me, wide, { many, count }, arena );
          if( ( r >> 33 ) % 4 == 0 && threads > 1 ) {
            faults += !done_in_time( me, v );
            faults += !done_in_time( me, js );
            for( uint32 i = 0; i < single; ++i ) {
              faults += !done_in_time( me, a[i] );
            }
          }
          for( uint32 i = 0; i < single; ++i ) {
            faults += thr::wait( me, a[i] ) != turn_over( r + i, w.turns );
          }
          thr::wait_all( me, v, js );
          faults += seen[0].exchange( 0 ) != 1;
          uint64 of_six = 0;
          for( uint32 i = 0; i < 6; ++i ) {
            of_six += turn_over( w.x[i], w.turns );
          }
          for( uint32 i = 0; i < count; ++i ) {
            faults += js.results[i].sum != of_six + turn_over( i, w.turns );
            faults += js.results[i].index >= threads;
          }
          for( uint32 i = 0; i < single; ++i ) {
            faults += thr::wait( me, b[i] ).sum != of_six + turn_over( 6, w.turns );
          }
          // jobs that start jobs
          const tree_args t = { uint32( r >> 36 ) % 1000, uint32( r >> 46 ) % 8 };
          faults += tree( t, me ) != tree_alone( t );
          faults += halves( t, me ).sum != tree_alone( t );
          chain( { seen, count }, me ); // deeper than there is room for, now and then
          faults += seen[0].exchange( 0 ) != count;
          if( r % 8 == 0 ) {
            thr::keep_awake( p, false );
          }
          arena.pop( arena.pos() - mark );
        }
        if( round % 80 == 0 ) { // with nothing to do they all fall asleep
          timer::Timer clock;
          fp64         waited = 0;
          while( waited < 5 && !others_sleep( p ) ) {
            os::pause();
            waited += clock.tick();
          }
          faults += waited >= 5;
        }
        // The pool ends here, and its arena's room is used again.
      }
      arena.pop( arena.pos() - start );
      return faults;
    }

    TEST_CASE( "thr_pool_random_work" ) {
      for( uint32 threads : { 1u, 2u, 5u } ) {
        for( fp64 spin : { 0.0, 2e-5, 1.0 } ) {
          CHECK(
            count_faults( threads, spin < 1 || threads > 1 ? spin : 0, spin < 1 ? 80 : 41, 7 ) == 0
          );
        }
      }
    }

    // A job given to a thread at the moment it falls asleep, which takes some ns to hit: the gaps
    // between the jobs grow and shrink around the time it keeps looking. Returns how many jobs were
    // left lying; stops at the first.
    inline uint32 count_forgotten( uint32 rounds ) {
      mem::growing_arena arena( 1 << 16, 1 << 16, 1 << 28 );
      thr::pool_options  o;
      o.threads = 2;
      o.spin    = 1e-6;
      thr::pool           p( arena, o );
      std::atomic<uint32> n( 0 );
      uint32              forgotten = 0;
      uint64              r         = 1;
      for( uint32 i = 0; i < rounds && forgotten == 0; ++i ) {
        const usize          mark = arena.pos();
        const thr::job<void> j    = thr::start( p.outside, count_up, &n, arena );
        forgotten += !done_in_time( p.outside, j );
        thr::wait( p.outside, j );
        r = styx::helpers::mix( r + i );
        for( uint32 k = uint32( r % 128 ); k > 0; --k ) {
          os::pause();
        }
        arena.pop( arena.pos() - mark );
      }
      return forgotten + ( n.load() != rounds && forgotten == 0 ? 1 : 0 );
    }

    TEST_CASE( "thr_pool_job_to_one_falling_asleep" ) { CHECK( count_forgotten( 2000 ) == 0 ); }

    // ---- Whoever waits does nothing else ----

    // This thread waits for `outer`, which another thread is at and which starts `inner`. This one
    // helps with that. The other then waits for it, and must leave `older` alone, which this thread
    // had started before.
    struct older_state {
      std::atomic<uint32> older_there, inner_begun, inner_done, older_early;
      std::atomic<uint32> outer_at, inner_at; // threads
    };
    inline void older( older_state *const &s, thr::worker & ) {
      s->older_early.store( s->inner_begun.load() != 0 && s->inner_done.load() == 0 );
    }
    inline void inner( older_state *const &s, thr::worker &me ) {
      s->inner_at.store( me.index );
      s->inner_begun.store( 1 );
      wait_a_while( 5e-5 );
      s->inner_done.store( 1 );
    }
    inline void outer( older_state *const &s, thr::worker &me ) {
      s->outer_at.store( me.index );
      timer::Timer clock;
      fp64         waited = 0;
      while( s->older_there.load() == 0 && waited < 1e-3 ) {
        waited += clock.tick();
      }
      const thr::job<void> j = thr::start( me, inner, s, me.scratch );
      while( s->inner_begun.load() == 0 && waited < 2e-3 ) {
        waited += clock.tick();
      }
      thr::wait( me, j );
    }
    TEST_CASE( "thr_pool_waiter_leaves_older_jobs" ) {
      mem::growing_arena arena( 1 << 16, 1 << 16, 1 << 28 );
      thr::pool_options  o;
      o.threads = 2;
      o.spin    = 1e-3;
      thr::pool    p( arena, o );
      thr::worker &me   = p.outside;
      uint32       hits = 0, early = 0;
      for( uint32 i = 0; i < 1000 && hits < 20; ++i ) {
        const usize          mark = arena.pos();
        older_state          s    = {};
        const thr::job<void> a    = thr::start( me, outer, &s, arena );
        const thr::job<void> b    = thr::start( me, older, &s, arena );
        s.older_there.store( 1 );
        thr::wait_all( me, a, b );
        // Only when each was where it should be.
        const bool hit = s.outer_at.load() == 1 && s.inner_at.load() == 0;
        hits += hit;
        early += hit && s.older_early.load() != 0;
        arena.pop( arena.pos() - mark );
      }
      CHECK( hits == 20 );
      CHECK( early == 0 );
    }

    // ---- What a full pool does ----

    struct gate_args {
      std::atomic<uint32> *in, *open;
    };
    inline void stand_at( const gate_args &a, thr::worker & ) {
      a.in->fetch_add( 1 );
      while( a.open->load() == 0 ) {
        os::pause();
      }
    }

    // Jobs started while every thread is busy are kept, also more than the queue holds, and
    // starting them doesn't disturb the ones under way.
    TEST_CASE( "thr_pool_full_queue" ) {
      mem::growing_arena arena( 1 << 16, 1 << 16, 1 << 28 );
      thr::pool_options  o;
      o.threads = 3;
      thr::pool           p( arena, o );
      thr::worker        &me = p.outside;
      std::atomic<uint32> in( 0 ), open( 0 ), n( 0 );
      const gate_args     g = { &in, &open };
      thr::job<void>      busy[2];
      for( thr::job<void> &j : busy ) {
        j = thr::start( me, stand_at, g, arena );
      }
      while( in.load() != 2 ) {
        os::pause();
      }
      thr::job<void> js[70];
      for( thr::job<void> &j : js ) {
        j = thr::start( me, count_up, &n, arena );
      }
      // Those the queue had no room for. The two under way may have a place in it as well.
      const uint32 at_once = n.load();
      CHECK( at_once >= 70 - thr::helpers::queue_room );
      CHECK( at_once <= 72 - thr::helpers::queue_room );
      CHECK( !thr::is_done( me, js[0] ) );
      CHECK( !thr::is_done( me, busy[0] ) );
      thr::wait( me, js[5] ); // taken back
      CHECK( n.load() == at_once + 1 );
      open.store( 1 );
      thr::wait_all( me, busy[0], busy[1] );
      for( thr::job<void> &j : js ) {
        thr::wait( me, j );
        thr::wait( me, j ); // again does nothing
      }
      CHECK( n.load() == 70 );
    }

    inline void fetch_wide( const wide_args &a ) { thr::fetch( &a, sizeof( a ) ); }

    // Threads tied to cores do the same work, also when they are more than the cores, and the one
    // that made the pool can go where it could before once the pool has ended.
    TEST_CASE( "thr_pool_own_cores" ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, usize( 1 ) << 30 );
      const os::cpu_set  first = os::core_cpus( 0 );
      const os::cpu_set  free  = os::stay_on( first );
      os::stay_on( free );
      const uint32 cores = os::core_count();
      for( uint32 threads : { 1u, 2u, cores, cores + 1 } ) {
        uint64              out[most_items]  = {};
        std::atomic<uint32> seen[most_items] = {};
        {
          thr::pool_options o;
          o.threads   = threads;
          o.own_cores = true;
          thr::pool       p( arena, o );
          const item_data d = { out, seen, 200 };
          thr::run_pieces( p.outside, do_items, d, most_items, 4 );
          const os::cpu_set now = os::stay_on( first );
          CHECK( std::memcmp( &now, &first, sizeof( now ) ) == 0 );
        }
        uint32 wrong = 0;
        for( uint32 i = 0; i < most_items; ++i ) {
          wrong += out[i] != turn_over( i, 200 ) || seen[i].load() != 1 ? 1 : 0;
        }
        CHECK( wrong == 0 );
        const os::cpu_set after = os::stay_on( first );
        os::stay_on( after );
        CHECK( std::memcmp( &after, &free, sizeof( after ) ) == 0 );
      }
    }

    // Every argument once, in order, whatever the grain, with memory fetched ahead or not.
    inline void count_piece( void *data, uint32 from, uint32 to, thr::worker & ) {
      std::atomic<uint32> *const sum = *static_cast<std::atomic<uint32> **>( data );
      sum->fetch_add( to - from );
    }

    // A grain of 0 leaves it to the pool, as in run_all.
    TEST_CASE( "thr_run_pieces_grain_0" ) {
      mem::growing_arena arena( 1 << 16, 1 << 16, 1 << 28 );
      thr::pool_options  o;
      o.threads = 4;
      thr::pool p( arena, o );
      for( uint32 count = 0; count < 100; count += 33 ) {
        std::atomic<uint32>  sum( 0 );
        std::atomic<uint32> *to = &sum;
        thr::run_pieces( p.outside, count_piece, to, count, 0 );
        CHECK( sum.load() == count );
      }
    }

    TEST_CASE( "thr_run_all_grains" ) {
      mem::growing_arena arena( 1 << 16, 1 << 16, 1 << 28 );
      thr::pool_options  o;
      o.threads = 4;
      thr::pool p( arena, o );
      wide_args args[33];
      for( uint32 i = 0; i < 33; ++i ) {
        args[i] = { { i, 0, 0, 0, 0, 0, 0 }, 0 };
      }
      for( uint32 count : { 0u, 1u, 2u, 7u, 33u } ) {
        for( uint32 grain : { 0u, 1u, 5u, 100u } ) {
          const col::slice<wide_result> with =
            thr::run_all( p.outside, wide, { args, count }, arena, grain, fetch_wide );
          REQUIRE( with.count == count );
          bool right = true;
          for( uint32 i = 0; i < count; ++i ) {
            right = right && with[i].sum == i;
          }
          CHECK( right );
        }
      }
    }

    // ---- Few pieces for threads that sleep ----

    struct meet_data {
      std::atomic<uint32> *running, *met, *threads_seen;
    };
    // Notes its thread, then waits for another piece to be running at the same time, for at most
    // 50 ms: threads take some 20 us to wake.
    inline void meet_another( void *data, uint32, uint32, thr::worker &me ) {
      const meet_data d = *static_cast<const meet_data *>( data );
      d.threads_seen->fetch_or( 1u << me.index );
      d.running->fetch_add( 1 );
      timer::Timer clock;
      for( fp64 waited = 0; waited < 0.05 && d.met->load() == 0; waited += clock.tick() ) {
        if( d.running->load() >= 2 ) {
          d.met->store( 1 );
        }
        os::pause();
      }
      d.running->fetch_sub( 1 );
    }

    // Fewer pieces than threads, given to a pool whose threads all sleep, by a caller that waits:
    // the threads that are woken find a piece, so two soon run at the same time. The pieces go to
    // threads 0 and up, so those have to be the ones that wake, or the caller does every piece
    // itself, one after the other.
    TEST_CASE( "thr_pool_few_pieces_wake_their_threads" ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 );
      thr::pool_options  o;
      o.threads = 8;
      thr::pool p( arena, o );
      REQUIRE( p.threads >= 3 );
      uint32 alone = 0, awake = 0, rounds = 0;
      for( uint32 pieces : { 2u, 3u, 4u, 2u, 3u, 4u } ) {
        if( pieces < p.threads ) {
          timer::Timer clock;
          fp64         waited = 0;
          while( waited < 5 && !others_sleep( p ) ) {
            os::pause();
            waited += clock.tick();
          }
          awake += waited >= 5 ? 1 : 0;
          std::atomic<uint32> running( 0 ), met( 0 ), threads_seen( 0 );
          const meet_data     d = { &running, &met, &threads_seen };
          thr::run_pieces( p.outside, meet_another, d, pieces, 1 );
          const uint32 seen = threads_seen.load();
          alone += met.load() == 0 || ( seen & ( seen - 1 ) ) == 0 ? 1 : 0;
          ++rounds;
        }
      }
      INFO( "of " << rounds << " rounds" );
      CHECK( awake == 0 ); // every thread slept before each round
      CHECK( alone == 0 ); // rounds in which no two pieces ran at the same time
    }

    // A loop on a few threads leaves the others asleep.
    TEST_CASE( "thr_pool_wakes_only_those_with_a_part" ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 );
      thr::pool_options  o;
      o.threads = 8;
      thr::pool p( arena, o );
      REQUIRE( p.threads == 8 );
      for( uint32 most : { 2u, 3u, 5u, 8u } ) {
        timer::Timer clock;
        fp64         waited = 0;
        while( waited < 5 && !others_sleep( p ) ) {
          os::pause();
          waited += clock.tick();
        }
        REQUIRE( others_sleep( p ) );
        wait_a_while( 1e-3 ); // the last one may still be looking round before it sleeps
        std::atomic<uint32> running( 0 ), met( 0 ), threads_seen( 0 );
        const meet_data     d = { &running, &met, &threads_seen };
        thr::run_pieces( p.outside, meet_another, d, 20 * most, 1, most );
        const uint64 others = 0xff & ~( ( uint64( 1 ) << most ) - 1 );
        CHECK( ( p.dozing.load() & others ) == others );
        CHECK( ( threads_seen.load() & others ) == 0 );
      }
    }

    // A loop with fewer pieces than threads writes nothing to the others, and one that all have a
    // part in right after it still reaches them all. Every piece is done once.
    TEST_CASE( "thr_pool_tells_only_those_with_a_part" ) {
      mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 28 );
      thr::pool_options  o;
      o.threads = 8;
      thr::pool p( arena, o );
      REQUIRE( p.threads == 8 );
      uint64              out[64];
      std::atomic<uint32> seen[64];
      uint32              told = 0, wrong = 0;
      for( uint32 round = 0; round < 300; ++round ) {
        const uint32 pieces = round % 3 == 2 ? 64 : 2 + round % 5;
        uint16       before[8];
        for( uint32 i = 0; i < 8; ++i ) {
          before[i] = p.lines[i].turn.load();
        }
        for( std::atomic<uint32> &s : seen ) {
          s.store( 0 );
        }
        const item_data d = { out, seen, 20 };
        thr::run_pieces( p.outside, do_items, d, pieces, 1 );
        for( uint32 i = 0; i < 8; ++i ) {
          told += ( p.lines[i].turn.load() != before[i] ) != ( i < pieces ) ? 1 : 0;
        }
        for( uint32 i = 0; i < 64; ++i ) {
          wrong += seen[i].load() != ( i < pieces ? 1u : 0u ) ? 1 : 0;
        }
      }
      CHECK( told == 0 ); // threads told without a part, or not told with one
      CHECK( wrong == 0 );
    }
  } // namespace pool_test
} // namespace styx
