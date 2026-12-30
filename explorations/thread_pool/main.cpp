// A thread pool with jobs like promises: how cheap is it to hand out work and wait for it, how
// long must a loop be before threads help, and does real work give the same bits on any number of
// threads? See README.md. `thread-pool check` only runs the checks, for longer;
// `check <rounds> <threads>` a part of them.
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "../compiler.h"
#include "lines.h"
#include "pool.h"

using namespace styx;

namespace {
  constexpr uint32 most_threads = 16;
  constexpr fp64   forever      = 1e9; // s of spinning

  // ---- Checks ----

  struct number_args {
    uint32 value;
  };
  struct sum_args {
    uint32 from, to, depth;
  };

  uint64 mixed( const number_args &a, trial::worker & ) { return styx::helpers::mix( a.value ); }

  // The sum of mixed( from .. to ), split in halves that are jobs of their own.
  uint64 split_sum( const sum_args &a, trial::worker &me ) {
    if( a.depth == 0 || a.to - a.from < 2 ) {
      uint64 all = 0;
      for( uint32 i = a.from; i < a.to; ++i ) {
        all += styx::helpers::mix( i );
      }
      return all;
    }
    const uint32             middle = a.from + ( a.to - a.from ) / 2;
    const trial::job<uint64> left =
      trial::start( me, split_sum, { a.from, middle, a.depth - 1 }, me.scratch );
    const sum_args rest  = { middle, a.to, a.depth - 1 };
    const uint64   right = split_sum( rest, me );
    return right + trial::wait( me, left );
  }

  struct mark_args {
    std::atomic<uint32> *seen;
    std::atomic<uint32> *busy; // per thread: whether it is in a job
  };
  void mark( const mark_args &a, trial::worker &me ) {
    if( a.busy[me.index].exchange( 1 ) != 0 ) { // two at once with one index
      a.seen->fetch_add( 1000 );
    }
    a.seen->fetch_add( 1 );
    a.busy[me.index].store( 0 );
  }

  // Wrong answers in `rounds` rounds of random work.
  uint32 count_faults( uint32 threads, fp64 spin, uint32 rounds, mem::arena_ref arena ) {
    const usize         mark_at = arena.pos();
    uint32              faults  = 0;
    trial::pool_options o;
    o.threads = threads;
    o.spin    = spin;
    {
      trial::pool          p( arena, o );
      trial::worker       &me   = p.outside;
      constexpr uint32     most = 300;
      number_args         *n    = arena.push_array<number_args>( most );
      mark_args           *m    = arena.push_array<mark_args>( most );
      std::atomic<uint32> *seen = static_cast<std::atomic<uint32> *>(
        arena.push_bytes( ( most + most_threads ) * sizeof( std::atomic<uint32> ), 64 )
      );
      for( uint32 i = 0; i < most + most_threads; ++i ) {
        new( seen + i ) std::atomic<uint32>( 0 );
      }
      const usize before = arena.pos();
      for( uint32 round = 0; round < rounds; ++round ) {
        const uint64 r     = styx::helpers::mix( round + threads * uint64( 1000003 ) );
        const uint32 count = uint32( r % most ), grain = uint32( r >> 20 ) % 9;
        for( uint32 i = 0; i < count; ++i ) {
          n[i] = number_args{ round + i };
          seen[i].store( 0 );
          m[i] = mark_args{ seen + i, seen + most };
        }
        const col::slice<const number_args> args{ n, count };
        // several kinds under way at once, waited for in another order
        const trial::jobs<uint64> js   = trial::start_all( me, mixed, args, arena, grain );
        const trial::job<uint64>  tree = trial::start( me, split_sum, { 0, count * 4, 5 }, arena );
        trial::run_all( me, mark, { m, count }, grain );
        const trial::job<uint64> one = trial::start( me, mixed, { round }, arena );
        if( r >> 60 == 0 ) {  // long enough for them to fall asleep
          timer::Timer clock; // asking the system to sleep would take ms
          for( fp64 waited = 0; waited < 1e-4; waited += clock.tick() ) {
            trial::pause();
          }
        }
        trial::wait_all( me, one, tree );
        faults += *one.result != styx::helpers::mix( round );
        uint64 all = 0;
        for( uint32 i = 0; i < count * 4; ++i ) {
          all += styx::helpers::mix( i );
        }
        faults += *tree.result != all;
        const col::slice<uint64> res = trial::wait( me, js );
        faults += !trial::is_done( me, *js.g );
        for( uint32 i = 0; i < count; ++i ) {
          faults += res[i] != styx::helpers::mix( round + i );
          faults += seen[i].load() != 1; // each once
        }
        arena.pop( arena.pos() - before );
      }
    }
    arena.pop( arena.pos() - mark_at );
    return faults;
  }

  // Pools that end while their threads start, look for work, or are about to fall asleep. A thread
  // that misses the end sleeps forever, and so does this.
  void end_pools( uint32 rounds, mem::arena_ref arena ) {
    for( uint32 round = 0; round < rounds; ++round ) {
      const usize mark = arena.pos();
      {
        trial::pool_options o;
        o.threads = 4;
        o.spin    = round % 2 == 0 ? 0 : 2e-6;
        trial::pool  p( arena, o );
        const uint64 r = styx::helpers::mix( round );
        number_args  a = { round };
        if( r % 4 != 0 ) {
          trial::run_all( p.outside, mixed, { &a, 1 }, arena );
        }
        for( uint32 i = 0; i < uint32( r >> 8 ) % 2000; ++i ) {
          trial::pause();
        }
      }
      arena.pop( arena.pos() - mark );
    }
  }

  // `only`: the number of threads to check with, 1 for ending pools; 0: all.
  uint32 check( uint32 rounds, uint32 only, mem::arena_ref arena ) {
    if( only < 2 ) {
      end_pools( rounds, arena );
    }
    uint32 faults = 0;
    for( uint32 threads : { 1u, 2u, 3u, 4u, 8u, 16u } ) {
      if( only != 0 && threads != only ) {
        continue;
      }
      for( fp64 spin : { 0.0, 2e-6, 5e-5 } ) {
        const uint32 f = count_faults( threads, spin, rounds, arena );
        if( f != 0 ) {
          std::printf( "%u threads, spinning %g s: %u faults\n", threads, spin, f );
        }
        faults += f;
      }
    }
    return faults;
  }

  // ---- Work of a known length ----

  // Some computing that no compiler shortens and that needs no memory.
  inline uint64 turn_over( uint64 x, uint32 turns ) {
    for( uint32 i = 0; i < turns; ++i ) {
      x = styx::helpers::mix( x );
    }
    return x;
  }
  fp64 turn_time; // s for one turn, measured

  struct loop_data {
    uint32  turns; // per item
    uint64 *out;
  };
  void do_loop( void *data, uint32 from, uint32 to, trial::worker & ) {
    const loop_data &d = *static_cast<const loop_data *>( data );
    for( uint32 i = from; i < to; ++i ) {
      d.out[i] = turn_over( i, d.turns );
    }
  }

  void spend( fp64 seconds ) { keep_value( turn_over( 1, uint32( seconds / turn_time ) ) ); }

  struct times {
    fp64 mean, middle, late, longest; // s; late: what 1 in 100 exceeds
  };
  times sorted_times( fp64 *t, uint32 n ) {
    fp64 all = 0;
    for( uint32 i = 0; i < n; ++i ) {
      all += t[i];
    }
    std::sort( t, t + n );
    return times{ all / n, t[n / 2], t[n - 1 - n / 100], t[n - 1] };
  }

  constexpr uint32 samples = 2000, most_samples = 60000;

  // Loops of `count` items after one another, with `gap` seconds of work alone in between. Without
  // a gap, each sample is the mean of `at_once` loops, as the clock is too coarse for one.
  times time_loops(
    trial::pool &p, const loop_data &d, uint32 count, uint32 grain, fp64 gap, uint32 runs,
    uint32 most = ~0u, uint32 at_once = 1
  ) {
    static fp64  t[most_samples];
    timer::Timer clock;
    for( uint32 i = 0; i < runs + runs / 10; ++i ) { // the first tenth isn't counted
      if( gap > 0 ) {
        spend( gap );
      }
      clock.tick();
      for( uint32 k = 0; k < at_once; ++k ) {
        trial::run_pieces( p.outside, do_loop, d, count, grain, most );
      }
      t[i < runs / 10 ? 0 : i - runs / 10] = clock.tick() / at_once;
    }
    return sorted_times( t, runs );
  }

  trial::pool_options with( uint32 threads, fp64 spin ) {
    trial::pool_options o;
    o.threads = threads;
    o.spin    = spin;
    return o;
  }

  // ---- 1. An empty loop ----

  void measure_empty( mem::arena_ref arena ) {
    std::printf(
      "\n1. A loop with one empty piece per thread, us (lower is better): median, and after a gap "
      "of 200 us what 1 in 100 exceeds too\n"
    );
    std::printf(
      "%8s %10s %14s %16s %16s\n", "threads", "no gap", "spin forever", "spin 50 us",
      "sleep at once"
    );
    uint64         *out = static_cast<uint64 *>( arena.push_bytes( 512 * 8, 64 ) );
    const loop_data d   = { 0, out };
    for( uint32 threads : { 2u, 4u, 8u, 16u } ) {
      std::printf( "%8u", threads );
      const fp64 spins[] = { 5e-5, forever, 5e-5, 0 };
      for( uint32 k = 0; k < 4; ++k ) {
        const usize mark = arena.pos();
        {
          trial::pool p( arena, with( threads, spins[k] ) );
          const times t = k == 0 ? time_loops( p, d, threads, 1, 0, 1000, ~0u, 50 ) :
                                   time_loops( p, d, threads, 1, 2e-4, 1000 );
          if( k == 0 ) {
            std::printf( " %10.3f", t.middle * 1e6 );
          } else {
            std::printf( "   %5.1f %6.1f", t.middle * 1e6, t.late * 1e6 );
          }
        }
        arena.pop( arena.pos() - mark );
      }
      std::printf( "\n" );
    }
  }

  // What it costs that threads without work look through the others' parts.
  void measure_looking( mem::arena_ref arena ) {
    std::printf(
      "\n1b. The empty loop without a gap, us (lower is better), when all threads look for more "
      "work at the end, and when only the one who waits does\n"
    );
    std::printf( "%8s %8s %8s\n", "threads", "all", "one" );
    uint64         *out = static_cast<uint64 *>( arena.push_bytes( 512 * 8, 64 ) );
    const loop_data d   = { 0, out };
    for( uint32 threads : { 2u, 4u, 8u, 16u } ) {
      std::printf( "%8u", threads );
      for( bool all : { true, false } ) {
        const usize mark = arena.pos();
        {
          trial::pool_options o = with( threads, 5e-5 );
          o.always_look         = all;
          trial::pool p( arena, o );
          std::printf( " %8.3f", time_loops( p, d, threads, 1, 0, 1000, ~0u, 50 ).middle * 1e6 );
        }
        arena.pop( arena.pos() - mark );
      }
      std::printf( "\n" );
    }
  }

  // ---- 2. How long a loop must be ----

  void measure_lengths( mem::arena_ref arena ) {
    std::printf(
      "\n2. Loops after one another: speedup = time without the pool / with it (above 1 = "
      "faster), 4 pieces per thread; last with 1 piece per thread\n"
    );
    std::printf(
      "%12s %9s %9s %9s %9s %12s %9s %9s\n", "alone, us", "2 threads", "4", "8", "16", "4 of 16",
      "8, 1", "16, 1"
    );
    constexpr uint32 items = 512; // 8 are a cache line, and pieces are whole lines
    uint64          *out   = static_cast<uint64 *>( arena.push_bytes( items * 8, 64 ) );
    for( fp64 us : { 0.5, 1.0, 2.0, 5.0, 10.0, 20.0, 50.0, 200.0, 1000.0 } ) {
      const loop_data d    = { uint32( us * 1e-6 / items / turn_time + 0.5 ) + 1, out };
      const uint32    runs = us > 100 ? 200 : 500, at_once = us < 20 ? uint32( 20 / us ) : 1;
      static fp64     t[samples];
      timer::Timer    clock;
      trial::worker   none = { nullptr, 0, arena };
      for( uint32 i = 0; i < runs; ++i ) {
        clock.tick();
        for( uint32 k = 0; k < at_once; ++k ) {
          do_loop( const_cast<loop_data *>( &d ), 0, items, none );
          MEMORY_BARRIER();
        }
        t[i] = clock.tick() / at_once;
      }
      const fp64 alone = sorted_times( t, runs ).middle;
      std::printf( "%12.2f", alone * 1e6 );
      for( uint32 k = 0; k < 7; ++k ) {
        const uint32 threads = k < 4 ? 2u << k : k == 5 ? 8 : 16, most = k == 4 ? 4 : threads;
        const usize  mark = arena.pos();
        {
          trial::pool  p( arena, with( threads, 5e-5 ) );
          const uint32 grain = items / ( most * ( k > 4 ? 1 : 4 ) );
          const times  took  = time_loops( p, d, items, grain, 0, runs, most, at_once );
          std::printf( " %*.2f", k == 4 ? 12 : 9, alone / took.middle );
        }
        arena.pop( arena.pos() - mark );
      }
      std::printf( "\n" );
    }
  }

  // ---- 3. Data the caller has just written ----

  struct alignas( 64 ) state {
    fp64 v[8];
  };
  enum fetching : uint32 {
    fetching_none,
    fetching_all,   // the whole piece at once, when it starts
    fetching_ahead, // always the one 8 places ahead
  };
  struct written_data {
    state        *s;
    const uint32 *order; // or nullptr for the states in a row
    uint32        turns; // of work for each
    fetching      how;
  };
  void read_written( void *data, uint32 from, uint32 to, trial::worker & ) {
    const written_data &d = *static_cast<const written_data *>( data );
    const auto at = [&]( uint32 i ) { return d.s + ( d.order != nullptr ? d.order[i] : i ); };
    if( d.how == fetching_all ) {
      for( uint32 i = from; i < to; ++i ) {
        trial::fetch( at( i ) );
      }
    }
    uint64 all = 0;
    for( uint32 i = from; i < to; ++i ) {
      if( d.how == fetching_ahead && i + 8 < to ) {
        trial::fetch( at( i + 8 ) );
      }
      // each waits for the one before, as in work that a core can't overlap
      const state *s = at( i );
      all            = turn_over( all + uint64( s->v[all & 7] ), d.turns );
    }
    keep_value( all );
  }

  void measure_written( mem::arena_ref arena ) {
    std::printf(
      "\n3. A loop over 64-byte states that the caller has just written, on 8 threads, us (lower "
      "is better)\n"
    );
    std::printf(
      "%8s %-9s %-18s %9s %9s %9s\n", "states", "lie", "work for each", "no fetch", "all first",
      "8 ahead"
    );
    constexpr uint32 most = 16384;
    state  *s     = static_cast<state *>( arena.push_bytes( most * 16 * sizeof( state ), 64 ) );
    uint32 *order = arena.push_array<uint32>( most );
    for( uint32 count : { 64u, 512u, 4096u, most } ) {
      for( bool spread : { false, true } ) {
        for( uint32 turns : { 1u, 40u } ) {
          for( uint32 i = 0; i < count; ++i ) { // one in each 1 KB, in no order
            order[i] =
              uint32( uint64( i ) * 7919 % count ) * 16 + uint32( styx::helpers::mix( i ) % 16 );
          }
          std::printf(
            "%8u %-9s %-18s", count, spread ? "spread" : "in a row", turns == 1 ? "3 ns" : "100 ns"
          );
          for( fetching how : { fetching_none, fetching_all, fetching_ahead } ) {
            const usize mark = arena.pos();
            {
              trial::pool        p( arena, with( 8, 5e-5 ) );
              const written_data d = { s, spread ? order : nullptr, turns, how };
              static fp64        t[samples];
              const uint32       runs = count > 1000 ? 200 : 1000;
              timer::Timer       clock;
              for( uint32 run = 0; run < runs; ++run ) {
                for( uint32 i = 0; i < count; ++i ) {
                  for( fp64 &v : s[spread ? order[i] : i].v ) {
                    v = run + i;
                  }
                }
                clock.tick();
                trial::run_pieces( p.outside, read_written, d, count, std::max( 1u, count / 8 ) );
                t[run] = clock.tick();
              }
              std::printf( " %9.1f", sorted_times( t, runs ).middle * 1e6 );
            }
            arena.pop( arena.pos() - mark );
          }
          std::printf( "\n" );
        }
      }
    }
  }

  // ---- 4. Contacts ----

  struct contact_args {
    const geometric::shape *a, *b;
  };
  geometric::manifold_res find_contact( const contact_args &a, trial::worker &me ) {
    return geometric::convex_manifold( *a.a, *a.b, me.scratch );
  }

  fp64 drawn( uint64 &seed, fp64 from, fp64 to ) {
    seed = styx::helpers::mix( seed + 1 );
    return from + ( to - from ) * fp64( seed >> 11 ) / 9007199254740992.0;
  }

  // To the bit, but for the padding after a point's distance.
  bool same_contact( const geometric::manifold_res &a, const geometric::manifold_res &b ) {
    constexpr usize told = offsetof( geometric::manifold_point, distance ) + sizeof( fp64 );
    bool            same = a.count == b.count && std::memcmp( &a.normal, &b.normal, 24 ) == 0;
    for( uint32 i = 0; i < a.count && same; ++i ) {
      same = std::memcmp( &a.points[i], &b.points[i], told ) == 0;
    }
    return same;
  }

  // Boxes and balls just above boxes.
  void make_pairs( geometric::shape *shapes, contact_args *args, uint32 count ) {
    uint64 seed = count;
    for( uint32 i = 0; i < count; ++i ) {
      const fp64 x = drawn( seed, -0.4, 0.4 ), y = drawn( seed, 0.95, 1.01 );
      const vec3 at( x, y, drawn( seed, -0.4, 0.4 ) ), half( 0.5, 0.5, 0.5 );
      const fp64 a = drawn( seed, -0.05, 0.05 ), b = drawn( seed, -1, 1 );
      const quat turned = norm( quat( a, b, drawn( seed, -0.05, 0.05 ), 1 ) );
      shapes[2 * i]     = geometric::make_box( vec3( 0, 0, 0 ), quat::identity(), half );
      shapes[2 * i + 1] =
        i % 4 == 0 ? geometric::make_sphere( at, 0.5 ) : geometric::make_box( at, turned, half );
      args[i] = contact_args{ shapes + 2 * i, shapes + 2 * i + 1 };
    }
  }

  bool measure_contacts( mem::arena_ref arena ) {
    std::printf(
      "\n4. Contacts of boxes and balls that touch or almost do, ms for all through run_all "
      "(lower is better)\n"
    );
    std::printf( "%9s %9s", "pairs", "loop" );
    for( uint32 threads : { 1u, 2u, 4u, 8u, 16u } ) {
      std::printf( " %8u t", threads );
    }
    std::printf( "   speedup at 8, 16\n" );
    bool right = true;
    for( uint32 count : { 100u, 1000u, 10000u } ) {
      const usize       mark   = arena.pos();
      geometric::shape *shapes = arena.push_array<geometric::shape>( usize( count ) * 2 );
      contact_args     *args   = arena.push_array<contact_args>( count );
      make_pairs( shapes, args, count );
      geometric::manifold_res *expected = arena.push_array<geometric::manifold_res>( count );
      const uint32             tries    = count > 5000 ? 10 : 60;
      timer::Timer             clock;
      mem::growing_arena       scratch( 1 << 16, 1 << 16, 1 << 26 );
      trial::worker            none = { nullptr, 0, mem::arena_ref( scratch ) };
      fp64                     loop = 1e9;
      for( uint32 i = 0; i < tries; ++i ) {
        clock.tick();
        for( uint32 k = 0; k < count; ++k ) {
          expected[k] = find_contact( args[k], none );
        }
        loop = std::min( loop, clock.tick() );
      }
      std::printf( "%9u %9.3f", count, loop * 1e3 );
      fp64 best[5];
      for( uint32 n = 0; n < 5; ++n ) {
        const usize before = arena.pos();
        {
          trial::pool p( arena, with( 1u << n, 5e-5 ) );
          best[n] = 1e9;
          for( uint32 i = 0; i < tries; ++i ) {
            const usize at = arena.pos();
            clock.tick();
            const col::slice<geometric::manifold_res> found =
              trial::run_all( p.outside, find_contact, { args, count }, arena );
            best[n] = std::min( best[n], clock.tick() );
            for( uint32 k = 0; k < count; ++k ) {
              right = right && same_contact( found[k], expected[k] );
            }
            arena.pop( arena.pos() - at );
          }
        }
        arena.pop( arena.pos() - before );
        std::printf( " %10.3f", best[n] * 1e3 );
      }
      std::printf( "   %.1f, %.1f\n", loop / best[3], loop / best[4] );
      arena.pop( arena.pos() - mark );
    }
    return right;
  }

  // ---- 4b. Fetching the next contacts' shapes ----

  void fetch_shapes( const contact_args &a ) {
    trial::fetch( a.a, sizeof( geometric::shape ) );
    trial::fetch( a.b, sizeof( geometric::shape ) );
  }
  // About as little as a pair can need: whether their bounding spheres meet.
  uint32 bounds_meet( const contact_args &a, trial::worker & ) {
    const vec3 d = a.a->position - a.b->position;
    return dot( d, d ) < 1.5 ? 1 : 0;
  }

  template <class R, class F>
  void time_ahead( const char *name, F fn, uint32 count, uint32 tries, mem::arena_ref arena ) {
    for( bool spread : { false, true } ) {
      const usize       mark   = arena.pos();
      geometric::shape *shapes = arena.push_array<geometric::shape>( usize( count ) * 2 );
      contact_args     *args   = arena.push_array<contact_args>( count );
      make_pairs( shapes, args, count );
      if( spread ) { // the pairs in another order than their shapes
        uint64 seed = 1;
        for( uint32 i = count; i > 1; --i ) {
          seed = styx::helpers::mix( seed );
          std::swap( args[i - 1], args[seed % i] );
        }
      }
      std::printf( "%8u %-9s %-9s", count, name, spread ? "spread" : "in a row" );
      for( uint32 threads : { 1u, 8u, 16u } ) {
        fp64 best[2];
        for( uint32 k = 0; k < 2; ++k ) {
          const usize before = arena.pos();
          {
            trial::pool  p( arena, with( threads, 5e-5 ) );
            timer::Timer clock;
            best[k] = 1e9;
            for( uint32 i = 0; i < tries; ++i ) {
              const usize at = arena.pos();
              clock.tick();
              trial::run_all(
                p.outside, fn, { args, count }, arena, 0, k == 0 ? nullptr : fetch_shapes
              );
              best[k] = std::min( best[k], clock.tick() );
              arena.pop( arena.pos() - at );
            }
          }
          arena.pop( arena.pos() - before );
        }
        std::printf( " %10.1f %7.1f", best[0] * 1e9 / count, best[1] * 1e9 / count );
      }
      std::printf( "\n" );
      arena.pop( arena.pos() - mark );
    }
  }

  void measure_ahead( mem::arena_ref arena ) {
    std::printf(
      "\n4b. Jobs on two shapes each, ns per job (lower is better): without fetching, and with "
      "the shapes fetched 4 jobs ahead\n"
    );
    std::printf(
      "%8s %-9s %-9s %18s %18s %18s\n", "pairs", "job", "shapes", "1 thread", "8", "16"
    );
    for( uint32 count : { 1000u, 10000u, 200000u } ) {
      const uint32 tries = count > 100000 ? 3 : count > 5000 ? 15 : 60;
      time_ahead<geometric::manifold_res>( "contact", find_contact, count, tries, arena );
      time_ahead<uint32>( "bounds", bounds_meet, count, tries * 3, arena );
    }
  }

  // ---- 5. A single job ----

  void measure_single( mem::arena_ref arena ) {
    std::printf( "\n5. start() and wait() for one job that does nothing, us (lower is better)\n" );
    std::printf( "%8s %14s %14s\n", "threads", "start", "start + wait" );
    for( uint32 threads : { 1u, 2u, 8u, 16u } ) {
      const usize mark = arena.pos();
      {
        trial::pool  p( arena, with( threads, 5e-5 ) );
        static fp64  first[samples], both[samples];
        timer::Timer clock;
        for( uint32 i = 0; i < samples; ++i ) {
          const usize at = arena.pos();
          clock.tick();
          const trial::job<uint64> j = trial::start( p.outside, mixed, { i }, arena );
          first[i]                   = clock.tick();
          keep_value( trial::wait( p.outside, j ) );
          both[i] = first[i] + clock.tick();
          arena.pop( arena.pos() - at );
        }
        std::printf(
          "%8u %14.2f %14.2f\n", threads, sorted_times( first, samples ).middle * 1e6,
          sorted_times( both, samples ).middle * 1e6
        );
      }
      arena.pop( arena.pos() - mark );
    }
  }

  // ---- 6. Another pool that computes ----

  void measure_background( mem::arena_ref arena ) {
    std::printf(
      "\n6. Loops of 200 us of work on 16 threads, one per CPU, while another pool computes: us "
      "per loop (lower is better)\n"
    );
    std::printf(
      "%-34s %9s %9s %12s %10s\n", "the other pool", "mean", "median", "1 in 100", "longest"
    );
    uint64         *out = arena.push_array<uint64>( 256 );
    const loop_data d   = { uint32( 200e-6 / 256 / turn_time ) + 1, out };
    const char     *names[] =
      { "none", "2 threads, normal priority", "2 threads, low priority",
        "2 threads, normal; the step's high" };
    for( uint32 k = 0; k < 4; ++k ) {
      const usize mark = arena.pos();
      {
        trial::pool_options step = with( most_threads, 5e-5 ), other = with( 3, 5e-5 );
        step.level  = k == 3 ? trial::priority_high : trial::priority_normal;
        other.level = k == 2 ? trial::priority_low : trial::priority_normal;
        trial::pool p( arena, step ), q( arena, other );
        // jobs of about 20 ms, enough to last throughout
        constexpr uint32 slow_jobs = 150;
        uint64          *sink      = arena.push_array<uint64>( slow_jobs );
        loop_data        slow      = { uint32( 20e-3 / turn_time ), sink };
        trial::group     g         = { trial::no_slot, 0, 0 };
        if( k != 0 ) {
          g = trial::open_group( q.outside, do_loop, slow, slow_jobs, 1, 3, false );
        }
        const times t = time_loops( p, d, 256, 4, 0, most_samples / 2 );
        std::printf(
          "%-34s %9.1f %9.1f %12.1f %10.0f\n", names[k], t.mean * 1e6, t.middle * 1e6, t.late * 1e6,
          t.longest * 1e6
        );
        if( k != 0 ) {
          trial::wait_for( q.outside, g );
        }
      }
      arena.pop( arena.pos() - mark );
    }
  }
} // namespace

int main( int argc, char **argv ) {
  mem::growing_arena memory( 1 << 20, 1 << 20, usize( 1 ) << 32 );
  const bool         only_check = argc > 1 && std::strcmp( argv[1], "check" ) == 0;
  const uint32       rounds     = only_check && argc > 2 ? uint32( std::atoi( argv[2] ) ) : 20000;
  const uint32       only       = only_check && argc > 3 ? uint32( std::atoi( argv[3] ) ) : 0;
  const uint32       faults     = check( only_check ? rounds : 1000, only, memory );
  std::printf( "faults: %u\n", faults );
  if( faults != 0 || only_check ) {
    return faults != 0 ? 1 : 0;
  }
  timer::Timer clock;
  turn_time = 1e9;
  for( uint32 i = 0; i < 20; ++i ) {
    clock.tick();
    keep_value( turn_over( i, 1000000 ) );
    turn_time = std::min( turn_time, clock.tick() / 1000000 );
  }
  lines::measure_floor( memory );
  measure_empty( memory );
  measure_looking( memory );
  measure_lengths( memory );
  measure_written( memory );
  const bool right = measure_contacts( memory );
  std::printf( "contacts: %s\n", right ? "the same bits everywhere" : "DIFFERENT" );
  measure_ahead( memory );
  measure_single( memory );
  measure_background( memory );
  return right ? 0 : 1;
}
