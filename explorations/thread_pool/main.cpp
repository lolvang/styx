// A thread pool with jobs like promises: how cheap is it to hand out work and wait for it, how
// long must a loop be before threads help, and does real work give the same bits on any number of
// threads? See README.md. `thread-pool check` only runs the checks, for longer.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdio>
#include <cstring>

#include "../compiler.h"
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

  uint64 mixed( const number_args &a, thr::worker & ) { return styx::helpers::mix( a.value ); }

  // The sum of mixed( from .. to ), split in halves that are jobs of their own.
  uint64 split_sum( const sum_args &a, thr::worker &me ) {
    if( a.depth == 0 || a.to - a.from < 2 ) {
      uint64 all = 0;
      for( uint32 i = a.from; i < a.to; ++i ) {
        all += styx::helpers::mix( i );
      }
      return all;
    }
    const uint32           middle = a.from + ( a.to - a.from ) / 2;
    const thr::job<uint64> left =
      thr::start( me, split_sum, { a.from, middle, a.depth - 1 }, me.scratch );
    const sum_args rest  = { middle, a.to, a.depth - 1 };
    const uint64   right = split_sum( rest, me );
    return right + thr::wait( me, left );
  }

  struct mark_args {
    std::atomic<uint32> *seen;
    std::atomic<uint32> *busy; // per thread: whether it is in a job
  };
  void mark( const mark_args &a, thr::worker &me ) {
    if( a.busy[me.index].exchange( 1 ) != 0 ) { // two at once with one index
      a.seen->fetch_add( 1000 );
    }
    a.seen->fetch_add( 1 );
    a.busy[me.index].store( 0 );
  }

  // Wrong answers in `rounds` rounds of random work.
  uint32 count_faults( uint32 threads, fp64 spin, uint32 rounds, mem::arena_ref arena ) {
    const usize       mark_at = arena.pos();
    uint32            faults  = 0;
    thr::pool_options o;
    o.threads = threads;
    o.spin    = spin;
    {
      thr::pool            p( arena, o );
      thr::worker         &me   = p.outside;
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
        const thr::jobs<uint64> js   = thr::start_all( me, mixed, args, arena, grain );
        const thr::job<uint64>  tree = thr::start( me, split_sum, { 0, count * 4, 5 }, arena );
        thr::run_all( me, mark, { m, count }, grain );
        const thr::job<uint64> one = thr::start( me, mixed, { round }, arena );
        if( r >> 60 == 0 ) { // long enough for them to fall asleep
          std::this_thread::sleep_for( std::chrono::microseconds( 100 ) ); // no timing
        }
        thr::wait_all( me, one, tree );
        faults += *one.result != styx::helpers::mix( round );
        uint64 all = 0;
        for( uint32 i = 0; i < count * 4; ++i ) {
          all += styx::helpers::mix( i );
        }
        faults += *tree.result != all;
        const col::slice<uint64> res = thr::wait( me, js );
        faults += !thr::is_done( me, *js.g );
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

  uint32 check( uint32 rounds, mem::arena_ref arena ) {
    uint32 faults = 0;
    for( uint32 threads : { 1u, 2u, 3u, 4u, 8u, 16u } ) {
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
  void do_loop( void *data, uint32 from, uint32 to, thr::worker & ) {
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

  // Loops of `count` items after one another, with `gap` seconds of work alone in between.
  times time_loops(
    thr::pool &p, const loop_data &d, uint32 count, uint32 grain, fp64 gap, bool own, uint32 runs,
    uint32 most = ~0u
  ) {
    static fp64  t[most_samples];
    timer::Timer clock;
    for( uint32 i = 0; i < runs + runs / 10; ++i ) { // the first tenth isn't counted
      if( gap > 0 ) {
        spend( gap );
      }
      clock.tick();
      thr::run_pieces( p.outside, do_loop, const_cast<loop_data *>( &d ), count, grain, own, most );
      t[i < runs / 10 ? 0 : i - runs / 10] = clock.tick();
    }
    return sorted_times( t, runs );
  }

  thr::pool_options with( uint32 threads, fp64 spin ) {
    thr::pool_options o;
    o.threads = threads;
    o.spin    = spin;
    return o;
  }

  // ---- 1. An empty loop ----

  void measure_empty( mem::arena_ref arena ) {
    std::printf(
      "\n1. A loop with one empty piece per thread, us (lower is better): median, and what 1 in "
      "100 exceeds\n"
    );
    std::printf(
      "%8s  %-15s %-15s  %-15s %-15s %-15s\n", "threads", "spin, no gap", "spin 50, no gap",
      "spin, gap 200", "spin 50, 200", "sleep, 200"
    );
    uint64         *out = static_cast<uint64 *>( arena.push_bytes( 512 * 8, 64 ) );
    const loop_data d   = { 0, out };
    for( uint32 threads : { 2u, 4u, 8u, 16u } ) {
      std::printf( "%8u ", threads );
      const fp64 spins[] = { forever, 5e-5, forever, 5e-5, 0 };
      for( uint32 k = 0; k < 5; ++k ) {
        const usize mark = arena.pos();
        {
          thr::pool   p( arena, with( threads, spins[k] ) );
          const times t =
            time_loops( p, d, threads, 1, k < 2 ? 0 : 2e-4, true, k < 2 ? samples : 1000 );
          std::printf( " %6.2f %-8.1f", t.middle * 1e6, t.late * 1e6 );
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
      "faster)\n"
    );
    std::printf(
      "%12s %9s %9s %9s %9s %12s\n", "alone, us", "2 threads", "4", "8", "16", "4 of 16"
    );
    constexpr uint32 items = 512; // 8 are a cache line, and pieces are whole lines
    uint64          *out   = static_cast<uint64 *>( arena.push_bytes( items * 8, 64 ) );
    for( fp64 us : { 1.0, 2.0, 5.0, 10.0, 20.0, 50.0, 200.0, 1000.0 } ) {
      const loop_data d    = { uint32( us * 1e-6 / items / turn_time + 0.5 ) + 1, out };
      const uint32    runs = us > 100 ? 200 : 1000;
      static fp64     t[samples];
      timer::Timer    clock;
      thr::worker     none = { nullptr, 0, arena };
      for( uint32 i = 0; i < runs; ++i ) {
        clock.tick();
        do_loop( const_cast<loop_data *>( &d ), 0, items, none );
        MEMORY_BARRIER();
        t[i] = clock.tick();
      }
      const fp64 alone = sorted_times( t, runs ).middle;
      std::printf( "%12.1f", alone * 1e6 );
      for( uint32 k = 0; k < 5; ++k ) {
        const uint32 threads = k < 4 ? 2u << k : 16, most = k < 4 ? threads : 4;
        const usize  mark = arena.pos();
        {
          thr::pool    p( arena, with( threads, 5e-5 ) );
          const uint32 grain = items / ( most * 4 );
          const times  took  = time_loops( p, d, items, grain, 0, true, runs, most );
          std::printf( " %*.2f", k < 4 ? 9 : 12, alone / took.middle );
        }
        arena.pop( arena.pos() - mark );
      }
      std::printf( "\n" );
    }
  }

  // ---- 3. One counter, or a range for each thread ----

  struct state {
    fp64 v[16];
  };
  struct sweep_data {
    state *s;
    bool   uneven; // the last tenth takes ten times as long
    uint32 count;
  };
  void do_sweep( void *data, uint32 from, uint32 to, thr::worker & ) {
    const sweep_data &d = *static_cast<const sweep_data *>( data );
    for( uint32 i = from; i < to; ++i ) {
      const uint32 times = d.uneven && i >= d.count - d.count / 10 ? 100 : 10;
      for( uint32 n = 0; n < times; ++n ) {
        for( fp64 &v : d.s[i].v ) {
          v = v * 0.999 + 0.001;
        }
      }
    }
  }

  void measure_sharing( mem::arena_ref arena ) {
    std::printf(
      "\n3. 20 passes over the same 128-byte states on 8 threads, ns per state and pass (lower is "
      "better)\n"
    );
    std::printf(
      "%9s %-8s %8s | %9s %9s %9s | %9s %9s %9s\n", "states", "work", "alone", "counter 1", "8",
      "64", "ranges 1", "8", "64"
    );
    for( uint32 count : { 1000u, 20000u, 200000u } ) {
      for( bool uneven : { false, true } ) {
        const usize mark = arena.pos();
        sweep_data  d    = { arena.push_array_zeroed<state>( count ), uneven, count };
        std::printf( "%9u %-8s", count, uneven ? "uneven" : "even" );
        const uint32 passes = 20, tries = count > 100000 ? 3 : 10;
        for( uint32 k = 0; k < 7; ++k ) {
          const usize before = arena.pos();
          {
            thr::pool    p( arena, with( k == 0 ? 1 : 8, 5e-5 ) );
            const uint32 grains[] = { 64, 1, 8, 64, 1, 8, 64 };
            const bool   own      = k >= 4;
            fp64         best     = 1e9;
            timer::Timer clock;
            for( uint32 i = 0; i < tries; ++i ) {
              clock.tick();
              for( uint32 pass = 0; pass < passes; ++pass ) {
                thr::run_pieces( p.outside, do_sweep, &d, count, grains[k], own );
              }
              best = std::min( best, clock.tick() );
            }
            std::printf(
              "%s %*.2f", k == 1 || k == 4 ? " |" : "", k == 0 ? 8 : 9, best * 1e9 / passes / count
            );
          }
          arena.pop( arena.pos() - before );
        }
        std::printf( "\n" );
        arena.pop( arena.pos() - mark );
      }
    }
  }

  // ---- 4. Contacts ----

  struct contact_args {
    const geometric::shape *a, *b;
  };
  geometric::manifold_res find_contact( const contact_args &a, thr::worker &me ) {
    return geometric::manifold( *a.a, *a.b, me.scratch );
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
      uint64            seed   = count;
      for( uint32 i = 0; i < count; ++i ) {
        const vec3 at(
          drawn( seed, -0.4, 0.4 ), drawn( seed, 0.95, 1.01 ), drawn( seed, -0.4, 0.4 )
        );
        const quat turned = norm(
          quat( drawn( seed, -0.05, 0.05 ), drawn( seed, -1, 1 ), drawn( seed, -0.05, 0.05 ), 1 )
        );
        shapes[2 * i] =
          geometric::make_box( vec3( 0, 0, 0 ), quat::identity(), vec3( 0.5, 0.5, 0.5 ) );
        shapes[2 * i + 1] = i % 4 == 0 ? geometric::make_sphere( at, 0.5 ) :
                                         geometric::make_box( at, turned, vec3( 0.5, 0.5, 0.5 ) );
        args[i]           = contact_args{ shapes + 2 * i, shapes + 2 * i + 1 };
      }
      geometric::manifold_res *expected = arena.push_array<geometric::manifold_res>( count );
      const uint32             tries    = count > 5000 ? 10 : 60;
      timer::Timer             clock;
      mem::growing_arena       scratch( 1 << 16, 1 << 16, 1 << 26 );
      thr::worker              none = { nullptr, 0, mem::arena_ref( scratch ) };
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
          thr::pool p( arena, with( 1u << n, 5e-5 ) );
          best[n] = 1e9;
          for( uint32 i = 0; i < tries; ++i ) {
            const usize at = arena.pos();
            clock.tick();
            const col::slice<geometric::manifold_res> found =
              thr::run_all( p.outside, find_contact, { args, count }, arena );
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

  // ---- 5. A single job ----

  void measure_single( mem::arena_ref arena ) {
    std::printf( "\n5. start() and wait() for one job that does nothing, us (lower is better)\n" );
    std::printf( "%8s %14s %14s\n", "threads", "start", "start + wait" );
    for( uint32 threads : { 1u, 2u, 8u, 16u } ) {
      const usize mark = arena.pos();
      {
        thr::pool    p( arena, with( threads, 5e-5 ) );
        static fp64  first[samples], both[samples];
        timer::Timer clock;
        for( uint32 i = 0; i < samples; ++i ) {
          const usize at = arena.pos();
          clock.tick();
          const thr::job<uint64> j = thr::start( p.outside, mixed, { i }, arena );
          first[i]                 = clock.tick();
          keep_value( thr::wait( p.outside, j ) );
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
        thr::pool_options step = with( most_threads, 5e-5 ), other = with( 3, 5e-5 );
        step.level  = k == 3 ? thr::priority_high : thr::priority_normal;
        other.level = k == 2 ? thr::priority_low : thr::priority_normal;
        thr::pool p( arena, step ), q( arena, other );
        // jobs of about 20 ms, enough to last throughout
        constexpr uint32 slow_jobs = 150;
        uint64          *sink      = arena.push_array<uint64>( slow_jobs );
        loop_data        slow      = { uint32( 20e-3 / turn_time ), sink };
        thr::group       g;
        if( k != 0 ) {
          g.fn            = do_loop;
          g.data          = &slow;
          g.count         = slow_jobs;
          g.grain         = 1;
          g.closes_itself = true;
          thr::open_group( q.outside, g, 3, false );
        }
        const times t = time_loops( p, d, 256, 4, 0, true, most_samples / 2 );
        std::printf(
          "%-34s %9.1f %9.1f %12.1f %10.0f\n", names[k], t.mean * 1e6, t.middle * 1e6, t.late * 1e6,
          t.longest * 1e6
        );
        if( k != 0 ) {
          thr::wait_for( q.outside, g );
        }
      }
      arena.pop( arena.pos() - mark );
    }
  }
} // namespace

int main( int argc, char **argv ) {
  mem::growing_arena memory( 1 << 20, 1 << 20, usize( 1 ) << 32 );
  const bool         only_check = argc > 1 && std::strcmp( argv[1], "check" ) == 0;
  const uint32       faults     = check( only_check ? 20000 : 1000, memory );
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
  measure_empty( memory );
  measure_lengths( memory );
  measure_sharing( memory );
  const bool right = measure_contacts( memory );
  std::printf( "contacts: %s\n", right ? "the same bits everywhere" : "DIFFERENT" );
  measure_single( memory );
  measure_background( memory );
  return right ? 0 : 1;
}
