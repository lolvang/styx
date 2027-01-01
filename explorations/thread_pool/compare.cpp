// Three ways to hand over work, in the same scenarios: pool.h, mail.h and fork.h. See README.md.
// `check` only runs the checks, for longer; `check <rounds> <threads>` a part of them.
#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "../compiler.h"
#include "fork.h"
#include "lines.h"
#include "mail.h"
#include "pool.h"

namespace {
  using namespace styx;

  inline uint64 turn_over( uint64 x, uint32 turns ) {
    for( uint32 i = 0; i < turns; ++i ) {
      x = styx::helpers::mix( x );
    }
    return x;
  }
  fp64 turn_time; // s for one turn, measured

  constexpr uint32 most_items = 512;

  struct loop_data {
    uint32               turns; // per item
    uint32               heavy; // from this item on, ten times as many
    uint64              *out;
    std::atomic<uint32> *seen; // for the checks, or nullptr
  };
  template <class W> void do_items( void *data, uint32 from, uint32 to, W & ) {
    const loop_data d = *static_cast<const loop_data *>( data );
    for( uint32 i = from; i < to; ++i ) {
      // Not from 0, which stays 0 however often it is mixed, so that the compiler left the work
      // out.
      d.out[i] = turn_over( i + 1, i >= d.heavy ? d.turns * 10 : d.turns );
      if( d.seen != nullptr ) {
        d.seen[i].fetch_add( 1, std::memory_order_relaxed );
      }
    }
  }

  // ---- The pools, all used in the same way ----

  struct tree_args {
    uint64 at;
    uint32 depth, turns;
  };
  inline uint64 leaf( const tree_args &a ) { return turn_over( a.at, a.turns ) & 0xffff; }

  // pool.h
  struct today {
    trial::pool p;
    uint32      pieces; // per thread

    static trial::pool_options with( uint32 threads, fp64 spin, uint32 apart ) {
      trial::pool_options o;
      o.threads = threads;
      o.spin    = spin;
      o.apart   = apart;
      return o;
    }
    today( mem::arena_ref arena, uint32 threads, fp64 spin, uint32 way )
    : p( arena, with( threads, spin, way & 1 ? 2 : 1 ) ), pieces( way & 2 ? 4 : 1 ) {}

    void   awake( bool on ) { trial::keep_awake( p, on ); }
    uint32 sleeping() { return p.sleepers.load(); }
    void   loop( const loop_data &d, uint32 count, uint32 least ) {
      const uint32 grain = std::max( least, count / ( p.threads * pieces ) );
      trial::run_pieces( p.outside, do_items<trial::worker>, d, count, grain );
    }
    // Item 0 as a job, while the caller does item 8.
    void pair( const loop_data &d ) {
      trial::group g = trial::open_group( p.outside, do_items<trial::worker>, d, 1, 1, ~0u, false );
      do_items( const_cast<loop_data *>( &d ), 8, 9, p.outside );
      trial::wait_for( p.outside, g );
    }
    static uint64 grow( const tree_args &a, trial::worker &me ) {
      if( a.depth == 0 ) {
        return leaf( a );
      }
      const usize              mark = me.scratch.pos();
      const trial::job<uint64> other =
        trial::start( me, grow, { a.at * 2 + 1, a.depth - 1, a.turns }, me.scratch );
      const tree_args mine = { a.at * 2, a.depth - 1, a.turns };
      const uint64    sum  = grow( mine, me ) + trial::wait( me, other );
      me.scratch.pop( me.scratch.pos() - mark );
      return sum;
    }
    uint64 tree( const tree_args &a ) { return grow( a, p.outside ); }
  };

  // mail.h
  struct by_mail {
    mail::pool p;
    uint32     pieces;

    static mail::pool_options with( uint32 threads, fp64 spin, uint32 way ) {
      mail::pool_options o;
      o.threads = threads;
      o.spin    = spin;
      o.apart   = way & 1 ? 2 : 1;
      o.chain   = ( way & 4 ) != 0;
      return o;
    }
    by_mail( mem::arena_ref arena, uint32 threads, fp64 spin, uint32 way )
    : p( arena, with( threads, spin, way ) ), pieces( way & 2 ? 4 : 1 ) {}

    void   awake( bool on ) { mail::keep_awake( p, on ); }
    uint32 sleeping() {
      uint32 n = 0;
      for( uint32 some = p.asleep.load(); some != 0; some &= some - 1 ) {
        ++n;
      }
      return n;
    }
    void loop( const loop_data &d, uint32 count, uint32 least ) {
      const uint32 grain = std::max( least, count / ( p.threads * pieces ) );
      mail::run_pieces( p.outside, do_items<mail::worker>, d, count, grain );
    }
    void pair( const loop_data &d ) {
      mail::group g = mail::give( p.outside, do_items<mail::worker>, d, 1, 1, false );
      do_items( const_cast<loop_data *>( &d ), 8, 9, p.outside );
      mail::wait_for( p.outside, g );
    }
    struct tree_job {
      tree_args a;
      uint64   *sum;
    };
    static void grow_piece( void *data, uint32, uint32, mail::worker &me ) {
      const tree_job &j = *static_cast<const tree_job *>( data );
      *j.sum            = grow( j.a, me );
    }
    static uint64 grow( const tree_args &a, mail::worker &me ) {
      if( a.depth == 0 ) {
        return leaf( a );
      }
      alignas( 64 ) uint64 other = 0;
      const tree_job       j     = { { a.at * 2 + 1, a.depth - 1, a.turns }, &other };
      mail::group          g     = mail::give( me, grow_piece, j, 1, 1, false );
      const uint64         sum   = grow( { a.at * 2, a.depth - 1, a.turns }, me );
      mail::wait_for( me, g );
      return sum + other;
    }
    uint64 tree( const tree_args &a ) { return grow( a, p.outside ); }
  };

  // fork.h
  struct by_fork {
    forks::pool p;
    bool        spread;

    static forks::pool_options with( uint32 threads, fp64 spin ) {
      forks::pool_options o;
      o.threads = threads;
      o.spin    = spin;
      return o;
    }
    by_fork( mem::arena_ref arena, uint32 threads, fp64 spin, uint32 way )
    : p( arena, with( threads, spin ) ), spread( ( way & 1 ) != 0 ) {}

    void   awake( bool on ) { forks::keep_awake( p, on ); }
    uint32 sleeping() { return p.sleepers.load(); }
    void   loop( const loop_data &d, uint32 count, uint32 least ) {
      const loop_data *at = &d;
      forks::loop(
        p.outside, 0, count, least,
        [at]( uint32 from, uint32 to, forks::worker &me ) {
          do_items( const_cast<loop_data *>( at ), from, to, me );
        },
        spread
      );
    }
    void pair( const loop_data &d ) {
      const loop_data *at = &d;
      forks::both(
        p.outside,
        [at]( forks::worker &me ) { do_items( const_cast<loop_data *>( at ), 8, 9, me ); },
        [at]( forks::worker &me ) { do_items( const_cast<loop_data *>( at ), 0, 1, me ); }
      );
    }
    static uint64 grow( const tree_args &a, forks::worker &me ) {
      if( a.depth == 0 ) {
        return leaf( a );
      }
      uint64          one = 0, two = 0;
      uint64         *to = &two;
      const tree_args b  = { a.at * 2 + 1, a.depth - 1, a.turns };
      forks::both(
        me, [&]( forks::worker &by ) { one = grow( { a.at * 2, a.depth - 1, a.turns }, by ); },
        [b, to]( forks::worker &by ) { *to = grow( b, by ); }
      );
      return one + two;
    }
    uint64 tree( const tree_args &a ) { return grow( a, p.outside ); }
  };

  // src/threads, by what a program can call
  struct library {
    thr::pool      p;
    uint32         pieces;
    mem::arena_ref room;
    bool           halves; // trees with both()

    static thr::pool_options with( uint32 threads, fp64 spin ) {
      thr::pool_options o;
      o.threads = threads;
      o.spin    = spin;
      return o;
    }
    library( mem::arena_ref arena, uint32 threads, fp64 spin, uint32 way )
    : p( arena, with( threads, spin ) ), pieces( way & 2 ? 4 : 1 ), room( arena ),
      halves( ( way & 4 ) != 0 ) {}

    void awake( bool on ) {
      if( on != ( p.awake.load() != 0 ) ) {
        thr::keep_awake( p, on );
      }
    }
    uint32 sleeping() {
      uint32 n = 0;
      for( uint64 left = p.dozing.load(); left != 0; left &= left - 1 ) {
        ++n;
      }
      return n;
    }
    void loop( const loop_data &d, uint32 count, uint32 least ) {
      const uint32 grain = std::max( least, count / ( p.threads * pieces ) );
      thr::run_pieces( p.outside, do_items<thr::worker>, d, count, grain );
    }
    static void item( const loop_data *const &d, thr::worker &me ) {
      do_items( const_cast<loop_data *>( d ), 0, 1, me );
    }
    void pair( const loop_data &d ) {
      const usize          mark = room.pos();
      const thr::job<void> j    = thr::start( p.outside, item, &d, room );
      do_items( const_cast<loop_data *>( &d ), 8, 9, p.outside );
      thr::wait( p.outside, j );
      room.pop( room.pos() - mark );
    }
    static uint64 grow( const tree_args &a, thr::worker &me ) {
      if( a.depth == 0 ) {
        return leaf( a );
      }
      const usize            mark = me.scratch.pos();
      const thr::job<uint64> other =
        thr::start( me, grow, { a.at * 2 + 1, a.depth - 1, a.turns }, me.scratch );
      const tree_args mine = { a.at * 2, a.depth - 1, a.turns };
      const uint64    sum  = grow( mine, me ) + thr::wait( me, other );
      me.scratch.pop( me.scratch.pos() - mark );
      return sum;
    }
    static uint64 split( const tree_args &a, thr::worker &me ) {
      if( a.depth == 0 ) {
        return leaf( a );
      }
      const thr::two<uint64> s = thr::both(
        me, split, { a.at * 2, a.depth - 1, a.turns }, { a.at * 2 + 1, a.depth - 1, a.turns }
      );
      return s.a + s.b;
    }
    uint64 tree( const tree_args &a ) {
      return halves ? split( a, p.outside ) : grow( a, p.outside );
    }
  };

  uint64 tree_alone( const tree_args &a ) {
    if( a.depth == 0 ) {
      return leaf( a );
    }
    return tree_alone( { a.at * 2, a.depth - 1, a.turns } ) +
           tree_alone( { a.at * 2 + 1, a.depth - 1, a.turns } );
  }

  // ---- Checks ----

  void wait_a_while( fp64 seconds ) {
    timer::Timer clock;
    for( fp64 waited = 0; waited < seconds; waited += clock.tick() ) {
      trial::pause();
    }
  }

  // Random loops, single jobs and trees, with threads that sleep or spin, and are kept awake now
  // and then. Every item must be done once.
  template <class P>
  uint32 count_faults( uint32 threads, uint32 way, uint32 rounds, mem::arena_ref arena ) {
    const usize          mark   = arena.pos();
    uint32               faults = 0;
    uint64              *out    = static_cast<uint64 *>( arena.push_bytes( most_items * 8, 64 ) );
    std::atomic<uint32> *seen   = static_cast<std::atomic<uint32> *>(
      arena.push_bytes( most_items * sizeof( std::atomic<uint32> ), 64 )
    );
    for( uint32 i = 0; i < most_items; ++i ) {
      new( seen + i ) std::atomic<uint32>( 0 );
    }
    for( fp64 spin : { 0.0, 2e-6, 5e-5 } ) {
      const usize before = arena.pos();
      for( uint32 part = 0; part < 10; ++part ) { // a pool each, so that many end
        P p( arena, threads, spin, way );
        for( uint32 round = part * ( rounds / 10 ); round < ( part + 1 ) * ( rounds / 10 );
             ++round ) {
          const uint64    r     = styx::helpers::mix( round + threads * uint64( 1000003 ) );
          const uint32    count = uint32( r % most_items );
          const loop_data d     = { uint32( r >> 12 ) % 4, count - count / 8, out, seen };
          p.loop( d, count, 1 + uint32( r >> 20 ) % 9 );
          for( uint32 i = 0; i < most_items; ++i ) {
            const uint32 turns = i >= d.heavy ? d.turns * 10 : d.turns;
            faults += seen[i].exchange( 0 ) != ( i < count ? 1u : 0u );
            faults += i < count && out[i] != turn_over( i + 1, turns );
          }
          if( ( r >> 28 ) % 16 == 0 ) {
            p.awake( ( r >> 32 ) % 2 == 0 );
          }
          if( ( r >> 36 ) % 16 == 0 ) { // long enough for them to fall asleep
            wait_a_while( 1e-4 );
          }
          p.pair( d );
          faults += seen[0].exchange( 0 ) != 1;
          faults += seen[8].exchange( 0 ) != 1;
          const tree_args t = { r % 1000, uint32( r >> 40 ) % 8, uint32( r >> 44 ) % 8 };
          faults += p.tree( t ) != tree_alone( t );
        }
        // All fall asleep when there is nothing to do.
        p.awake( false );
        fp64 waited = 0;
        for( ; waited < 1 && p.sleeping() != threads - 1; waited += 1e-4 ) {
          wait_a_while( 1e-4 );
        }
        faults += waited >= 1;
      }
      arena.pop( arena.pos() - before );
    }
    arena.pop( arena.pos() - mark );
    return faults;
  }

  uint32 check( uint32 rounds, uint32 only, mem::arena_ref arena ) {
    uint32 faults = 0;
    for( uint32 threads : { 1u, 2u, 3u, 4u, 8u, 16u } ) {
      if( only != 0 && threads != only ) {
        continue;
      }
      const uint32 f[] = {
        count_faults<today>( threads, 3, rounds, arena ),
        count_faults<by_mail>( threads, 0, rounds, arena ),
        count_faults<by_mail>( threads, 7, rounds, arena ),
        count_faults<by_fork>( threads, 0, rounds, arena ),
        count_faults<by_fork>( threads, 1, rounds, arena ),
        count_faults<library>( threads, 0, rounds, arena ),
        count_faults<library>( threads, 4, rounds, arena ),
      };
      for( uint32 i = 0; i < 7; ++i ) {
        if( f[i] != 0 ) {
          std::printf( "%u threads, pool %u: %u faults\n", threads, i, f[i] );
        }
        faults += f[i];
      }
    }
    return faults;
  }

  // ---- Measuring ----

  struct way {
    const char *name;
    uint32      kind; // 0 today, 1 mail, 2 fork, 3 the library
    uint32      flags;
  };

  // Calls f with a new pool of that kind.
  template <class F>
  void with_pool( const way &w, uint32 threads, fp64 spin, mem::arena_ref arena, F f ) {
    const usize mark = arena.pos();
    if( w.kind == 0 ) {
      today p( arena, threads, spin, w.flags );
      f( p );
    } else if( w.kind == 1 ) {
      by_mail p( arena, threads, spin, w.flags );
      f( p );
    } else if( w.kind == 3 ) {
      library p( arena, threads, spin, w.flags );
      f( p );
    } else {
      by_fork p( arena, threads, spin, w.flags );
      f( p );
    }
    arena.pop( arena.pos() - mark );
  }

  // The median of `runs` samples of f, each the mean of `at_once` calls. gap: s of work before
  // each.
  template <class F> fp64 median( uint32 runs, uint32 at_once, fp64 gap, F f ) {
    static fp64  t[2000];
    timer::Timer clock;
    for( uint32 i = 0; i < runs + runs / 10; ++i ) {
      if( gap > 0 ) {
        keep_value( turn_over( i, uint32( gap / turn_time ) ) );
      }
      clock.tick();
      for( uint32 k = 0; k < at_once; ++k ) {
        f();
        MEMORY_BARRIER();
      }
      t[i < runs / 10 ? 0 : i - runs / 10] = clock.tick() / at_once;
    }
    std::sort( t, t + runs );
    return t[runs / 2];
  }

  constexpr way ways[] = {
    { "today", 0, 0 },
    { "today, 128 apart", 0, 1 },
    { "today, 4 pieces", 0, 2 },
    { "mail", 1, 0 },
    { "mail, 128 apart", 1, 1 },
    { "mail, 4 pieces", 1, 2 },
    { "fork, on request", 2, 0 },
    { "fork, spread first", 2, 1 },
    { "library", 3, 0 },
    { "library, 4 pieces", 3, 2 },
  };

  void measure_empty( mem::arena_ref arena, uint64 *out ) {
    std::printf( "\n1. A loop with one empty piece per thread, us (lower is better)\n" );
    std::printf( "%-20s %8s %8s %8s %8s\n", "threads", "2", "4", "8", "16" );
    const loop_data d = { 0, ~0u, out, nullptr };
    for( const way &w : ways ) {
      if( w.kind != 2 && ( w.flags & 2 ) != 0 ) {
        continue;
      }
      std::printf( "%-20s", w.name );
      for( uint32 threads : { 2u, 4u, 8u, 16u } ) {
        with_pool( w, threads, 5e-5, arena, [&]( auto &p ) {
          p.awake( true );
          std::printf( " %8.3f", median( 500, 50, 0, [&] { p.loop( d, threads, 1 ); } ) * 1e6 );
        } );
      }
      std::printf( "\n" );
    }
  }

  void measure_loops( mem::arena_ref arena, uint64 *out, bool uneven, bool awake ) {
    std::printf(
      "\n%s, threads %s: speedup = time without a pool / with it (above 1 = faster)\n",
      uneven ? "3. Uneven loops, the last tenth of the items takes ten times as long" :
               "2. Even loops",
      awake ? "kept awake" : "free to sleep between the measurements"
    );
    const fp64 lengths[] = { 0.5e-6, 1e-6, 2e-6, 5e-6, 20e-6, 100e-6 };
    std::printf( "%-20s %-31s   %s\n%-20s", "", "8 threads", "16 threads", "about, us alone" );
    for( uint32 k = 0; k < 10; ++k ) {
      std::printf( "%s%6g", k == 5 ? "  " : "", lengths[k % 5 + 1] * 1e6 );
    }
    std::printf( "\n" );
    for( const way &w : ways ) {
      std::printf( "%-20s", w.name );
      for( uint32 threads : { 8u, 16u } ) {
        with_pool( w, threads, 5e-5, arena, [&]( auto &p ) {
          p.awake( awake );
          for( uint32 k = 1; k < 6; ++k ) {
            const uint32    heavy = uneven ? most_items - most_items / 10 : ~0u;
            const fp64      items = uneven ? most_items * 1.9 : most_items;
            const loop_data d =
              { uint32( lengths[k] / turn_time / items ) + 1, heavy, out, nullptr };
            trial::worker none    = { nullptr, 0, arena };
            const uint32  at_once = std::max( 1u, uint32( 20e-6 / lengths[k] ) );
            const fp64    alone   = median( 150, at_once, 0, [&] {
              do_items( const_cast<loop_data *>( &d ), 0, most_items, none );
            } );
            const fp64    took    = median( 300, at_once, 0, [&] { p.loop( d, most_items, 8 ); } );
            std::printf( "%s%6.2f", k == 1 && threads == 16 ? "  " : "", alone / took );
          }
        } );
      }
      std::printf( "\n" );
    }
  }

  void measure_pairs( mem::arena_ref arena, uint64 *out ) {
    const fp64 lengths[] = { 0, 50e-9, 100e-9, 200e-9, 500e-9, 1000e-9 };
    std::printf(
      "\n4. One job while the caller does another as long: ns for both (lower is better)\n"
    );
    std::printf( "%-20s %-41s   %s\n%-20s", "", "2 threads", "16 threads", "each alone, about" );
    for( uint32 k = 0; k < 12; ++k ) {
      std::printf( "%s%7.0f", k == 6 ? "  " : "", lengths[k % 6] * 1e9 );
    }
    std::printf( "\n%-20s", "one after the other" );
    const auto data = [&]( uint32 k ) {
      return loop_data{ uint32( lengths[k] / turn_time + 0.5 ), ~0u, out, nullptr };
    };
    for( uint32 k = 0; k < 12; ++k ) {
      loop_data     d    = data( k % 6 );
      trial::worker none = { nullptr, 0, arena };
      std::printf( "%s%7.0f", k == 6 ? "  " : "", 1e9 * median( 300, 50, 0, [&] {
                                                    do_items( &d, 0, 1, none );
                                                    MEMORY_BARRIER();
                                                    do_items( &d, 8, 9, none );
                                                  } ) );
    }
    std::printf( "\n" );
    for( const way &w : ways ) {
      if( ( w.flags & 2 ) != 0 || ( w.kind == 2 && w.flags != 0 ) ) {
        continue;
      }
      std::printf( "%-20s", w.name );
      for( uint32 threads : { 2u, 16u } ) {
        with_pool( w, threads, 5e-5, arena, [&]( auto &p ) {
          p.awake( true );
          for( uint32 k = 0; k < 6; ++k ) {
            const loop_data d = data( k );
            std::printf(
              "%s%7.0f", k == 0 && threads == 16 ? "  " : "",
              1e9 * median( 500, 50, 0, [&] { p.pair( d ); } )
            );
          }
        } );
      }
      std::printf( "\n" );
    }
  }

  void measure_trees( mem::arena_ref arena ) {
    std::printf(
      "\n5. A tree of jobs, 4,096 leaves, each split a job: ns per leaf (lower is better)\n"
    );
    std::printf( "%-20s %-31s   %s\n", "", "empty leaves, on", "leaves of about 100 ns, on" );
    std::printf(
      "%-20s %7s %7s %7s %7s   %7s %7s %7s %7s\n", "threads", "1", "2", "8", "16", "1", "2", "8",
      "16"
    );
    for( uint32 k = 0; k < 12; ++k ) {
      const way none = { "plain recursion", 0, 0 };
      const way w    = k == 0 ? none : k == 11 ? way{ "library, both", 3, 4 } : ways[k - 1];
      if( k != 0 && ( ( w.flags & 2 ) != 0 || ( w.kind == 2 && w.flags != 0 ) ) ) {
        continue;
      }
      std::printf( "%-20s", w.name );
      for( fp64 length : { 0.0, 100e-9 } ) {
        const tree_args a = { 1, 12, uint32( length / turn_time + 0.5 ) };
        for( uint32 threads : { 1u, 2u, 8u, 16u } ) {
          if( k == 0 && threads != 1 ) {
            std::printf( " %7s", "" );
            continue;
          }
          uint64 sum = 0;
          if( k == 0 ) {
            std::printf( " %7.1f", median( 40, 1, 0, [&] { sum += tree_alone( a ); } ) / 4096e-9 );
          } else {
            with_pool( w, threads, 5e-5, arena, [&]( auto &p ) {
              p.awake( true );
              std::printf( " %7.1f", median( 40, 1, 0, [&] { sum += p.tree( a ); } ) / 4096e-9 );
            } );
          }
          keep_value( sum );
        }
        std::printf( "  " );
      }
      std::printf( "\n" );
    }
  }

  void measure_awake( mem::arena_ref arena, uint64 *out ) {
    std::printf(
      "\n6. An empty loop after 200 us without any, us (lower is better): asleep, asleep and kept "
      "awake; and what keep_awake takes when all sleep\n"
    );
    std::printf(
      "%-20s %-26s   %s\n%-20s %8s %8s %8s   %8s %8s %8s\n", "", "8 threads", "16 threads", "",
      "asleep", "awake", "the call", "asleep", "awake", "the call"
    );
    const loop_data d = { 0, ~0u, out, nullptr };
    for( const way &w :
         { ways[0], ways[3], way{ "mail, chain", 1, 4 }, ways[6], ways[7], ways[8] } ) {
      std::printf( "%-20s", w.name );
      for( uint32 threads : { 8u, 16u } ) {
        with_pool( w, threads, 5e-5, arena, [&]( auto &p ) {
          const fp64 asleep = median( 300, 1, 2e-4, [&] { p.loop( d, threads, 1 ); } );
          p.awake( true );
          const fp64 awake = median( 300, 1, 2e-4, [&] { p.loop( d, threads, 1 ); } );
          p.awake( false );
          fp64         calls[51];
          timer::Timer clock;
          for( uint32 i = 0; i < 51; ++i ) {
            keep_value( turn_over( i, uint32( 2e-4 / turn_time ) ) );
            clock.tick();
            p.awake( true );
            calls[i] = clock.tick();
            p.awake( false );
          }
          std::sort( calls, calls + 51 );
          const fp64 call = calls[25];
          std::printf( " %8.1f %8.1f %8.1f  ", asleep * 1e6, awake * 1e6, call * 1e6 );
        } );
      }
      std::printf( "\n" );
    }
  }

  // What the caller's own code pays while the others look for work.
  void measure_neighbours( mem::arena_ref arena ) {
    std::printf(
      "\n7. The caller's own work while the threads are kept awake, us (lower is better)\n"
    );
    std::printf( "%-20s %10s %16s\n", "", "computing", "adding 1 MB" );
    constexpr uint32 numbers = 1 << 17;
    fp64            *v       = arena.push_array<fp64>( numbers );
    for( uint32 i = 0; i < numbers; ++i ) {
      v[i] = i;
    }
    for( const way &w : { ways[0], ways[3], ways[6], ways[8] } ) {
      for( uint32 threads : { 8u, 16u } ) {
        with_pool( w, threads, 5e-5, arena, [&]( auto &p ) {
          for( bool on : { false, true } ) {
            p.awake( on );
            wait_a_while( 1e-3 );
            const fp64 one = median( 300, 1, 0, [&] { keep_value( turn_over( 1, 100000 ) ); } );
            const fp64 two = median( 300, 1, 0, [&] {
              fp64 sum = 0;
              for( uint32 i = 0; i < numbers; ++i ) {
                sum += v[i];
              }
              keep_value( sum );
            } );
            std::printf(
              "%-10s %2u %-6s %10.1f %16.1f\n",
              w.kind == 0 ? "today" :
              w.kind == 1 ? "mail" :
              w.kind == 2 ? "fork" :
                            "library",
              threads, on ? "awake" : "asleep", one * 1e6, two * 1e6
            );
          }
          p.awake( false );
        } );
      }
    }
  }
} // namespace

int main( int argc, char **argv ) {
  mem::growing_arena memory( 1 << 20, 1 << 20, usize( 1 ) << 32 );
  const bool         only_check = argc > 1 && std::strcmp( argv[1], "check" ) == 0;
  const uint32       rounds     = only_check && argc > 2 ? uint32( std::atoi( argv[2] ) ) : 5000;
  const uint32       only       = only_check && argc > 3 ? uint32( std::atoi( argv[3] ) ) : 0;
  const uint32       faults     = check( only_check ? rounds : 200, only, memory );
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
  uint64 *out = static_cast<uint64 *>( memory.push_bytes( most_items * 8, 64 ) );
  lines::measure_per_core( memory );
  measure_empty( memory, out );
  measure_loops( memory, out, false, false );
  measure_loops( memory, out, false, true );
  measure_loops( memory, out, true, true );
  measure_pairs( memory, out );
  measure_trees( memory );
  measure_awake( memory, out );
  measure_neighbours( memory );
  return 0;
}
