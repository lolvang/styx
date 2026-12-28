// A thread pool, in two layers.
//
// Below: groups. A group is `count` things to do, cut into pieces of `grain`; whoever is free takes
// the next piece. One group is one entry in the queue, however many pieces it has.
//
// Above: jobs, with types. A job is a function from an argument struct to a result:
//
//   cell_data load_cell( const load_args &a, thr::worker &me );
//
//   thr::job<cell_data> j = thr::start( me, load_cell, { "a.bin", 7 }, arena ); // doesn't block
//   cell_data          &c = thr::wait( me, j );
//
//   thr::jobs<contact>  js = thr::start_all( me, find_contact, arguments, arena );
//   col::slice<contact> cs = thr::wait( me, js );                       // in the arguments' order
//   col::slice<contact> cs = thr::run_all( me, find_contact, arguments, arena ); // both at once
//
// `me` is the thread that asks: pool.outside for the one that made the pool, and what a job was
// given for a job. Whoever waits takes pieces of what it waits for, and of nothing else, so it
// never ends up in something long. A job may start and wait for others.
//
// Results, and a copy of a single job's argument, lie in the arena given, which must stay as it is
// until the job was waited for. Arguments given as a slice are not copied. Every job started must
// be waited for before the pool ends.
#pragma once
#include <new>
#include <type_traits>

#include "threads.h"

#if defined( _MSC_VER ) && !defined( __clang__ )
#pragma warning( push )
#pragma warning( disable : 4324 ) // padded for its alignment, as it should be
#endif

namespace thr {
  struct pool;

  // A thread, as the jobs it runs see it.
  struct worker {
    pool          *of;
    uint32         index;   // below the pool's threads; no two that run at once share one
    mem::arena_ref scratch; // its own; put back to where it was after every piece
  };

  typedef void ( *piece_fn )( void *data, uint32 from, uint32 to, worker &me );

  constexpr uint32 slot_room = 32; // groups that can be under way at once
  constexpr uint32 no_slot   = ~0u;

  // `count` things to do, cut into pieces of `grain`.
  struct alignas( 64 ) group {
    piece_fn fn;
    void    *data;
    uint32   count, grain;
    uint32   parts; // 0: one counter for all; else each thread below it has a range of its own
    uint32   slot;  // where the pool keeps it, or no_slot
    bool     closes_itself; // nobody waits for it yet, so whoever finds it empty closes it
    alignas( 64 ) std::atomic<uint32> next; // with parts 0
  };

  // A thread's own part of a group. The others take from it when they are out of work.
  struct alignas( 64 ) range {
    std::atomic<uint32> next;
    uint32              end;
  };

  // Written by the thread that starts a group, then only read.
  struct alignas( 64 ) slot {
    group              *g;
    std::atomic<uint32> turn; // changes with each group, so that a thread enters it once
    std::atomic<uint32> most; // only threads with an index below it may help
  };

  // Which slot a thread is at work in, plus 1; 0 for none. Written by that thread, but for
  // someone_waits.
  struct alignas( 64 ) seat {
    std::atomic<uint32> in;
  };
  constexpr uint32 someone_waits = 1u << 31;

  struct pool_options {
    uint32   threads = 0;    // with the one that asks; 0: as many as the machine has
    fp64     spin    = 5e-5; // s that a thread without work keeps looking before it sleeps
    priority level   = priority_normal;
  };

  struct pool {
    worker       outside;
    pool_options options;
    uint32       threads;

    // Below: a bit for each open slot, whose group threads may enter. Above: a number that changes
    // with every group opened. One value, so that opening is one write to a line all others read.
    alignas( 64 ) std::atomic<uint64> open;
    alignas( 64 ) std::atomic<uint32> sleepers;
    std::atomic<bool> ending;
    alignas( 64 ) std::atomic<uint32> taken; // a bit for each slot in use; only starters look

    slot  *slots;  // slot_room
    seat  *seats;  // one per thread
    range *ranges; // one per thread for each slot

    std::thread        *running;
    mem::growing_arena *scratches; // one per thread

    pool( mem::arena_ref arena, const pool_options &o );
    ~pool();
    pool( const pool & )            = delete;
    pool &operator=( const pool & ) = delete;
  };

  constexpr uint64 one_opening = uint64( 1 ) << 32;
  // The upper half of `open`, which threads sleep on (little-endian).
  inline std::atomic<uint32> *opening_of( pool &p ) {
    return reinterpret_cast<std::atomic<uint32> *>( &p.open ) + 1;
  }

  // ---- Groups ----

  inline range &range_of( pool &p, const group &g, uint32 part ) {
    return p.ranges[g.slot * p.threads + part];
  }

  inline void do_piece( const group &g, uint32 from, uint32 end, worker &me ) {
    const usize mark = me.scratch.pos();
    g.fn( g.data, from, end - from < g.grain ? end : from + g.grain, me );
    me.scratch.pop( me.scratch.pos() - mark );
  }

  // Takes pieces until none are left.
  inline void take_from( std::atomic<uint32> &next, uint32 end, const group &g, worker &me ) {
    while( next.load( std::memory_order_relaxed ) < end ) {
      const uint32 from = next.fetch_add( g.grain, std::memory_order_release ); // is_done()
      if( from >= end ) {
        break;
      }
      do_piece( g, from, end, me );
    }
  }
  inline void do_pieces( group &g, worker &me ) {
    if( g.parts == 0 ) {
      take_from( g.next, g.count, g, me );
    }
    for( uint32 k = 0; k < g.parts; ++k ) { // its own, then the others'
      range &r = range_of( *me.of, g, ( me.index + k ) % g.parts );
      take_from( r.next, r.end, g, me );
    }
  }

  inline uint32 pieces_of( uint32 count, uint32 grain ) { return ( count + grain - 1 ) / grain; }

  // Opens a group for the other threads, up to `most_threads` with this one. Without room for it,
  // or others to help, it is left to the one who waits; one that nobody waits for yet is done at
  // once.
  inline void open_group( worker &me, group &g, uint32 most_threads, bool own_ranges ) {
    pool        &p       = *me.of;
    const uint32 pieces  = pieces_of( g.count, g.grain );
    const uint32 threads = most_threads < p.threads ? most_threads : p.threads;
    g.parts              = 0;
    g.slot               = no_slot;
    g.next.store( 0, std::memory_order_relaxed );
    if( threads > 1 && pieces > ( g.closes_itself ? 0u : 1u ) ) {
      uint32 taken = p.taken.load( std::memory_order_relaxed );
      while( taken != ~0u && g.slot == no_slot ) {
        const uint32 s = styx::helpers::lowest_bit( taken ^ ~0u );
        if( p.taken.compare_exchange_weak( taken, taken | 1u << s, std::memory_order_acquire ) ) {
          g.slot = s;
        }
      }
    }
    if( g.slot == no_slot ) {
      if( g.closes_itself ) {
        do_pieces( g, me );
      }
      return;
    }
    if( own_ranges && pieces >= threads ) {
      g.parts = threads;
      for( uint32 i = 0; i < threads; ++i ) {
        const uint64 from = uint64( pieces ) * i / threads * g.grain;
        const uint64 to   = uint64( pieces ) * ( i + 1 ) / threads * g.grain;
        range       &r    = range_of( p, g, i );
        r.next.store( uint32( from ), std::memory_order_relaxed );
        r.end = uint32( to < g.count ? to : g.count );
      }
    }
    slot &s = p.slots[g.slot];
    s.g     = &g;
    s.most.store( threads, std::memory_order_relaxed );
    s.turn.fetch_add( 1, std::memory_order_relaxed );
    p.open.fetch_add( one_opening | uint64( 1 ) << g.slot, std::memory_order_seq_cst );

    const uint32 asleep = p.sleepers.load( std::memory_order_seq_cst );
    // which of them wake can't be chosen, so all do when not all may help
    const uint32 wanted = threads < p.threads ? p.threads : g.closes_itself ? pieces : pieces - 1;
    if( asleep != 0 && wanted >= asleep ) {
      wake_all( opening_of( p ) );
    } else {
      for( uint32 i = 0; i < wanted && i < asleep; ++i ) {
        wake_one( opening_of( p ) );
      }
    }
  }

  // No more threads enter it. Those inside stay.
  inline void close_group( pool &p, const group &g ) {
    p.open.fetch_and( ~( uint64( 1 ) << g.slot ), std::memory_order_seq_cst );
  }

  // Helps until every piece is taken, then waits for the threads still at work on theirs.
  inline void wait_for( worker &me, group &g ) {
    pool &p = *me.of;
    do_pieces( g, me );
    if( g.slot == no_slot ) {
      return;
    }
    close_group( p, g );
    const uint32 here = g.slot + 1;
    for( uint32 i = 1; i < p.threads; ++i ) {
      std::atomic<uint32> &in = p.seats[i].in;
      if( i == me.index ) {
        continue;
      }
      spin_clock c;
      bool       more = true;
      uint32     now  = in.load( std::memory_order_seq_cst );
      while( ( now & ~someone_waits ) == here ) {
        if( more ) {
          more = c.turn( p.options.spin );
        } else if(
          ( now & someone_waits ) != 0 || in.compare_exchange_strong( now, now | someone_waits )
        ) {
          sleep_on( in, here | someone_waits );
        }
        now = in.load( std::memory_order_seq_cst );
      }
    }
    p.taken.fetch_and( ~( 1u << g.slot ), std::memory_order_release );
    g.slot = no_slot;
  }

  // The loop below the jobs: fn over 0 to count, `grain` at a time, on `most_threads` at most.
  // Blocks. Each thread has a range of its own, unless own_ranges is false.
  inline void run_pieces(
    worker &me, piece_fn fn, void *data, uint32 count, uint32 grain, bool own_ranges = true,
    uint32 most_threads = ~0u
  ) {
    group g;
    g.fn            = fn;
    g.data          = data;
    g.count         = count;
    g.grain         = grain;
    g.closes_itself = false;
    open_group( me, g, most_threads, own_ranges );
    wait_for( me, g );
  }

  // ---- The threads ----

  // Enters the open slots it hasn't been in yet, one after another. Returns whether it did any.
  inline bool visit_slots( pool &p, worker &me, uint32 *last_turn ) {
    std::atomic<uint32> &in  = p.seats[me.index].in;
    bool                 did = false;
    for( uint32 left = uint32( p.open.load( std::memory_order_acquire ) ); left != 0;
         left &= left - 1 ) {
      const uint32 k = styx::helpers::lowest_bit( left );
      slot        &s = p.slots[k];
      if(
        me.index >= s.most.load( std::memory_order_relaxed ) ||
        last_turn[k] == s.turn.load( std::memory_order_relaxed )
      ) {
        continue;
      }
      // Says where it is first, and then looks whether the slot is still open. Whoever closes one
      // does so first, and then looks who is there. So one of them always sees the other.
      in.store( k + 1, std::memory_order_seq_cst );
      if( ( p.open.load( std::memory_order_seq_cst ) >> k & 1 ) != 0 ) {
        last_turn[k] = s.turn.load( std::memory_order_relaxed );
        do_pieces( *s.g, me );
        if( s.g->closes_itself && ( p.open.load( std::memory_order_relaxed ) >> k & 1 ) != 0 ) {
          close_group( p, *s.g );
        }
        did = true;
      }
      if( ( in.exchange( 0, std::memory_order_acq_rel ) & someone_waits ) != 0 ) {
        wake_all( &in );
      }
    }
    return did;
  }

  inline void work( pool *p, uint32 index ) {
    set_priority( p->options.level );
    worker me                   = { p, index, mem::arena_ref( p->scratches[index] ) };
    uint32 last_turn[slot_room] = {};
    while( !p->ending.load( std::memory_order_acquire ) ) {
      const uint32 seen = uint32( p->open.load( std::memory_order_seq_cst ) >> 32 );
      if( visit_slots( *p, me, last_turn ) ) {
        continue;
      }
      spin_clock c;
      bool       more = true;
      while( more && uint32( p->open.load( std::memory_order_relaxed ) >> 32 ) == seen ) {
        more = c.turn( p->options.spin );
      }
      if( !more ) {
        p->sleepers.fetch_add( 1, std::memory_order_seq_cst );
        sleep_on( *opening_of( *p ), seen ); // not at all if a group came since
        p->sleepers.fetch_sub( 1, std::memory_order_seq_cst );
      }
    }
  }

  template <class T> T *lines_of( usize count, mem::arena_ref arena ) {
    static_assert( sizeof( T ) == 64, "one line each" );
    return new( arena.push_bytes_zeroed( count * sizeof( T ), 64 ) ) T[count]();
  }

  inline pool::pool( mem::arena_ref arena, const pool_options &o )
  : outside{ this, 0, arena }, options( o ),
    threads( o.threads != 0 ? o.threads : std::thread::hardware_concurrency() ), open( 0 ),
    sleepers( 0 ), ending( false ), taken( 0 ) {
    slots   = lines_of<slot>( slot_room, arena );
    seats   = lines_of<seat>( threads, arena );
    ranges  = lines_of<range>( usize( threads ) * slot_room, arena );
    running = static_cast<std::thread *>(
      arena.push_bytes( threads * sizeof( std::thread ), alignof( std::thread ) )
    );
    scratches = static_cast<mem::growing_arena *>(
      arena.push_bytes( threads * sizeof( mem::growing_arena ), alignof( mem::growing_arena ) )
    );
    for( uint32 i = 0; i < threads; ++i ) {
      new( scratches + i ) mem::growing_arena( 1 << 16, 1 << 16, usize( 1 ) << 30 );
    }
    outside.scratch = mem::arena_ref( scratches[0] );
    for( uint32 i = 1; i < threads; ++i ) {
      new( running + i ) std::thread( work, this, i );
    }
  }

  inline pool::~pool() {
    ending.store( true, std::memory_order_seq_cst );
    open.fetch_add( one_opening, std::memory_order_seq_cst );
    wake_all( opening_of( *this ) );
    for( uint32 i = 1; i < threads; ++i ) {
      running[i].join();
      running[i].~thread();
    }
    for( uint32 i = 0; i < threads; ++i ) {
      scratches[i].~growing_arena();
    }
  }

  // ---- Jobs ----

  template <class R> struct job {
    group *g;
    R     *result;
  };
  template <class R> struct jobs {
    group *g;
    R     *results;
    uint32 count;
  };
  template <> struct job<void> {
    group *g;
  };
  template <> struct jobs<void> {
    group *g;
    uint32 count;
  };

  // T, where a call shouldn't guess it, so that { ... } works as an argument.
  template <class T> struct given {
    typedef T type;
  };

  template <class R, class A> struct call {
    R ( *fn )( const A &, worker & );
    const A *args;
    R       *results; // nullptr for void

    static void piece( void *data, uint32 from, uint32 to, worker &me ) {
      const call &c = *static_cast<const call *>( data );
      for( uint32 i = from; i < to; ++i ) {
        if constexpr( std::is_void<R>::value ) {
          c.fn( c.args[i], me );
        } else {
          new( c.results + i ) R( c.fn( c.args[i], me ) );
        }
      }
    }
  };

  template <class R> R *room_for( uint32 count, mem::arena_ref arena ) {
    if constexpr( std::is_void<R>::value ) {
      return nullptr;
    } else {
      static_assert( std::is_trivially_destructible<R>::value, "arenas run no destructors" );
      return static_cast<R *>( arena.push_bytes( count * sizeof( R ), alignof( R ) ) );
    }
  }

  // Pieces of about an eighth of a thread's share: few enough to be cheap, enough to even out.
  inline uint32 grain_for( uint32 count, uint32 grain, uint32 threads ) {
    const uint32 own = count / ( threads * 8 );
    return grain != 0 ? grain : own != 0 ? own : 1;
  }

  template <class R, class A>
  jobs<R> start_all(
    worker &me, R ( *fn )( const A &, worker & ), typename given<col::slice<const A>>::type args,
    mem::arena_ref arena, uint32 grain = 0
  ) {
    const uint32 count = uint32( args.count );
    group       *g     = new( arena.push_bytes( sizeof( group ), 64 ) ) group;
    call<R, A>  *c     = arena.push_array<call<R, A>>( 1 );
    *c                 = call<R, A>{ fn, args.data, room_for<R>( count, arena ) };
    grain              = grain_for( count, grain, me.of->threads );
    g->fn              = call<R, A>::piece;
    g->data            = c;
    g->count           = count;
    g->grain           = grain;
    g->closes_itself   = true;
    open_group( me, *g, ~0u, true );
    if constexpr( std::is_void<R>::value ) {
      return jobs<R>{ g, count };
    } else {
      return jobs<R>{ g, c->results, count };
    }
  }

  template <class R, class A>
  job<R> start(
    worker &me, R ( *fn )( const A &, worker & ), const typename given<A>::type &args,
    mem::arena_ref arena
  ) {
    static_assert( std::is_trivially_destructible<A>::value, "arenas run no destructors" );
    const A      *copy = new( arena.push_bytes( sizeof( A ), alignof( A ) ) ) A( args );
    const jobs<R> js   = start_all( me, fn, col::slice<const A>{ copy, 1 }, arena, 1 );
    if constexpr( std::is_void<R>::value ) {
      return job<R>{ js.g };
    } else {
      return job<R>{ js.g, js.results };
    }
  }

  // True once waiting for it would return at once.
  inline bool is_done( worker &me, const group &g ) {
    pool &p = *me.of;
    if( g.slot == no_slot ) {
      return g.next.load( std::memory_order_acquire ) >= g.count || g.parts != 0;
    }
    bool taken = g.parts != 0 || g.next.load( std::memory_order_acquire ) >= g.count;
    for( uint32 i = 0; i < g.parts; ++i ) {
      const range &r = range_of( p, g, i );
      taken          = taken && r.next.load( std::memory_order_acquire ) >= r.end;
    }
    for( uint32 i = 1; i < p.threads; ++i ) {
      const uint32 in = p.seats[i].in.load( std::memory_order_acquire );
      taken           = taken && ( in & ~someone_waits ) != g.slot + 1;
    }
    return taken;
  }

  template <class R> R &wait( worker &me, const job<R> &j ) {
    wait_for( me, *j.g );
    return *j.result;
  }
  template <class R> col::slice<R> wait( worker &me, const jobs<R> &js ) {
    wait_for( me, *js.g );
    return col::slice<R>{ js.results, js.count };
  }
  inline void wait( worker &me, const job<void> &j ) { wait_for( me, *j.g ); }
  inline void wait( worker &me, const jobs<void> &js ) { wait_for( me, *js.g ); }
  // For jobs of any kinds; their results are then at job::result and jobs::results.
  template <class... J> void wait_all( worker &me, const J &...js ) {
    ( wait_for( me, *js.g ), ... );
  }

  // Starts and waits. Takes only the results' room from the arena.
  template <class R, class A>
  col::slice<R> run_all(
    worker &me, R ( *fn )( const A &, worker & ), typename given<col::slice<const A>>::type args,
    mem::arena_ref arena, uint32 grain = 0
  ) {
    const uint32 count = uint32( args.count );
    call<R, A>   c     = { fn, args.data, room_for<R>( count, arena ) };
    run_pieces( me, call<R, A>::piece, &c, count, grain_for( count, grain, me.of->threads ) );
    return col::slice<R>{ c.results, count };
  }
  template <class A>
  void run_all(
    worker &me, void ( *fn )( const A &, worker & ), typename given<col::slice<const A>>::type args,
    uint32 grain = 0
  ) {
    const uint32  count = uint32( args.count );
    call<void, A> c     = { fn, args.data, nullptr };
    run_pieces( me, call<void, A>::piece, &c, count, grain_for( count, grain, me.of->threads ) );
  }
} // namespace thr

#if defined( _MSC_VER ) && !defined( __clang__ )
#pragma warning( pop )
#endif
