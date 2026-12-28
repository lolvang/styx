// A thread pool, in two layers.
//
// Below: groups. A group is `count` things to do, cut into pieces of `grain`; whoever is free takes
// the next piece. One group is one entry in the queue, however many pieces it has.
//
// Above: jobs, with types. A job is a function from an argument struct to a result:
//
//   cell_data load_cell( const load_args &a, trial::worker &me );
//
//   trial::job<cell_data> j = trial::start( me, load_cell, { "a.bin", 7 }, arena ); // doesn't
//   block cell_data          &c = trial::wait( me, j );
//
//   trial::jobs<contact>  js = trial::start_all( me, find_contact, arguments, arena );
//   col::slice<contact> cs = trial::wait( me, js );                       // in the arguments'
//   order col::slice<contact> cs = trial::run_all( me, find_contact, arguments, arena ); // both at
//   once
//
// `me` is the thread that asks: pool.outside for the one that made the pool, and what a job was
// given for a job. Whoever waits takes pieces of what it waits for, and of nothing else, so it
// never ends up in something long. A job may start and wait for others.
//
// Results, and a copy of a single job's argument, lie in the arena given, which must stay as it is
// until the job was waited for. Arguments given as a slice are not copied. Every job started must
// be waited for before the pool ends.
#pragma once
#include <cstring>
#include <new>
#include <type_traits>

#include "threads.h"

#if defined( _MSC_VER ) && !defined( __clang__ )
#pragma warning( push )
#pragma warning( disable : 4324 ) // padded for its alignment, as it should be
#endif

namespace trial {
  struct pool;

  // A thread, as the jobs it runs see it.
  struct worker {
    pool          *of;
    uint32         index;   // below the pool's threads; no two that run at once share one
    mem::arena_ref scratch; // its own; put back to where it was after every piece
  };

  // `data` is the thread's own copy of what run_pieces was given.
  typedef void ( *piece_fn )( void *data, uint32 from, uint32 to, worker &me );

  constexpr uint32 slot_room    = 32; // groups that can be under way at once
  constexpr uint32 no_slot      = ~0u;
  constexpr usize  message_room = 32; // bytes

  // What one thread is told about a group, and what it tells back: all in one cache line, so that
  // one trip brings it everything. There is one for each thread in each slot.
  struct alignas( 64 ) line {
    // The next piece of this thread's part, and in the upper half the end of the part. Any thread
    // may take pieces from it.
    std::atomic<uint64> pieces;
    // These belong to the group whose pieces are above. Read only by one who has taken a piece and
    // not yet counted it as done: until then the group can't end, and nobody writes them.
    piece_fn fn;
    alignas( 8 ) unsigned char what[message_room];
    uint32 count, grain;
    // For the thread itself:
    std::atomic<uint16> look; // whose parts to look through after its own: all below this index
    std::atomic<uint16> turn; // changes when there is something new
    std::atomic<uint32> done; // pieces this thread has done in the slot, ever
  };
  static_assert( sizeof( line ) == 64, "one trip" );

  // For the one who waits, when it has to sleep.
  struct alignas( 64 ) bed {
    std::atomic<uint32> in_use;
    std::atomic<uint32> calls;
  };

  // Only for the one who has the slot.
  struct alignas( 64 ) slot_past {
    uint32 pieces; // in all its groups, ever
    uint16 turn;
  };

  // A group under way.
  struct group {
    uint32 slot;   // or no_slot when it is over
    uint32 target; // the sum of all threads' `done` when it is over
    uint32 most;   // threads that have a part
  };

  struct pool_options {
    uint32   threads     = 0;    // with the one that asks; 0: as many as the machine has
    fp64     spin        = 5e-5; // s that a thread without work keeps looking before it sleeps
    priority level       = priority_normal;
    bool     always_look = false; // see open_group; for the measurements
    uint32   apart       = 1;     // cache lines from one thread's line to the next one's
    uint32   jobs_ahead  = 4;     // how far ahead to call a job's fetch function
    void ( *at_start )( uint32 index ) = nullptr; // each thread calls it first
  };

  struct pool {
    worker       outside;
    pool_options options;
    uint32       threads;

    alignas( 64 ) std::atomic<uint32> bell; // changes with every group; threads sleep on it
    alignas( 64 ) std::atomic<uint32> sleepers;
    std::atomic<uint32> slots_used; // threads look at the slots below it
    std::atomic<bool>   ending;
    std::atomic<bool>   awake;               // nobody falls asleep; see keep_awake
    alignas( 64 ) std::atomic<uint32> taken; // a bit for each slot in use; only starters look

    line      *lines; // for each slot one per thread
    bed       *beds;  // one per slot, as the next
    slot_past *past;

    std::thread        *running;
    mem::growing_arena *scratches; // one per thread

    pool( mem::arena_ref arena, const pool_options &o );
    ~pool();
    pool( const pool & )            = delete;
    pool &operator=( const pool & ) = delete;
  };

  inline line &line_of( pool &p, uint32 slot, uint32 thread ) {
    return p.lines[( slot * p.threads + thread ) * p.options.apart];
  }

  // ---- Groups ----

  inline uint32 pieces_of( uint32 count, uint32 grain ) { return ( count + grain - 1 ) / grain; }

  // Takes pieces from one thread's part until none are left. Returns how many.
  inline uint32 take_from( line &l, worker &me ) {
    uint32                     n     = 0;
    piece_fn                   fn    = nullptr;
    uint32                     count = 0, grain = 0;
    alignas( 8 ) unsigned char what[message_room];
    for( ;; ) {
      const uint64 before = l.pieces.load( std::memory_order_relaxed );
      if( uint32( before ) >= uint32( before >> 32 ) ) {
        return n;
      }
      const uint64 now   = l.pieces.fetch_add( 1, std::memory_order_acquire );
      const uint32 piece = uint32( now );
      if( piece >= uint32( now >> 32 ) ) {
        return n;
      }
      if( n++ == 0 ) {
        fn    = l.fn;
        count = l.count;
        grain = l.grain;
        std::memcpy( what, l.what, message_room );
      }
      const usize  mark = me.scratch.pos();
      const uint32 from = piece * grain;
      fn( what, from, count - from < grain ? count : from + grain, me );
      me.scratch.pop( me.scratch.pos() - mark );
    }
  }

  // Its own part first, then those of the threads below `look`. Then counts them all as done, after
  // which the group may be over and its slot in use for another.
  inline void do_pieces( uint32 slot, uint32 look, worker &me ) {
    pool  &p = *me.of;
    uint32 n = take_from( line_of( p, slot, me.index ), me );
    for( uint32 k = 1; k <= look; ++k ) {
      n += take_from( line_of( p, slot, ( me.index + k ) % look ), me );
    }
    if( n != 0 ) {
      line_of( p, slot, me.index ).done.fetch_add( n, std::memory_order_seq_cst );
      bed &b = p.beds[slot];
      if( b.in_use.load( std::memory_order_seq_cst ) != 0 ) {
        b.calls.fetch_add( 1, std::memory_order_seq_cst );
        wake_all( &b.calls );
      }
    }
  }

  inline bool is_done( worker &me, const group &g ) {
    if( g.slot == no_slot ) {
      return true;
    }
    uint32 done = 0;
    for( uint32 i = 0; i < me.of->threads; ++i ) {
      done += line_of( *me.of, g.slot, i ).done.load( std::memory_order_seq_cst );
    }
    return done == g.target;
  }

  // Tells the other threads about fn over 0 to count, `grain` at a time, on `most_threads` at most.
  // Without others to help, or a slot, it does everything at once. `data` is copied. `waits`: the
  // caller goes on to wait for it, so it gets a part too even when there are few pieces.
  template <class D>
  inline group open_group(
    worker &me, piece_fn fn, const D &data, uint32 count, uint32 grain, uint32 most_threads,
    bool waits
  ) {
    static_assert(
      sizeof( D ) <= message_room && std::is_trivially_copyable<D>::value,
      "data is copied into each thread's line: give a pointer to something larger"
    );
    pool        &p      = *me.of;
    const uint32 pieces = pieces_of( count, grain );
    const uint32 most   = most_threads < p.threads ? most_threads : p.threads;
    group        g      = { no_slot, 0, most };
    if( most > 1 && pieces > ( waits ? 1u : 0u ) ) {
      uint32 taken = p.taken.load( std::memory_order_relaxed );
      while( taken != ~0u && g.slot == no_slot ) {
        const uint32 s = styx::helpers::lowest_bit( taken ^ ~0u );
        if( p.taken.compare_exchange_weak( taken, taken | 1u << s, std::memory_order_acquire ) ) {
          g.slot = s;
        }
      }
    }
    if( g.slot == no_slot ) {
      D copy = data;
      for( uint32 from = 0; from < count; from += grain ) {
        const usize mark = me.scratch.pos();
        fn( &copy, from, count - from < grain ? count : from + grain, me );
        me.scratch.pop( me.scratch.pos() - mark );
      }
      return g;
    }
    slot_past &past = p.past[g.slot];
    past.pieces += pieces;
    ++past.turn;
    g.target = past.pieces;
    // To look through the others' lines costs as much as all the rest. When none has more than one
    // piece, only the one who waits does it, for threads that sleep or are late.
    const uint32 look = waits && pieces <= most && !p.options.always_look ? 0 : most;
    // with fewer pieces than threads, the others get them before the one who asks
    const uint32 shift = !waits && pieces < most ? me.index + 1 : 0;
    for( uint32 k = most; k-- > 0; ) {
      const uint32 to_thread = ( k + shift ) % most;
      const uint32 parts     = pieces < most ? pieces : most;
      const uint64 from      = k < parts ? uint64( pieces ) * k / parts : 0;
      const uint64 to        = k < parts ? uint64( pieces ) * ( k + 1 ) / parts : 0;
      line        &l         = line_of( p, g.slot, to_thread );
      l.fn                   = fn;
      l.count                = count;
      l.grain                = grain;
      std::memcpy( l.what, &data, sizeof( D ) );
      l.look.store( uint16( look ), std::memory_order_relaxed );
      l.pieces.store( to << 32 | from, std::memory_order_release );
      l.turn.store( past.turn, std::memory_order_release );
    }
    uint32 used = p.slots_used.load( std::memory_order_relaxed );
    while( used <= g.slot && !p.slots_used.compare_exchange_weak( used, g.slot + 1 ) ) {
    }
    p.bell.fetch_add( 1, std::memory_order_seq_cst );

    const uint32 asleep = p.sleepers.load( std::memory_order_seq_cst );
    // which of them wake can't be chosen, so all do when not all may help
    const uint32 wanted = most < p.threads ? p.threads : waits ? pieces - 1 : pieces;
    if( asleep != 0 && wanted >= asleep ) {
      wake_all( &p.bell );
    } else {
      for( uint32 i = 0; i < wanted && i < asleep; ++i ) {
        wake_one( &p.bell );
      }
    }
    return g;
  }

  // Helps until every piece is taken, then waits for the threads still at work on theirs.
  inline void wait_for( worker &me, group &g ) {
    if( g.slot == no_slot ) {
      return;
    }
    pool &p = *me.of;
    do_pieces( g.slot, g.most, me );
    spin_clock c;
    bool       more = true;
    while( more && !is_done( me, g ) ) {
      more = c.turn( p.options.spin );
    }
    if( !more ) {
      bed &b = p.beds[g.slot];
      b.in_use.store( 1, std::memory_order_seq_cst );
      uint32 calls = b.calls.load( std::memory_order_seq_cst );
      while( !is_done( me, g ) ) {
        sleep_on( b.calls, calls ); // not at all if one was done since
        calls = b.calls.load( std::memory_order_seq_cst );
      }
      b.in_use.store( 0, std::memory_order_seq_cst );
    }
    p.taken.fetch_and( ~( 1u << g.slot ), std::memory_order_release );
    g.slot = no_slot;
  }

  // The loop below the jobs. Blocks.
  template <class D>
  inline void run_pieces(
    worker &me, piece_fn fn, const D &data, uint32 count, uint32 grain, uint32 most_threads = ~0u
  ) {
    group g = open_group( me, fn, data, count, grain, most_threads, true );
    wait_for( me, g );
  }

  // ---- The threads ----

  inline void work( pool *p, uint32 index ) {
    set_priority( p->options.level );
    if( p->options.at_start != nullptr ) {
      p->options.at_start( index );
    }
    worker me                   = { p, index, mem::arena_ref( p->scratches[index] ) };
    uint16 last_turn[slot_room] = {};
    for( ;; ) {
      // The bell first: it rings after `ending` is set, so one who sees no end sees it ring later.
      const uint32 seen = p->bell.load( std::memory_order_seq_cst );
      if( p->ending.load( std::memory_order_seq_cst ) ) {
        return;
      }
      const uint32 used = p->slots_used.load( std::memory_order_relaxed );
      bool         did  = false;
      for( uint32 s = 0; s < used; ++s ) {
        line        &l    = line_of( *p, s, index );
        const uint16 turn = l.turn.load( std::memory_order_acquire );
        if( turn != last_turn[s] ) {
          last_turn[s] = turn;
          do_pieces( s, l.look.load( std::memory_order_relaxed ), me );
          did = true;
        }
      }
      if( did ) {
        continue;
      }
      spin_clock c;
      bool       more = true;
      while( more && p->bell.load( std::memory_order_relaxed ) == seen ) {
        more = c.turn( p->options.spin ) || p->awake.load( std::memory_order_relaxed );
      }
      if( !more ) {
        p->sleepers.fetch_add( 1, std::memory_order_seq_cst );
        sleep_on( p->bell, seen ); // not at all if a group came since
        p->sleepers.fetch_sub( 1, std::memory_order_seq_cst );
      }
    }
  }

  // Wakes all threads and keeps them looking for work, for a part of the program with many small
  // jobs, until it is called with false. Costs the caller the waking, and the processor all the
  // pool's threads meanwhile.
  inline void keep_awake( pool &p, bool on ) {
    p.awake.store( on, std::memory_order_seq_cst );
    if( on ) {
      p.bell.fetch_add( 1, std::memory_order_seq_cst );
      wake_all( &p.bell );
    }
  }

  template <class T> T *lines_for( usize count, mem::arena_ref arena ) {
    static_assert( sizeof( T ) == 64, "one line each" );
    T *all = static_cast<T *>( arena.push_bytes_zeroed( count * sizeof( T ), 64 ) );
    for( usize i = 0; i < count; ++i ) {
      new( all + i ) T();
    }
    return all;
  }

  inline pool::pool( mem::arena_ref arena, const pool_options &o )
  : outside{ this, 0, arena }, options( o ),
    threads( o.threads != 0 ? o.threads : std::thread::hardware_concurrency() ), bell( 0 ),
    sleepers( 0 ), slots_used( 0 ), ending( false ), awake( false ), taken( 0 ) {
    lines   = lines_for<line>( usize( threads ) * slot_room * o.apart, arena );
    beds    = lines_for<bed>( slot_room, arena );
    past    = lines_for<slot_past>( slot_room, arena );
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
    bell.fetch_add( 1, std::memory_order_seq_cst );
    wake_all( &bell );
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

  // Asks for the memory that a job with these arguments will read, with fetch(). The pool calls it
  // for the jobs a few places ahead of the one a thread is at. For arguments that point to memory
  // spread out; the arguments themselves, and arrays in order, the processor fetches ahead by
  // itself.
  template <class A> using fetch_fn = void ( * )( const A & );

  // Goes along in each thread's line, whole.
  template <class R, class A> struct call {
    R ( *fn )( const A &, worker & );
    fetch_fn<A> ahead; // or nullptr
    const A    *args;
    R          *results; // nullptr for void

    static void piece( void *data, uint32 from, uint32 to, worker &me ) {
      const call   c  = *static_cast<const call *>( data );
      const uint32 by = c.ahead != nullptr ? me.of->options.jobs_ahead : 0;
      for( uint32 i = from; i < to && i < from + by; ++i ) {
        c.ahead( c.args[i] );
      }
      for( uint32 i = from; i < to; ++i ) {
        if( by != 0 && to - i > by ) {
          c.ahead( c.args[i + by] );
        }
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
    mem::arena_ref arena, uint32 grain = 0, typename given<fetch_fn<A>>::type ahead = nullptr
  ) {
    const uint32     count = uint32( args.count );
    group           *g     = arena.push_array<group>( 1 );
    const call<R, A> c     = { fn, ahead, args.data, room_for<R>( count, arena ) };
    grain                  = grain_for( count, grain, me.of->threads );
    *g                     = open_group( me, call<R, A>::piece, c, count, grain, ~0u, false );
    if constexpr( std::is_void<R>::value ) {
      return jobs<R>{ g, count };
    } else {
      return jobs<R>{ g, c.results, count };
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
    mem::arena_ref arena, uint32 grain = 0, typename given<fetch_fn<A>>::type ahead = nullptr
  ) {
    const uint32     count = uint32( args.count );
    const call<R, A> c     = { fn, ahead, args.data, room_for<R>( count, arena ) };
    run_pieces( me, call<R, A>::piece, c, count, grain_for( count, grain, me.of->threads ) );
    return col::slice<R>{ c.results, count };
  }
  template <class A>
  void run_all(
    worker &me, void ( *fn )( const A &, worker & ), typename given<col::slice<const A>>::type args,
    uint32 grain = 0, typename given<fetch_fn<A>>::type ahead = nullptr
  ) {
    const uint32        count = uint32( args.count );
    const call<void, A> c     = { fn, ahead, args.data, nullptr };
    run_pieces( me, call<void, A>::piece, c, count, grain_for( count, grain, me.of->threads ) );
  }
} // namespace trial

#if defined( _MSC_VER ) && !defined( __clang__ )
#pragma warning( pop )
#endif
