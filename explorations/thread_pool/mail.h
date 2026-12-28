// A pool where each thread has one mailbox, a cache line of its own, for all it is told. See
// README.md.
//
// Only a thread that is free gets a message. The one who gives work holds the threads it uses, and
// writes to those with plain stores, as nobody else may. A message can be taken back until the
// thread has begun with it. So there is no bell, no list of groups, and no limit to their number.
#pragma once
#include <cstring>
#include <new>
#include <type_traits>

#include "threads.h"

#if defined( _MSC_VER ) && !defined( __clang__ )
#pragma warning( push )
#pragma warning( disable : 4324 ) // padded for its alignment, as it should be
#endif

namespace mail {
  using namespace styx;

  struct pool;

  // A thread, as the jobs it runs see it.
  struct worker {
    pool  *of;
    uint32 index;
    uint32 held;  // threads that only this one may write to and that have nothing to do, a bit each
    bool   shows; // its own part of a group lies where others can take from it
    uint32 last;  // whom it gave a single job last
  };

  typedef void ( *piece_fn )( void *data, uint32 from, uint32 to, worker &me );

  constexpr uint32 most_threads = 32;
  constexpr usize  message_room = 32; // bytes

  // What a mailbox's word says, in its lowest bits.
  enum word : uint32 {
    word_free,  // anyone may hold the thread
    word_held,  // by one who gives work
    word_full,  // there is a message
    word_taken, // the thread is at it
    word_done,  // and held again by the one who gave it
    word_quit,
    word_bits = 7,
    word_look = 8, // when out of pieces, take from the others in the group
    // above bit 8: the index of the one who gave it
  };

  struct alignas( 64 ) box {
    // The next piece, and in the upper half the end of the pieces. Anyone in the group may take.
    std::atomic<uint64> pieces;
    piece_fn            fn;
    alignas( 8 ) unsigned char what[message_room];
    uint32              count, grain;
    uint32              group; // the threads in it, a bit each
    std::atomic<uint32> word;
  };
  static_assert( sizeof( box ) == 64, "one trip" );

  struct pool_options {
    uint32          threads = 0; // with the one that asks; 0: as many as the machine has
    fp64            spin    = 5e-5;
    trial::priority level   = trial::priority_normal;
    uint32          apart   = 1;     // cache lines from one mailbox to the next
    bool            chain   = false; // who is woken wakes two more, instead of the giver all
  };

  struct pool {
    worker       outside;
    pool_options options;
    uint32       threads;

    alignas( 64 ) std::atomic<uint32> asleep; // a bit each
    alignas( 64 ) std::atomic<bool> awake;    // nobody falls asleep

    box         *boxes; // one for each thread
    box         *parts; // and one for its own part of what it gives; only `pieces` is used
    std::thread *running;

    pool( mem::arena_ref arena, const pool_options &o );
    ~pool();
    pool( const pool & )            = delete;
    pool &operator=( const pool & ) = delete;
  };

  inline box &box_of( pool &p, uint32 thread ) { return p.boxes[thread * p.options.apart]; }
  inline box &part_of( pool &p, uint32 thread ) { return p.parts[thread * p.options.apart]; }

  // Work given to other threads. Must be waited for by the one who gave it.
  struct group {
    piece_fn fn;
    alignas( 8 ) unsigned char what[message_room];
    uint32 count, grain;
    uint32 threads; // those who got a message
    uint32 rest;    // pieces from here on were given to nobody
    bool   shares;  // its own part lies where others can take from it
  };

  // ---- Waking ----

  // Wakes those of `who` that sleep. They clear their bits themselves: one that is cleared for a
  // thread just before it falls asleep would leave it asleep for good.
  inline void wake( pool &p, uint32 who ) {
    for( uint32 some = p.asleep.load( std::memory_order_seq_cst ) & who; some != 0;
         some &= some - 1 ) {
      trial::wake_one( &box_of( p, styx::helpers::lowest_bit( some ) ).word );
    }
  }

  // With `chain`, the threads of a group wake each other: the giver the first two, and the kth of
  // them those at 2k + 2 and 2k + 3. `from`: the first place to wake.
  inline void wake_two( pool &p, uint32 group, uint32 from ) {
    uint32 place = 0;
    for( uint32 some = group; some != 0; some &= some - 1, ++place ) {
      if( place == from || place == from + 1 ) {
        wake( p, some & ( ~some + 1 ) );
      }
    }
  }

  // Wakes all threads and keeps them looking for work until it is called with false.
  inline void keep_awake( pool &p, bool on ) {
    p.awake.store( on, std::memory_order_seq_cst );
    if( on ) {
      wake( p, ~0u );
    }
  }

  // ---- Pieces ----

  // Runs pieces of the box until none are left.
  inline void take_from( box &b, piece_fn fn, void *what, uint32 count, uint32 grain, worker &me ) {
    for( ;; ) {
      const uint64 before = b.pieces.load( std::memory_order_acquire );
      if( uint32( before ) >= uint32( before >> 32 ) ) {
        return;
      }
      const uint64 now   = b.pieces.fetch_add( 1, std::memory_order_acq_rel );
      const uint32 piece = uint32( now );
      if( piece >= uint32( now >> 32 ) ) {
        return;
      }
      const uint32 from = piece * grain;
      fn( what, from, count - from < grain ? count : from + grain, me );
    }
  }

  // Lets go of the threads it holds, so that others may use them.
  inline void let_go( worker &me ) {
    for( uint32 some = me.held; some != 0; some &= some - 1 ) {
      box_of( *me.of, styx::helpers::lowest_bit( some ) )
        .word.store( word_free, std::memory_order_release );
    }
    me.held = 0;
  }

  // ---- Giving work ----

  // Holds up to `wanted` threads, those it has already first.
  inline uint32 hold( worker &me, uint32 wanted ) {
    pool  &p    = *me.of;
    uint32 mine = 0, n = 0;
    for( uint32 some = me.held; some != 0 && n < wanted; some &= some - 1, ++n ) {
      mine |= some & ( ~some + 1 );
    }
    for( uint32 k = 0; k + 1 < p.threads && n < wanted; ++k ) {
      const uint32 i = 1 + ( me.last + k ) % ( p.threads - 1 );
      if( i == me.index || ( mine >> i & 1 ) != 0 ) {
        continue;
      }
      std::atomic<uint32> &w    = box_of( p, i ).word;
      uint32               seen = w.load( std::memory_order_relaxed );
      if(
        seen == word_free && w.compare_exchange_strong( seen, word_held, std::memory_order_acquire )
      ) {
        mine |= 1u << i;
        me.last = i - 1;
        ++n;
      }
    }
    me.held &= ~mine;
    return mine;
  }

  // Gives fn over 0 to count, `grain` at a time, to threads that are free. `waits`: the caller goes
  // on to wait for it, and keeps a part.
  template <class D>
  inline group give(
    worker &me, piece_fn fn, const D &data, uint32 count, uint32 grain, bool waits
  ) {
    static_assert( sizeof( D ) <= message_room && std::is_trivially_copyable<D>::value, "copied" );
    pool        &p      = *me.of;
    const uint32 pieces = ( count + grain - 1 ) / grain;
    group        g;
    g.fn = fn;
    std::memcpy( g.what, &data, sizeof( D ) );
    g.count             = count;
    g.grain             = grain;
    const uint32 others = pieces - ( waits && pieces != 0 ? 1 : 0 );
    g.threads           = hold( me, others );
    if( !waits ) { // may take long to be waited for
      let_go( me );
    }
    uint32 n = 0;
    for( uint32 some = g.threads; some != 0; some &= some - 1 ) {
      ++n;
    }
    // With a part in each: k of the threads get pieces from k * each on, and one more for the
    // first.
    const uint32 parts = n + ( waits ? 1 : 0 );
    const uint32 each  = parts != 0 ? pieces / parts : 0;
    uint32       more  = parts != 0 ? pieces % parts : 0;
    // Nobody but the one who waits looks for more when none has more than one piece. A loop within
    // a loop doesn't show its own part, as the outer one is using the place for that.
    g.shares          = each > 1 && waits && n != 0 && !me.shows;
    me.shows          = me.shows || g.shares;
    const uint32 look = each > 1 ? uint32( word_look ) : 0;
    const uint32 say  = word_full | look | me.index << 8;
    const uint32 all  = g.threads | ( g.shares ? 1u << me.index : 0 );
    uint32       at   = 0;
    for( uint32 some = g.threads; some != 0; some &= some - 1 ) {
      box         &b  = box_of( p, styx::helpers::lowest_bit( some ) );
      const uint32 to = at + each + ( more != 0 ? 1 : 0 );
      more -= more != 0 ? 1 : 0;
      b.fn = fn;
      std::memcpy( b.what, &data, sizeof( D ) );
      b.count = count;
      b.grain = grain;
      b.group = all;
      b.pieces.store( uint64( to ) << 32 | at, std::memory_order_release );
      b.word.store( say, std::memory_order_release );
      at = to;
    }
    g.rest = at;
    if( g.shares ) {
      part_of( p, me.index ).pieces.store( uint64( pieces ) << 32 | at, std::memory_order_release );
    }
    if( g.threads != 0 ) {
      // The words before who sleeps; a thread that falls asleep does the opposite.
      std::atomic_thread_fence( std::memory_order_seq_cst );
      if( p.options.chain ) {
        wake_two( p, g.threads, 0 );
      } else {
        wake( p, g.threads );
      }
    }
    return g;
  }

  // Does what is left, takes back what nobody has begun with, and waits for the rest.
  inline void wait_for( worker &me, group &g ) {
    pool        &p      = *me.of;
    const uint32 pieces = ( g.count + g.grain - 1 ) / g.grain;
    if( g.shares ) {
      take_from( part_of( p, me.index ), g.fn, g.what, g.count, g.grain, me );
      me.shows = false;
    } else {
      for( uint32 i = g.rest; i < pieces; ++i ) {
        const uint32 from = i * g.grain;
        g.fn( g.what, from, g.count - from < g.grain ? g.count : from + g.grain, me );
      }
    }
    for( uint32 some = g.threads; some != 0; some &= some - 1 ) {
      box &b = box_of( p, styx::helpers::lowest_bit( some ) );
      if( ( b.word.load( std::memory_order_acquire ) & word_bits ) != word_done ) {
        take_from( b, g.fn, g.what, g.count, g.grain, me );
      }
    }
    for( uint32 some = g.threads; some != 0; some &= some - 1 ) {
      box   &b    = box_of( p, styx::helpers::lowest_bit( some ) );
      uint32 seen = b.word.load( std::memory_order_acquire );
      while( ( seen & word_bits ) != word_done ) {
        if( ( seen & word_bits ) == word_full ) {
          if( b.word.compare_exchange_strong( seen, word_held, std::memory_order_acquire ) ) {
            break;
          }
        } else {
          trial::pause();
          seen = b.word.load( std::memory_order_acquire );
        }
      }
    }
    me.held |= g.threads;
  }

  inline bool is_done( worker &me, const group &g ) {
    bool done = g.rest * g.grain >= g.count;
    for( uint32 some = g.threads; some != 0; some &= some - 1 ) {
      const box &b = box_of( *me.of, styx::helpers::lowest_bit( some ) );
      done         = done && ( b.word.load( std::memory_order_acquire ) & word_bits ) == word_done;
    }
    return done;
  }

  // Blocks. Keeps the threads until let_go, or until this thread is done with its own message.
  template <class D>
  inline void run_pieces( worker &me, piece_fn fn, const D &data, uint32 count, uint32 grain ) {
    if( count != 0 ) {
      group g = give( me, fn, data, count, grain, true );
      wait_for( me, g );
    }
  }

  // ---- The threads ----

  // Not so for word_done, which stays until the giver uses the thread again.
  inline bool has_mail( uint32 word ) {
    return ( word & word_bits ) == word_full || word == word_quit;
  }

  inline void work( pool *p, uint32 index ) {
    trial::set_priority( p->options.level );
    worker me = { p, index, 0, false, index };
    box   &b  = box_of( *p, index );
    for( ;; ) {
      trial::spin_clock c;
      bool              more = true;
      uint32            seen = b.word.load( std::memory_order_acquire );
      while( more && !has_mail( seen ) ) {
        more = c.turn( p->options.spin ) || p->awake.load( std::memory_order_relaxed );
        seen = b.word.load( std::memory_order_acquire );
      }
      while( !has_mail( seen ) && !p->awake.load( std::memory_order_seq_cst ) ) {
        p->asleep.fetch_or( 1u << index, std::memory_order_seq_cst );
        seen = b.word.load( std::memory_order_seq_cst );
        if( !has_mail( seen ) && !p->awake.load( std::memory_order_seq_cst ) ) {
          trial::sleep_on( b.word, seen );
        }
        p->asleep.fetch_and( ~( 1u << index ), std::memory_order_seq_cst );
        seen = b.word.load( std::memory_order_acquire );
      }
      if( seen == word_quit ) {
        return;
      }
      if(
        ( seen & word_bits ) != word_full ||
        !b.word.compare_exchange_strong( seen, word_taken, std::memory_order_acquire )
      ) {
        continue; // taken back
      }
      const piece_fn             fn    = b.fn;
      const uint32               count = b.count, grain = b.grain, all = b.group;
      alignas( 8 ) unsigned char what[message_room];
      std::memcpy( what, b.what, message_room );
      if( p->options.chain ) {
        const uint32 group = all & ~( 1u << ( seen >> 8 ) ); // without the giver
        uint32       place = 0;
        for( uint32 some = group & ( ( 1u << index ) - 1 ); some != 0; some &= some - 1 ) {
          ++place;
        }
        wake_two( *p, group, place * 2 + 2 );
      }
      take_from( b, fn, what, count, grain, me );
      if( ( seen & word_look ) != 0 ) {
        const uint32 giver = seen >> 8;
        for( uint32 k = 1; k < p->threads; ++k ) {
          const uint32 i = ( index + k ) % p->threads;
          if( ( all >> i & 1 ) != 0 ) {
            take_from(
              i == giver ? part_of( *p, i ) : box_of( *p, i ), fn, what, count, grain, me
            );
          }
        }
      }
      let_go( me );
      b.word.store( word_done, std::memory_order_release );
    }
  }

  inline box *boxes_for( usize count, mem::arena_ref arena ) {
    box *all = static_cast<box *>( arena.push_bytes_zeroed( count * sizeof( box ), 128 ) );
    for( usize i = 0; i < count; ++i ) {
      new( all + i ) box();
    }
    return all;
  }

  inline pool::pool( mem::arena_ref arena, const pool_options &o )
  : outside{ this, 0, 0, false, 0 }, options( o ),
    threads( o.threads != 0 ? o.threads : std::thread::hardware_concurrency() ), asleep( 0 ),
    awake( false ) {
    boxes   = boxes_for( usize( threads ) * o.apart, arena );
    parts   = boxes_for( usize( threads ) * o.apart, arena );
    running = static_cast<std::thread *>(
      arena.push_bytes( threads * sizeof( std::thread ), alignof( std::thread ) )
    );
    for( uint32 i = 1; i < threads; ++i ) {
      new( running + i ) std::thread( work, this, i );
    }
  }

  inline pool::~pool() {
    for( uint32 i = 1; i < threads; ++i ) { // all are held by the one who ends it, or free
      box_of( *this, i ).word.store( word_quit, std::memory_order_seq_cst );
    }
    std::atomic_thread_fence( std::memory_order_seq_cst );
    wake( *this, ~0u );
    for( uint32 i = 1; i < threads; ++i ) {
      running[i].join();
      running[i].~thread();
    }
  }
} // namespace mail

#if defined( _MSC_VER ) && !defined( __clang__ )
#pragma warning( pop )
#endif
