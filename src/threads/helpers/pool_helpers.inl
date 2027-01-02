#pragma once
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h> // prefetches
#endif

// How a pool hands out work. Included by ../pool.h.
//
// A group is `count` things to do, cut into pieces of `grain`. Its opener writes a message into a
// line of each thread's own and rings the bell. The threads take pieces from their own lines, then
// from the others', and count what they did in their own; the one who waits adds up the counts.
//
// A single job goes to one thread that looks for work, in its mailbox, and nobody else notices.
// When none does, it goes into its giver's own queue, for the first one that comes free. So threads
// that are all busy starting jobs don't disturb each other.
//
// Work that nobody has begun with is always taken back by the one who waits for it, so nothing
// depends on a thread that sleeps or is busy.

namespace styx {
  namespace thr {
    namespace helpers {
      constexpr uint32 no_slot     = ~0u;
      constexpr uint64 all_threads = ~uint64( 0 ); // a bit each

      // Work under way: a group, a single job in a box, or nothing (then it is over).
      struct work {
        box   *single;
        uint32 slot;   // of a group, or no_slot
        uint32 target; // the sum of all threads' `done` when the group is over
        uint32 most;   // threads that have a part
      };

      // Counts how long a thread has waited for something.
      struct spin {
        int64  start;
        uint32 turns;
      };

      // Pauses once; false when `most` seconds have gone. Reads the clock now and then only, as
      // that takes longer than a pause.
      inline bool turn( spin &s, fp64 most ) {
        os::pause();
        if( most <= 0 ) {
          return false;
        }
        if( s.turns++ % 16 != 0 ) {
          return true;
        }
        if( s.turns == 1 ) {
          s.start = os::ticks();
        }
        return fp64( os::ticks() - s.start ) * os::tick_seconds() < most;
      }

      // `data` as a message.
      template <class D> message message_of( const D &data ) {
        static_assert(
          sizeof( D ) <= message_room && std::is_trivially_copyable<D>::value,
          "data is copied into each thread's line: give a pointer to something larger"
        );
        message m;
        std::memcpy( m.bytes, &data, sizeof( D ) );
        return m;
      }

      // The first that nobody has taken and the end, of a thread's pieces or its shared branches.
      // Both are in one atomic value: the first in its lower half, so that adding 1 takes it.
      struct ends {
        uint32 first, end;
      };
      inline uint64 packed( uint32 first, uint32 end ) { return uint64( end ) << 32 | first; }
      inline ends   unpacked( uint64 both ) { return { uint32( both ), uint32( both >> 32 ) }; }
      inline bool   any_left( uint64 both ) {
        const ends e = unpacked( both );
        return e.first < e.end;
      }

      inline line &line_of( pool &p, uint32 slot, uint32 thread ) {
        return p.lines[slot * p.threads + thread];
      }

      // ---- Sleeping ----

      // Wakes these threads, whose bits in `dozing` the caller has cleared. Only the first of them
      // directly: that one wakes the others, which takes long.
      inline void rouse( pool &p, uint64 who ) {
        if( who != 0 ) {
          seat &first   = p.seats[styx::helpers::lowest_bit( who )];
          first.to_wake = who & ( who - 1 );
          first.gate.post( 1 );
        }
      }

      // Wakes those of the threads in `who`, a bit each, that sleep, and at most n of them.
      inline void wake( pool &p, uint64 who, uint32 n ) {
        uint64 asleep = p.dozing.load( std::memory_order_seq_cst );
        uint64 some   = 0;
        do {
          uint64 left = asleep & who;
          for( uint32 i = 0; i < n && left != 0; ++i ) {
            left &= left - 1;
          }
          some = asleep & who & ~left;
        } while( some != 0 && !p.dozing.compare_exchange_weak( asleep, asleep & ~some ) );
        rouse( p, some );
      }

      inline bool any_queued( const pool &p, std::memory_order o ) {
        for( uint32 i = 0; i < p.threads; ++i ) {
          const bool shared = any_left( p.seats[i].ends.load( o ) );
          if( p.seats[i].queued.load( o ) != 0 || shared ) {
            return true;
          }
        }
        return false;
      }

      // Whether there is something for this thread since it saw the bell at `seen`.
      inline bool anything( const pool &p, const box &mail, uint32 seen, std::memory_order o ) {
        return p.bell.load( o ) != seen || mail.state.load( o ) == box_full || any_queued( p, o );
      }

      // Asks a thread to share the branches it has.
      inline void ask( seat &other ) {
        if( other.asked.load( std::memory_order_relaxed ) == 0 ) {
          other.asked.store( 1, std::memory_order_relaxed );
        }
      }

      // The thread sets its bit in `dozing`. Whoever clears it again, to wake the thread, posts its
      // gate once; only when the thread clears it itself does it not go through the gate.
      inline void sleep( pool &p, const box &mail, uint32 index, uint32 seen ) {
        const uint64 bit = uint64( 1 ) << index;
        p.dozing.fetch_or( bit, std::memory_order_seq_cst );
        for( uint32 i = 0; i < p.threads; ++i ) {
          ask( p.seats[i] );
        }
        if(
          ( anything( p, mail, seen, std::memory_order_seq_cst ) ||
            p.awake.load( std::memory_order_seq_cst ) != 0 ) &&
          ( p.dozing.fetch_and( ~bit, std::memory_order_seq_cst ) & bit ) != 0
        ) {
          return;
        }
        seat &own = p.seats[index];
        own.gate.wait();
        // It wakes four, who share the others between them. With 16 threads that is as soon done as
        // one semaphore for all; two or fifteen each take some 10% longer.
        uint64 part[4] = {};
        uint32 k       = 0;
        for( uint64 rest = own.to_wake; rest != 0; rest &= rest - 1 ) {
          part[k++ % 4] |= rest & ( ~rest + 1 );
        }
        for( uint32 i = 0; i < 4; ++i ) {
          rouse( p, part[i] );
        }
      }

      // Takes what a piece of work pushed off the thread's scratch arena again, if anything.
      inline void put_back( worker &me, usize mark ) {
        const usize pushed = me.scratch.pos() - mark;
        if( pushed != 0 ) {
          me.scratch.pop( pushed );
        }
      }

      // ---- Groups ----

      inline void do_piece(
        piece_fn fn, message &what, uint32 from, uint32 count, uint32 grain, worker &me
      ) {
        const usize mark = me.scratch.pos();
        fn( what.bytes, from, count - from < grain ? count : from + grain, me );
        put_back( me, mark );
      }

      // Takes pieces from one thread's part until none are left. Returns how many.
      inline uint32 take_from( line &l, worker &me ) {
        uint32   n     = 0;
        piece_fn fn    = nullptr;
        uint32   count = 0, grain = 0;
        message  what;
        for( ;; ) {
          if( !any_left( l.pieces.load( std::memory_order_relaxed ) ) ) {
            return n;
          }
          const ends now = unpacked( l.pieces.fetch_add( 1, std::memory_order_acquire ) );
          if( now.first >= now.end ) {
            return n;
          }
          if( n++ == 0 ) {
            fn    = l.fn;
            count = l.count;
            grain = l.grain;
            what  = l.what;
          }
          do_piece( fn, what, now.first * grain, count, grain, me );
        }
      }

      // Its own part first, then those of the threads below `look`. Then counts them all as done,
      // after which the group may be over and its slot in use for another.
      inline void do_pieces( uint32 s, uint32 look, worker &me ) {
        pool  &p = *me.of;
        uint32 n = take_from( line_of( p, s, me.index ), me );
        for( uint32 k = 1; k <= look; ++k ) {
          n += take_from( line_of( p, s, ( me.index + k ) % look ), me );
        }
        if( n != 0 ) {
          line_of( p, s, me.index ).done.fetch_add( n, std::memory_order_seq_cst );
          const uint32 waiter = p.slots[s].waiter.load( std::memory_order_seq_cst );
          if( waiter != 0 ) {
            p.seats[waiter - 1].bed.post( 1 );
          }
        }
      }

      inline bool group_done( pool &p, const work &w ) {
        uint32 done = 0;
        for( uint32 i = 0; i < p.threads; ++i ) {
          done += line_of( p, w.slot, i ).done.load( std::memory_order_seq_cst );
        }
        return done == w.target;
      }

      inline uint32 grain_for( uint32 count, uint32 grain, uint32 threads ) {
        const uint32 own = count / ( threads * 8 );
        if( grain != 0 ) {
          return grain;
        }
        return own != 0 ? own : 1;
      }

      // Tells the threads about fn over 0 to count, `grain` at a time, on `most_threads` at most.
      // Without others to help, or a slot, it does everything at once. `waits`: the caller goes on
      // to wait for it, so it gets a part too even when there are few pieces.
      inline work open_group(
        worker &me, piece_fn fn, message what, uint32 count, uint32 grain, uint32 most_threads,
        bool waits
      ) {
        pool        &p      = *me.of;
        const uint32 pieces = count / grain + ( count % grain != 0 ? 1 : 0 );
        const uint32 most   = most_threads < p.threads ? most_threads : p.threads;
        work         w      = { nullptr, no_slot, 0, most };
        if( most > 1 && pieces > ( waits ? 1u : 0u ) ) {
          uint32 taken = p.slots_taken.load( std::memory_order_relaxed );
          while( taken != ~0u && w.slot == no_slot ) {
            const uint32 s = styx::helpers::lowest_bit( taken ^ ~0u );
            if(
              p.slots_taken.compare_exchange_weak(
                taken, taken | 1u << s, std::memory_order_acquire, std::memory_order_relaxed
              )
            ) {
              w.slot = s;
            }
          }
        }
        if( w.slot == no_slot ) {
          for( uint32 i = 0; i < pieces; ++i ) {
            do_piece( fn, what, i * grain, count, grain, me );
          }
          return w;
        }
        slot &s = p.slots[w.slot];
        s.pieces += pieces;
        w.target = s.pieces;
        // To look through the others' lines costs as much as all the rest. When none has more than
        // one piece, only the one who waits does it, for threads that are late.
        const uint32 look = waits && pieces <= most ? 0 : most;
        // With fewer pieces than threads, the others get them before the one who asks.
        const uint32 shift = !waits && pieces < most ? me.index + 1 : 0;
        const uint32 parts = pieces < most ? pieces : most;
        // The others needn't know of it when they have no part and nothing to look for.
        const uint32 told = look != 0 ? most : parts;
        w.most            = told;
        uint64 who        = 0; // those with a part
        for( uint32 k = told; k-- > 0; ) {
          const uint32 from = k < parts ? uint32( uint64( pieces ) * k / parts ) : 0;
          const uint32 to   = k < parts ? uint32( uint64( pieces ) * ( k + 1 ) / parts ) : 0;
          const uint32 at   = ( k + shift ) % most;
          line        &l    = line_of( p, w.slot, at );
          who |= uint64( k < parts ? 1 : 0 ) << at;
          l.fn    = fn;
          l.count = count;
          l.grain = grain;
          l.what  = what;
          l.look.store( uint16( look ), std::memory_order_relaxed );
          l.pieces.store( packed( from, to ), std::memory_order_release );
          l.turn.store(
            uint16( l.turn.load( std::memory_order_relaxed ) + 1 ), std::memory_order_release
          );
        }
        uint32 used = p.slots_used.load( std::memory_order_relaxed );
        while( used <= w.slot && !p.slots_used.compare_exchange_weak( used, w.slot + 1 ) ) {
        }
        p.bell.fetch_add( 1, std::memory_order_seq_cst );
        wake( p, who, parts );
        return w;
      }

      // Helps until every piece is taken, then waits for the threads still at work on theirs.
      inline void wait_group( worker &me, const work &w ) {
        pool &p = *me.of;
        do_pieces( w.slot, w.most, me );
        spin s    = { 0, 0 };
        bool more = true;
        while( more && !group_done( p, w ) ) {
          more = turn( s, p.options.spin );
        }
        if( !more ) {
          slot &at = p.slots[w.slot];
          at.waiter.store( me.index + 1, std::memory_order_seq_cst );
          while( !group_done( p, w ) ) {
            p.seats[me.index].bed.wait(); // may be for something earlier: look again
          }
          at.waiter.store( 0, std::memory_order_seq_cst );
        }
        p.slots_taken.fetch_and( ~( 1u << w.slot ), std::memory_order_release );
      }

      // ---- Single jobs ----

      inline void fill( box &b, piece_fn fn, const message &what, uint32 giver ) {
        b.fn    = fn;
        b.what  = what;
        b.giver = giver;
        b.taker.store( 0, std::memory_order_relaxed );
      }

      // Tells who has taken something: its index, and how high its stack was then.
      inline uint32 taker_of( const worker &me ) {
        return branch_taken + ( me.of->seats[me.index].height << 8 | me.index );
      }

      // While `taker` is at what this thread waits for: does one of the jobs or branches it has
      // made for that, and nothing older. Implemented in branch_helpers.inl.
      inline bool help( worker &me, uint32 taker, uint64 older );
      // Takes the first branch that thread shares, unless it is below `from`, and runs it.
      inline bool take_branch( seat &other, uint32 from, worker &me );

      // Gives the job to a thread that looks for work. Null when there is none.
      inline box *send( worker &me, piece_fn fn, const message &what ) {
        pool        &p      = *me.of;
        uint32      &last   = p.seats[me.index].last_asked;
        const uint32 others = p.threads - 1;
        for( uint32 k = 0; k < others; ++k ) {
          const uint32 at = last + k < others ? last + k : last + k - others;
          box         &b  = p.mail[at + 1];
          if(
            b.idle.load( std::memory_order_relaxed ) == 0 ||
            b.state.load( std::memory_order_relaxed ) != box_free
          ) {
            continue;
          }
          uint32 seen = box_free;
          if( !b.state.compare_exchange_strong(
                seen, box_held, std::memory_order_acquire, std::memory_order_relaxed
              ) ) {
            continue;
          }
          fill( b, fn, what, me.index );
          b.state.store( box_full, std::memory_order_seq_cst );
          last = at;
          // One that was falling asleep may have looked before the job was there.
          if( ( p.dozing.load( std::memory_order_seq_cst ) >> ( at + 1 ) & 1 ) == 0 ) {
            return &b;
          }
          seen = box_full;
          if( !b.state.compare_exchange_strong(
                seen, box_held, std::memory_order_acquire, std::memory_order_relaxed
              ) ) {
            return &b; // it saw it after all
          }
          b.state.store( box_free, std::memory_order_release );
        }
        return nullptr;
      }

      // Puts the job in the thread's own queue. Null when that is full.
      inline box *enqueue( worker &me, piece_fn fn, const message &what ) {
        seat &own = me.of->seats[me.index];
        if( own.queue_taken == ~uint64( 0 ) ) {
          return nullptr;
        }
        const uint32 i   = styx::helpers::lowest_bit( ~own.queue_taken );
        const uint64 bit = uint64( 1 ) << i;
        box         &b   = own.queue[i];
        own.queue_taken |= bit;
        fill( b, fn, what, me.index );
        // The bit first, so that one who takes the job also clears its bit. A bit left behind would
        // keep all threads looking.
        own.queued.fetch_or( bit, std::memory_order_seq_cst );
        b.state.store( box_full, std::memory_order_release );
        wake( *me.of, all_threads, 1 );
        return &b;
      }

      // Runs the job in b, which this thread has taken, and tells the one who waits.
      inline void do_job( box &b, worker &me ) {
        const uint32 giver = b.giver;
        b.older            = me.of->seats[me.index].queue_taken;
        b.taker.store( taker_of( me ), std::memory_order_release );
        do_piece( b.fn, b.what, 0, 1, 1, me );
        if( b.state.exchange( box_done, std::memory_order_acq_rel ) == box_wanted ) {
          me.of->seats[giver].bed.post( 1 );
        }
      }

      inline bool take_job( box &b ) {
        uint32 seen = box_full;
        return b.state.load( std::memory_order_relaxed ) == box_full &&
               b.state.compare_exchange_strong(
                 seen, box_taken, std::memory_order_acquire, std::memory_order_relaxed
               );
      }

      // Runs one job from that thread's queue, if there is one that nobody else takes first, and
      // that isn't one of `not_these`.
      inline bool do_queued( seat &other, uint64 not_these, worker &me ) {
        for( uint64 some = other.queued.load( std::memory_order_acquire ) & ~not_these; some != 0;
             some &= some - 1 ) {
          const uint32 i = styx::helpers::lowest_bit( some );
          if( take_job( other.queue[i] ) ) {
            other.queued.fetch_and( ~( uint64( 1 ) << i ), std::memory_order_relaxed );
            do_job( other.queue[i], me );
            return true;
          }
        }
        return false;
      }

      // The bit of a box in this thread's queue: 0 for a mailbox.
      inline uint64 queue_bit( const seat &own, const box &b ) {
        const bool queued = &b >= own.queue && &b < own.queue + queue_room;
        return queued ? uint64( 1 ) << ( &b - own.queue ) : 0;
      }

      // Gives the box back for the next job. Only for the one who gave the job.
      inline void clear_box( worker &me, box &b ) {
        seat &own = me.of->seats[me.index];
        b.state.store( box_free, std::memory_order_release );
        own.queue_taken &= ~queue_bit( own, b );
      }

      // Takes the job back and runs it if nobody has begun with it, otherwise waits for it.
      inline void wait_single( worker &me, box &b ) {
        pool &p = *me.of;
        if( take_job( b ) ) {
          const uint64 bit = queue_bit( p.seats[me.index], b );
          if( bit != 0 ) {
            p.seats[me.index].queued.fetch_and( ~bit, std::memory_order_relaxed );
          }
          const piece_fn fn   = b.fn;
          message        what = b.what;
          clear_box( me, b );
          do_piece( fn, what, 0, 1, 1, me );
          return;
        }
        spin s    = { 0, 0 };
        bool more = true;
        while( more && b.state.load( std::memory_order_acquire ) != box_done ) {
          const uint32 taker = b.taker.load( std::memory_order_acquire );
          if( taker != 0 && help( me, taker, b.older ) ) {
            s = { 0, 0 };
          } else {
            more = turn( s, p.options.spin );
          }
        }
        if( !more ) {
          uint32 seen = box_taken;
          if( b.state.compare_exchange_strong( seen, box_wanted, std::memory_order_acquire ) ) {
            while( b.state.load( std::memory_order_acquire ) != box_done ) {
              p.seats[me.index].bed.wait(); // may be for something earlier: look again
            }
          }
        }
        clear_box( me, b );
      }

      // ---- Both ----

      inline work open_single( worker &me, piece_fn fn, message what ) {
        work w = { nullptr, no_slot, 0, 0 };
        if( me.of->threads > 1 ) {
          // With older jobs in its queue it lies behind them: in a tree of jobs they are larger.
          if( me.of->seats[me.index].queued.load( std::memory_order_relaxed ) == 0 ) {
            w.single = send( me, fn, what );
          }
          if( w.single == nullptr ) {
            w.single = enqueue( me, fn, what );
          }
        }
        if( w.single == nullptr ) {
          do_piece( fn, what, 0, 1, 1, me );
        }
        return w;
      }

      inline void wait_for( worker &me, work &w ) {
        if( w.single != nullptr ) {
          wait_single( me, *w.single );
          w.single = nullptr;
        } else if( w.slot != no_slot ) {
          wait_group( me, w );
          w.slot = no_slot;
        }
      }

      inline bool over( worker &me, const work &w ) {
        if( w.single != nullptr ) {
          return w.single->state.load( std::memory_order_acquire ) == box_done;
        }
        return w.slot == no_slot || group_done( *me.of, w );
      }

      // ---- The threads ----

      inline void run_thread( void *data ) {
        worker      &me = *static_cast<worker *>( data );
        pool        &p  = *me.of;
        box         &b  = p.mail[me.index];
        const uint32 i  = me.index;
        if( p.options.level != os::priority_normal ) { // Linux: else as the one that made the pool
          os::set_priority( p.options.level );
        }
        if( p.options.own_cores ) {
          os::stay_on( os::core_cpus( i % os::core_count() ) );
        }
        uint16 last_turn[slot_room] = {};
        uint32 at                   = i; // whose queue it looked at last
        for( ;; ) {
          // The bell first: it rings after `ending` is set, so one who sees no end sees it ring
          // later.
          const uint32 seen = p.bell.load( std::memory_order_seq_cst );
          if( p.ending.load( std::memory_order_seq_cst ) ) {
            return;
          }
          const uint32 used = p.slots_used.load( std::memory_order_relaxed );
          bool         did  = false;
          for( uint32 s = 0; s < used; ++s ) {
            line        &l    = line_of( p, s, i );
            const uint16 last = l.turn.load( std::memory_order_acquire );
            if( last != last_turn[s] ) {
              last_turn[s] = last;
              do_pieces( s, l.look.load( std::memory_order_relaxed ), me );
              did = true;
            }
          }
          if( take_job( b ) ) {
            do_job( b, me );
            did = true;
          }
          if( did ) {
            continue;
          }
          b.idle.store( 1, std::memory_order_relaxed );
          spin s     = { 0, 0 };
          bool more  = true;
          bool found = false;
          while( more && !found ) {
            more  = turn( s, p.options.spin ) || p.awake.load( std::memory_order_relaxed ) != 0;
            found = p.bell.load( std::memory_order_relaxed ) != seen ||
                    b.state.load( std::memory_order_relaxed ) == box_full;
            // Two of the queues each time: to look at all of them would double what a loop costs.
            for( uint32 k = 0; k < 2 && !found; ++k ) {
              at               = at + 1 < p.threads ? at + 1 : 0;
              seat      &other = p.seats[at];
              const bool some  = any_left( other.ends.load( std::memory_order_relaxed ) );
              if( some || other.queued.load( std::memory_order_relaxed ) != 0 ) {
                b.idle.store( 0, std::memory_order_relaxed );
                if( !some || !take_branch( other, 0, me ) ) {
                  do_queued( other, 0, me );
                }
                found = true;
              } else {
                ask( other );
              }
            }
          }
          b.idle.store( 0, std::memory_order_relaxed );
          if( !found ) {
            sleep( p, b, i, seen );
          }
        }
      }

      // Ends the first n of the pool's own threads.
      inline void end_threads( pool &p, uint32 n ) {
        p.ending.store( true, std::memory_order_seq_cst );
        p.bell.fetch_add( 1, std::memory_order_seq_cst );
        wake( p, all_threads, p.threads );
        for( uint32 i = 1; i <= n; ++i ) {
          os::join_thread( p.seats[i].thread );
        }
      }

      // Starts p.threads - 1 of them, or none and returns how many the OS had.
      inline uint32 start_threads( pool &p, worker *workers ) {
        for( uint32 i = 1; i < p.threads; ++i ) {
          p.seats[i].thread = os::thread{ run_thread, workers + i, 0 };
          if( !os::start_thread( p.seats[i].thread ) ) {
            end_threads( p, i - 1 );
            p.ending.store( false, std::memory_order_seq_cst );
            return i - 1;
          }
        }
        return p.threads - 1;
      }

      template <class T> T *zeroed_lines( usize count, mem::arena_ref arena ) {
        static_assert( sizeof( T ) % 64 == 0, "lines of their own" );
        T *all = static_cast<T *>( arena.push_bytes( count * sizeof( T ), 64 ) );
        for( usize i = 0; i < count; ++i ) {
          new( all + i ) T();
        }
        return all;
      }
    } // namespace helpers
  } // namespace thr
} // namespace styx
