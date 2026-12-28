#pragma once

// How both() shares its second halves. Included by ../pool.h.
//
// Each thread has a stack of them. The lower ones are shared, and threads without work take the
// lowest, which is the largest in a tree. The upper ones only their owner knows of, so to make and
// run one costs a few ns. A thread that finds nothing to take asks, and the owner sees that the
// next time it makes one, and shares half of what it has. After Lace (see ATTRIBUTIONS.md).

namespace styx {
  namespace thr {
    namespace helpers {
      inline uint64 ends_of( uint32 first, uint32 end ) { return uint64( end ) << 32 | first; }

      // Shares the lower half of what only this thread knows of.
      inline void share( pool &p, seat &own ) {
        const uint32 more = ( own.height - own.split + 1 ) / 2;
        own.split += more;
        // Those who sleep have asked too, and go on asking.
        const bool some_sleep = p.sleepers.load( std::memory_order_relaxed ) != 0;
        own.asked.store( some_sleep ? 1 : 0, std::memory_order_relaxed );
        own.ends.fetch_add( uint64( more ) << 32, std::memory_order_seq_cst );
        wake( p, 1 );
      }

      inline bool take_branch( seat &other, uint32 from, worker &me ) {
        uint64       seen  = other.ends.load( std::memory_order_acquire );
        const uint32 first = uint32( seen ), end = uint32( seen >> 32 );
        if( first >= end ) {
          ask( other );
          return false;
        }
        if( first < from || !other.ends.compare_exchange_strong( seen, seen + 1 ) ) {
          return false;
        }
        branch &b = other.stack[first];
        b.older   = me.of->seats[me.index].queue_taken;
        b.state.store( taker_of( me ), std::memory_order_release );
        if( first + 1 < end ) {
          wake( *me.of, 1 ); // there is more, so the woken wake others
        }
        const usize mark = me.scratch.pos();
        b.run( b.frame, me );
        me.scratch.pop( me.scratch.pos() - mark );
        if( b.state.exchange( branch_done, std::memory_order_acq_rel ) == branch_wanted ) {
          other.bed.post( 1 );
        }
        return true;
      }

      inline bool help( worker &me, uint32 taker, uint64 older ) {
        seat &other = me.of->seats[( taker - branch_taken ) & 0xff];
        return take_branch( other, ( taker - branch_taken ) >> 8, me ) ||
               do_queued( other, older, me );
      }

      // Puts a branch on the stack. False when that is full.
      inline bool push_branch( worker &me, void ( *run )( void *, worker & ), void *frame ) {
        seat &own = me.of->seats[me.index];
        if( own.height == stack_room ) {
          return false;
        }
        branch &b = own.stack[own.height++];
        b.state.store( branch_waiting, std::memory_order_relaxed );
        b.run   = run;
        b.frame = frame;
        if( own.asked.load( std::memory_order_relaxed ) != 0 ) {
          share( *me.of, own );
        }
        return true;
      }

      // Waits for a branch that another thread has taken.
      inline void wait_branch( worker &me, seat &own, branch &b ) {
        pool  &p     = *me.of;
        spin   s     = { 0, 0 };
        uint32 state = b.state.load( std::memory_order_acquire );
        while( state != branch_done ) {
          if( state >= branch_taken && help( me, state, b.older ) ) {
            s = { 0, 0 };
          } else if( !turn( s, p.options.spin ) && state >= branch_taken ) {
            if( b.state.compare_exchange_strong( state, branch_wanted ) ) {
              while( b.state.load( std::memory_order_acquire ) != branch_done ) {
                own.bed.wait(); // may be for something earlier: look again
              }
            }
          }
          state = b.state.load( std::memory_order_acquire );
        }
      }

      // Takes the last branch off the stack. True when it is for the caller to run, false when
      // another thread has done it.
      inline bool pop_branch( worker &me ) {
        seat        &own = me.of->seats[me.index];
        const uint32 at  = own.height - 1;
        if( at >= own.split ) {
          own.height = at;
          return true;
        }
        uint64 seen = own.ends.load( std::memory_order_acquire );
        while( uint32( seen ) <= at ) {
          // Nobody has it. It and half of the others are private again.
          const uint32 first = uint32( seen ), end = first + ( at - first ) / 2;
          if( own.ends.compare_exchange_weak( seen, ends_of( first, end ) ) ) {
            own.split  = end;
            own.height = at;
            return true;
          }
        }
        // It keeps its place until it is done, as this thread may make others while it waits.
        wait_branch( me, own, own.stack[at] );
        // All shared ones were taken, so nobody else changes `ends` now.
        own.height = at;
        own.split  = at;
        own.ends.store( ends_of( at, at ), std::memory_order_release );
        return false;
      }

      // What lies on the caller's stack during a both().
      template <class R, class A> struct both_call {
        R ( *fn )( const A &, worker & );
        const A *b;
        alignas( R ) unsigned char result[sizeof( R )];

        static void run( void *frame, worker &me ) {
          both_call &c = *static_cast<both_call *>( frame );
          new( c.result ) R( c.fn( *c.b, me ) );
        }
      };
      template <class A> struct both_call<void, A> {
        void ( *fn )( const A &, worker & );
        const A *b;

        static void run( void *frame, worker &me ) {
          both_call &c = *static_cast<both_call *>( frame );
          c.fn( *c.b, me );
        }
      };

      // Runs the second half if nobody has, after the first.
      template <class C> void end_both( worker &me, C &c, bool pushed ) {
        if( !pushed || pop_branch( me ) ) {
          const usize mark = me.scratch.pos();
          C::run( &c, me );
          me.scratch.pop( me.scratch.pos() - mark );
        }
      }
    } // namespace helpers
  } // namespace thr
} // namespace styx
