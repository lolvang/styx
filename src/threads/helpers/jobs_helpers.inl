#pragma once

// What a typed job puts in a message to a thread. Included by ../jobs.h.

namespace styx {
  namespace thr {
    namespace helpers {
      // Jobs over a slice of arguments.
      template <class R, class A> struct many_call {
        R ( *fn )( const A &, worker & );
        fetch_fn<A> ahead; // or nullptr
        const A    *args;
        R          *results; // nullptr for void

        static void piece( void *data, uint32 from, uint32 to, worker &me ) {
          const many_call c  = *static_cast<const many_call *>( data );
          const uint32    by = c.ahead != nullptr ? me.of->options.jobs_ahead : 0;
          for( uint32 i = from; i < to && i - from < by; ++i ) {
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

      // A single job whose argument goes along.
      template <class R, class A> struct one_call {
        R ( *fn )( const A &, worker & );
        R *result; // nullptr for void
        A  args;

        static void piece( void *data, uint32, uint32, worker &me ) {
          const one_call &c = *static_cast<const one_call *>( data );
          if constexpr( std::is_void<R>::value ) {
            c.fn( c.args, me );
          } else {
            new( c.result ) R( c.fn( c.args, me ) );
          }
        }
      };

      template <class R> R *room_for( usize count, mem::arena_ref arena ) {
        if constexpr( std::is_void<R>::value ) {
          return nullptr;
        } else {
          static_assert( std::is_trivially_destructible<R>::value, "arenas run no destructors" );
          return static_cast<R *>( arena.push_bytes( count * sizeof( R ), alignof( R ) ) );
        }
      }

      inline uint32 grain_for( uint32 count, uint32 grain, uint32 threads ) {
        const uint32 own = count / ( threads * 8 );
        return grain != 0 ? grain : own != 0 ? own : 1;
      }

      template <class R> job<R> job_of( work *w, R *result ) {
        if constexpr( std::is_void<R>::value ) {
          (void)result;
          return job<R>{ w };
        } else {
          return job<R>{ w, result };
        }
      }
    } // namespace helpers
  } // namespace thr
} // namespace styx
