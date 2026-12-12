#pragma once
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <new>
#include <type_traits>

#include "../copy.h"

// The typed pushes' shared code (namespace styx::mem::helpers, not part of the API): element
// sizes and the typed pushes, which construct T in what the untyped pushes return. The typed
// classes in typed_arena.h, and the untyped arenas' push<T> members, are thin one-line calls
// into these. Code outside styx::mem calls them at its own risk: they may change without
// notice.

namespace styx {
  namespace mem {
    namespace helpers {
      // n elements of `size` bytes, or SIZE_MAX (which never fits) if that overflows.
      inline std::size_t array_bytes( std::size_t n, std::size_t size ) {
        return n > SIZE_MAX / size ? SIZE_MAX : n * size;
      }

      // n elements of `size` bytes, for a typed arena's sizes; an overflow goes through
      // STYX_MEM_FAIL, then abort.
      inline std::size_t element_bytes( std::size_t n, std::size_t size, const char *kind ) {
        if( n > SIZE_MAX / size ) {
          char msg[160];
          std::snprintf(
            msg, sizeof msg, "styx: %s: %zu elements of %zu bytes is more than memory can hold",
            kind, n, size
          );
          fail( msg );
        }
        return n * size;
      }

      // STYX_MEM_CHECK (opt-in, any build): the typed arenas' operator[] checks that the index is
      // below count(), i.e. that the element lies below the position, and reports through
      // STYX_MEM_FAIL, then aborts, if not. Without it, operator[] is a plain index.
      inline void check_index(
        const arena_state &s, std::size_t i, std::size_t size, const char *kind
      ) {
#if defined( STYX_MEM_CHECK )
        if( i >= s.pos / size ) {
          char msg[160];
          std::snprintf(
            msg, sizeof msg, "styx: %s: index %zu out of range (count %zu)", kind, i, s.pos / size
          );
          fail( msg );
        }
#else
        (void)s;
        (void)i;
        (void)size;
        (void)kind;
#endif
      }

      // The arenas never run destructors, so every typed push takes only trivially destructible
      // types. The typed classes check it too, for a clearer error at the class.
      // The typed arenas' pop: n elements of `size` bytes, or false when fewer are there.
      inline bool typed_pop( arena_state &s, std::size_t n, std::size_t size ) {
        return n <= s.pos / size && pop( s, n * size );
      }
      // The typed arenas' last(): the last element, or nullptr when there is none.
      inline void *typed_last( const arena_state &s, std::size_t size ) {
        return s.pos >= size ? s.data + s.pos - size : nullptr;
      }

      template <class T> void check_type() {
        static_assert(
          std::is_trivially_destructible<T>::value,
          "styx arenas never run destructors: T must be trivially destructible"
        );
      }

      template <class T> T *construct( void *p ) {
        check_type<T>();
        return p == nullptr ? nullptr : new( p ) T;
      }
      template <class T> T *construct( void *p, const T &value ) {
        check_type<T>();
        return p == nullptr ? nullptr : new( p ) T( value );
      }
      // As construct, for the pushes that never return null (push_array( 0 ) on an empty arena
      // returns null, but constructs nothing): no null check, so the compiler doesn't test the
      // arena's data on every push.
      template <class T> T *place( void *p ) {
        check_type<T>();
        return new( p ) T;
      }
      template <class T> T *place( void *p, const T &value ) {
        check_type<T>();
        return new( p ) T( value );
      }
      template <class T> T *place_array( void *p, std::size_t n ) {
        check_type<T>();
        T *a = static_cast<T *>( p );
        for( std::size_t i = 0; i < n; ++i ) {
          new( a + i ) T;
        }
        return a;
      }
      // n elements copy-constructed from values[0..n), which must not lie in the pushed range.
      // A type whose copy constructor is trivial (it copies the bytes) is copied with mem::copy,
      // as std::uninitialized_copy uses memcpy: the compilers don't turn the loop into a copy as
      // fast for large blocks (explorations/arena_fill).
      template <class T> T *place_copies( void *p, const T *values, std::size_t n ) {
        check_type<T>();
        T *a = static_cast<T *>( p );
        if constexpr( std::is_trivially_copy_constructible<T>::value ) {
          if( n != 0 ) {
            mem::copy( static_cast<void *>( a ), values, n * sizeof( T ) );
          }
        } else {
          for( std::size_t i = 0; i < n; ++i ) {
            new( a + i ) T( values[i] );
          }
        }
        return a;
      }
      template <class T> T *construct_copies( void *p, const T *values, std::size_t n ) {
        return p == nullptr ? nullptr : place_copies<T>( p, values, n );
      }
      template <class T> T *construct_array( void *p, std::size_t n ) {
        check_type<T>();
        if( p == nullptr ) {
          return nullptr;
        }
        T *a = static_cast<T *>( p );
        for( std::size_t i = 0; i < n; ++i ) {
          new( a + i ) T;
        }
        return a;
      }

      // The typed arenas' fast path. A typed arena's data starts at a multiple of alignof( T )
      // and every push is a whole number of elements, so pos is always a multiple of
      // sizeof( T ), itself a multiple of alignof( T ): the next push starts at pos, with no
      // alignment step. Only the fit is checked (pos <= end always). What doesn't fit takes the
      // untyped slow path, whose alignment step then changes nothing.
      inline void *try_push_packed( arena_state &s, std::size_t size, std::size_t align ) {
        if( STYX_LIKELY( size <= s.end - s.pos ) ) {
          char *p = s.data + s.pos;
          store_relaxed( s.pos, s.pos + size );
          unpoison( p, size );
          return p;
        }
        return push_slow( s, size, align );
      }
      inline void *push_packed(
        arena_state &s, std::size_t size, std::size_t align, const char *kind
      ) {
        if( STYX_LIKELY( size <= s.end - s.pos ) ) {
          char *p = s.data + s.pos;
          store_relaxed( s.pos, s.pos + size );
          unpoison( p, size );
          return p;
        }
        void *p = push_slow( s, size, align );
        if( p == nullptr ) {
          push_fail( s, size, align, kind );
        }
        return p;
      }

      // The raw push for a typed push: packed for a typed arena (pos is always a whole number of
      // elements), aligned for an untyped arena, whose pos may be anywhere.
      template <bool packed>
      void *push_for( arena_state &s, std::size_t size, std::size_t align, const char *kind ) {
        if constexpr( packed ) {
          return push_packed( s, size, align, kind );
        } else {
          return push( s, size, align, kind );
        }
      }
      template <bool packed>
      void *try_push_for( arena_state &s, std::size_t size, std::size_t align ) {
        if constexpr( packed ) {
          return try_push_packed( s, size, align );
        } else {
          return try_push( s, size, align );
        }
      }

      // The typed pushes, over an arena's state; `kind` names the arena in failure messages.
      // `packed` is true for the typed arenas, false for the untyped arenas' push<T>.
      template <class T, bool packed = true> T *typed_push( arena_state &s, const char *kind ) {
        return place<T>( push_for<packed>( s, sizeof( T ), alignof( T ), kind ) );
      }
      template <class T, bool packed = true>
      T *typed_push( arena_state &s, const T &value, const char *kind ) {
        return place<T>( push_for<packed>( s, sizeof( T ), alignof( T ), kind ), value );
      }
      template <class T, bool packed = true>
      T *typed_push_array( arena_state &s, std::size_t n, const char *kind ) {
        return place_array<T>(
          push_for<packed>( s, array_bytes( n, sizeof( T ) ), alignof( T ), kind ), n
        );
      }
      template <class T, bool packed = true>
      T *typed_push_copies( arena_state &s, const T *values, std::size_t n, const char *kind ) {
        return place_copies<T>(
          push_for<packed>( s, array_bytes( n, sizeof( T ) ), alignof( T ), kind ), values, n
        );
      }
      template <class T, bool packed = true>
      T *typed_try_push_copies( arena_state &s, const T *values, std::size_t n ) {
        return construct_copies<T>(
          try_push_for<packed>( s, array_bytes( n, sizeof( T ) ), alignof( T ) ), values, n
        );
      }
      template <class T, bool packed = true> T *typed_try_push( arena_state &s ) {
        return construct<T>( try_push_for<packed>( s, sizeof( T ), alignof( T ) ) );
      }
      template <class T, bool packed = true> T *typed_try_push( arena_state &s, const T &value ) {
        return construct<T>( try_push_for<packed>( s, sizeof( T ), alignof( T ) ), value );
      }
      template <class T, bool packed = true>
      T *typed_try_push_array( arena_state &s, std::size_t n ) {
        return construct_array<T>(
          try_push_for<packed>( s, array_bytes( n, sizeof( T ) ), alignof( T ) ), n
        );
      }
      template <class T, bool packed = true>
      T *typed_push_zeroed( arena_state &s, const char *kind ) {
        return place<T>(
          std::memset( push_for<packed>( s, sizeof( T ), alignof( T ), kind ), 0, sizeof( T ) )
        );
      }
      template <class T, bool packed = true>
      T *typed_push_array_zeroed( arena_state &s, std::size_t n, const char *kind ) {
        const std::size_t bytes = array_bytes( n, sizeof( T ) );
        return construct_array<T>(
          zeroed( push_for<packed>( s, bytes, alignof( T ), kind ), bytes ), n
        );
      }
      template <class T, bool packed = true> T *typed_try_push_zeroed( arena_state &s ) {
        return construct<T>(
          zeroed( try_push_for<packed>( s, sizeof( T ), alignof( T ) ), sizeof( T ) )
        );
      }
      template <class T, bool packed = true>
      T *typed_try_push_array_zeroed( arena_state &s, std::size_t n ) {
        const std::size_t bytes = array_bytes( n, sizeof( T ) );
        return construct_array<T>(
          zeroed( try_push_for<packed>( s, bytes, alignof( T ) ), bytes ), n
        );
      }
    } // namespace helpers
  } // namespace mem
} // namespace styx
