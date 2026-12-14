#pragma once
#include <cstddef>
#include <new>
#include <type_traits>

#include "helpers/collections_helpers.inl"
#include "helpers/ring_helpers.inl"

namespace styx {
  namespace col {
    // Collections over a ring: an array whose index wraps around, so that position i is slot
    // i % capacity. Positions only grow, which is what makes them easy to reason about: a later
    // element always has a higher position, and the slot it takes is found by the wrap.
    //
    //   ring_buffer<T>   the ring itself: slots of a power-of-two count, indexed by position
    //   fifo_queue<T>    first in, first out, on a ring_buffer: push at the back, pop the front
    //   block_ring<T>    contiguous blocks of any size, released oldest first: a block that
    //                    would cross the ring's end starts the next lap instead
    //
    // As the arrays, they take their memory from an arena at once when made, never grow, need
    // a trivially destructible T, keep their state in public fields, move but don't copy, and
    // check indexes and the arena's resets under STYX_MEM_CHECK. A capacity of 0 makes an empty
    // one that takes no memory, every push failing.

    // Slots of a power-of-two count (the capacity asked for, rounded up), indexed by any
    // position: r[i] is slot i & mask. The slots start unset; it holds no count and no
    // positions, the code that uses it does.
    template <class T> struct ring_buffer {
      static_assert(
        std::is_trivially_destructible<T>::value,
        "styx arenas never run destructors: T must be trivially destructible"
      );

      mem::arena_ref arena;
      T             *data;
      std::size_t    cap;    // slots, a power of two (0 for an empty ring)
      std::size_t    mask;   // cap - 1
      std::size_t    resets; // the arena's reset count when data was taken

      ring_buffer( mem::arena_ref a, std::size_t capacity )
      : arena( a ), data( nullptr ), cap( helpers::ring_capacity( capacity ) ),
        mask( cap != 0 ? cap - 1 : 0 ), resets( a.reset_count() ) {
        if( cap != 0 ) {
          data = static_cast<T *>( a.push_bytes(
            mem::helpers::element_bytes( cap, sizeof( T ), "ring_buffer" ), alignof( T )
          ) );
        }
      }
      ring_buffer( const ring_buffer & )            = delete;
      ring_buffer &operator=( const ring_buffer & ) = delete;
      ring_buffer( ring_buffer &&other ) noexcept
      : arena( other.arena ), data( other.data ), cap( other.cap ), mask( other.mask ),
        resets( other.resets ) {
        other.empty();
      }
      // The old slots stay in their arena until its reset.
      ring_buffer &operator=( ring_buffer &&other ) noexcept {
        if( this != &other ) {
          arena  = other.arena;
          data   = other.data;
          cap    = other.cap;
          mask   = other.mask;
          resets = other.resets;
          other.empty();
        }
        return *this;
      }

      T &operator[]( std::size_t i ) const {
        helpers::check_resets( arena, data, resets, "ring_buffer" );
        helpers::check_index( 0, cap, "ring_buffer" ); // an empty ring has no slots
        return data[i & mask];
      }

      private:
      void empty() {
        data = nullptr;
        cap  = 0;
        mask = 0;
      }
    };

    // First in, first out on a ring_buffer: elements are pushed at the back and leave from the
    // front. first is the front's position and next the position the next push takes, so the
    // queue holds next - first elements, and both only grow. Pushing onto a full queue is
    // reported through STYX_MEM_FAIL, then abort; try_push returns nullptr instead.
    template <class T> struct fifo_queue {
      ring_buffer<T> ring;
      std::size_t    first; // the front's position
      std::size_t    next;  // the position the next push takes

      fifo_queue( mem::arena_ref a, std::size_t capacity )
      : ring( a, capacity ), first( 0 ), next( 0 ) {}
      fifo_queue( const fifo_queue & )            = delete;
      fifo_queue &operator=( const fifo_queue & ) = delete;
      fifo_queue( fifo_queue &&other ) noexcept
      : ring( static_cast<ring_buffer<T> &&>( other.ring ) ), first( other.first ),
        next( other.next ) {
        other.first = other.next = 0;
      }
      fifo_queue &operator=( fifo_queue &&other ) noexcept {
        if( this != &other ) {
          ring        = static_cast<ring_buffer<T> &&>( other.ring );
          first       = other.first;
          next        = other.next;
          other.first = other.next = 0;
        }
        return *this;
      }

      std::size_t count() const { return next - first; }
      bool        empty() const { return next == first; }

      T *push() { return new( slot() ) T; }
      T *push( const T &value ) { return new( slot() ) T( value ); }
      T *try_push( const T &value ) {
        if( next - first == ring.cap ) {
          return nullptr;
        }
        return new( &ring[next++] ) T( value );
      }

      // Ends the n elements at the front; false, changing nothing, when fewer are there.
      bool pop( std::size_t n = 1 ) {
        if( n > next - first ) {
          return false;
        }
        first += n;
        return true;
      }
      // The front (oldest) and back (newest) elements, or nullptr when there are none.
      T *front() const { return next != first ? &ring[first] : nullptr; }
      T *back() const { return next != first ? &ring[next - 1] : nullptr; }
      // Ends every element.
      void clear() { first = next; }

      // The element k places from the front.
      T &operator[]( std::size_t k ) const {
        helpers::check_index( k, next - first, "fifo_queue" );
        return ring[first + k];
      }

      private:
      T *slot() {
        if( next - first == ring.cap ) {
          helpers::ring_full( "fifo_queue", ring.cap );
        }
        return &ring[next++];
      }
    };

    // Contiguous blocks of elements, of any size, on a ring of cap elements, released oldest
    // first: a buffer for data that dies in the order it was made, such as the points a step
    // hands to the next ones. first is the position of the oldest element kept and next the
    // position after the newest block; both only grow, and position i is element i % cap. A
    // block that would cross the ring's end starts at the next lap instead, and the elements it
    // skips count as used until released, so a later block always has a higher position.
    //
    // try_push( n ) gives a block of n elements, or nullptr when they don't fit; the block then
    // starts at position next - n. release( p ) ends every element before position p (the start
    // of the oldest block still needed, or next for all of them). The elements start unset.
    template <class T> struct block_ring {
      static_assert(
        std::is_trivially_destructible<T>::value,
        "styx arenas never run destructors: T must be trivially destructible"
      );

      mem::arena_ref arena;
      T             *data;
      std::size_t    cap;    // elements
      std::size_t    first;  // the position of the oldest element kept
      std::size_t    next;   // the position after the newest block
      std::size_t    slot;   // next % cap, kept so a push needn't divide (cap at a lap's end)
      std::size_t    resets; // the arena's reset count when data was taken

      block_ring( mem::arena_ref a, std::size_t capacity )
      : arena( a ), data( nullptr ), cap( capacity ), first( 0 ), next( 0 ), slot( 0 ),
        resets( a.reset_count() ) {
        if( cap != 0 ) {
          data = static_cast<T *>( a.push_bytes(
            mem::helpers::element_bytes( cap, sizeof( T ), "block_ring" ), alignof( T )
          ) );
        }
      }
      block_ring( const block_ring & )            = delete;
      block_ring &operator=( const block_ring & ) = delete;
      block_ring( block_ring &&other ) noexcept
      : arena( other.arena ), data( other.data ), cap( other.cap ), first( other.first ),
        next( other.next ), slot( other.slot ), resets( other.resets ) {
        other.empty();
      }
      // The old elements stay in their arena until its reset.
      block_ring &operator=( block_ring &&other ) noexcept {
        if( this != &other ) {
          arena  = other.arena;
          data   = other.data;
          cap    = other.cap;
          first  = other.first;
          next   = other.next;
          slot   = other.slot;
          resets = other.resets;
          other.empty();
        }
        return *this;
      }

      // n contiguous elements after the newest block, or nullptr when they don't fit.
      T *try_push( std::size_t n ) {
        helpers::check_resets( arena, data, resets, "block_ring" );
        if( n > cap ) {
          return nullptr;
        }
        std::size_t at  = next;
        std::size_t off = slot;
        if( off + n > cap ) { // it would cross the ring's end: the next lap
          at += cap - off;
          off = 0;
        }
        if( first == next ) { // nothing kept: the skipped elements needn't count
          first = at;
        }
        if( at + n - first > cap ) {
          return nullptr;
        }
        next = at + n;
        slot = off + n;
        return data + off;
      }
      // The same, reporting a block that doesn't fit through STYX_MEM_FAIL, then abort.
      T *push( std::size_t n ) {
        T *b = try_push( n );
        if( b == nullptr ) {
          helpers::ring_full( "block_ring", cap );
        }
        return b;
      }

      // Ends every element before position p, which must lie between first and next.
      void release( std::size_t p ) {
        helpers::check_release( p, first, next );
        first = p;
      }
      // Ends every element.
      void clear() { first = next; }
      // Elements kept, counting the ones blocks skipped at a lap's end.
      std::size_t used() const { return next - first; }

      private:
      void empty() {
        data  = nullptr;
        cap   = 0;
        first = 0;
        next  = 0;
        slot  = 0;
      }
    };
  } // namespace col
} // namespace styx
