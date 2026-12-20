#pragma once
#include <cstddef>
#include <cstdint>
#include <new>
#include <type_traits>

#include "arena.h"
#include "helpers/typed_arena_helpers.inl"

namespace styx {
  namespace mem {
    // Typed arenas: an array of one type T that grows at the end, shrinks there with pop and is
    // emptied all at once.
    // One class template per arena kind, plus typed_arena_ref<T> to pass to subfunctions. They
    // hold the same arena_state as the untyped arenas and share all their code: each member is
    // a one-line call to a function in helpers/ (namespace helpers, not part of the API) with
    // T's size and alignment.
    //
    // The data starts at a multiple of alignof( T ) and every push is a whole number of
    // elements, so element i is at data() + i with no padding, count() is pos / sizeof( T ), and
    // the elements form one array: data()[0 .. count()).
    //
    // Pushes construct the elements with placement new, so the objects formally exist. Nothing
    // ever runs a destructor: T must be trivially destructible, which every styx type is.
    //
    // Sizes and counts are in elements. The pushes are the same in every typed class:
    //   push()                 one element, default-initialised
    //   push( value )          one element, copied from value
    //   push_array( n )        n contiguous elements, default-initialised
    //   push_array( values, n )  n contiguous elements, copied from values[0 .. n)
    //   push_zeroed(), push_array_zeroed( n )   the bytes zeroed, then default-initialised
    // push… never returns null: a full arena is reported through STYX_MEM_FAIL, then abort.
    // try_push… returns nullptr instead.
    //
    // last() is the last element, or nullptr when there is none, and pop( n = 1 ) ends the last
    // n elements, or returns false and changes nothing when fewer are there. Read the element
    // through last() before popping it: a popped element is poisoned like reset memory.
    //
    //   while( const item *t = stack.last() ) {
    //     use( *t );
    //     stack.pop();
    //   }
    //
    // pop is a partial reset whose memory the next pushes reuse, as the untyped arenas' pop (see
    // arena_state): it keeps the memory, isn't counted as a reset and isn't thread safe. Every
    // class has both, typed_arena_ref too.

    // A non-owning handle to any typed arena of T, for subfunctions that push into an array the
    // caller owns: push and read, but no reset (the lifetime belongs to the owner, as with
    // arena_ref). It points at the state inside its arena object, so it must not be kept
    // across a move of the arena.
    template <class T> class typed_arena_ref {
      public:
      static_assert(
        std::is_trivially_destructible<T>::value,
        "styx arenas never run destructors: T must be trivially destructible"
      );

      explicit typed_arena_ref( arena_state &s ) : s_( &s ) {}

      T *push() { return helpers::typed_push<T>( *s_, "typed arena" ); }
      T *push( const T &value ) { return helpers::typed_push<T>( *s_, value, "typed arena" ); }
      T *push_array( std::size_t n ) {
        return helpers::typed_push_array<T>( *s_, n, "typed arena" );
      }
      T *try_push() { return helpers::typed_try_push<T>( *s_ ); }
      T *try_push( const T &value ) { return helpers::typed_try_push<T>( *s_, value ); }
      T *try_push_array( std::size_t n ) { return helpers::typed_try_push_array<T>( *s_, n ); }
      T *push_array( const T *values, std::size_t n ) {
        return helpers::typed_push_copies<T>( *s_, values, n, "typed arena" );
      }
      T *try_push_array( const T *values, std::size_t n ) {
        return helpers::typed_try_push_copies<T>( *s_, values, n );
      }
      T *push_zeroed() { return helpers::typed_push_zeroed<T>( *s_, "typed arena" ); }
      T *push_array_zeroed( std::size_t n ) {
        return helpers::typed_push_array_zeroed<T>( *s_, n, "typed arena" );
      }
      T *try_push_zeroed() { return helpers::typed_try_push_zeroed<T>( *s_ ); }
      T *try_push_array_zeroed( std::size_t n ) {
        return helpers::typed_try_push_array_zeroed<T>( *s_, n );
      }
      std::size_t count() const { return ( *s_ ).pos / sizeof( T ); }
      bool        pop( std::size_t n = 1 ) { return helpers::typed_pop( *s_, n, sizeof( T ) ); }
      T          *last() { return static_cast<T *>( helpers::typed_last( *s_, sizeof( T ) ) ); }
      const T    *last() const {
        return static_cast<const T *>( helpers::typed_last( *s_, sizeof( T ) ) );
      }
      // the most elements held at any time since creation
      std::size_t high_water() const { return helpers::high_water( *s_ ) / sizeof( T ); }
      std::size_t capacity() const { return ( *s_ ).cap / sizeof( T ); }
      T          *data() { return reinterpret_cast<T *>( ( *s_ ).data ); }
      const T    *data() const { return reinterpret_cast<const T *>( ( *s_ ).data ); }
      T          &operator[]( std::size_t i ) {
        helpers::check_index( *s_, i, sizeof( T ), "typed arena" );
        return data()[i];
      }
      const T &operator[]( std::size_t i ) const {
        helpers::check_index( *s_, i, sizeof( T ), "typed arena" );
        return data()[i];
      }
      T       *begin() { return data(); }
      T       *end() { return data() + count(); }
      const T *begin() const { return data(); }
      const T *end() const { return data() + count(); }

      private:
      arena_state *s_;
    };

    // An array of T over memory the caller owns: `count` elements at `memory`. It never frees
    // that memory and never grows.
    template <class T> class typed_buffer_arena {
      public:
      static_assert(
        std::is_trivially_destructible<T>::value,
        "styx arenas never run destructors: T must be trivially destructible"
      );

      typed_buffer_arena( T *memory, std::size_t count, memory_tracker *tracker = nullptr )
      : s_(
          helpers::make_buffer(
            memory, helpers::element_bytes( count, sizeof( T ), "typed_buffer_arena" )
          )
        ) {
        helpers::tracker_list::link( s_, tracker );
      }
      ~typed_buffer_arena() { helpers::release( s_ ); } // lets go of the buffer
      typed_buffer_arena( const typed_buffer_arena & )            = delete;
      typed_buffer_arena &operator=( const typed_buffer_arena & ) = delete;
      typed_buffer_arena( typed_buffer_arena &&other ) noexcept : s_( other.s_ ) {
        helpers::moved( s_, other.s_ );
      }
      typed_buffer_arena &operator=( typed_buffer_arena &&other ) noexcept {
        helpers::move_assign( s_, other.s_ ); // lets go of the old buffer
        return *this;
      }

      T *push() { return helpers::typed_push<T>( s_, "typed_buffer_arena" ); }
      T *push( const T &value ) {
        return helpers::typed_push<T>( s_, value, "typed_buffer_arena" );
      }
      T *push_array( std::size_t n ) {
        return helpers::typed_push_array<T>( s_, n, "typed_buffer_arena" );
      }
      T *try_push() { return helpers::typed_try_push<T>( s_ ); }
      T *try_push( const T &value ) { return helpers::typed_try_push<T>( s_, value ); }
      T *try_push_array( std::size_t n ) { return helpers::typed_try_push_array<T>( s_, n ); }
      T *push_array( const T *values, std::size_t n ) {
        return helpers::typed_push_copies<T>( s_, values, n, "typed_buffer_arena" );
      }
      T *try_push_array( const T *values, std::size_t n ) {
        return helpers::typed_try_push_copies<T>( s_, values, n );
      }
      T *push_zeroed() { return helpers::typed_push_zeroed<T>( s_, "typed_buffer_arena" ); }
      T *push_array_zeroed( std::size_t n ) {
        return helpers::typed_push_array_zeroed<T>( s_, n, "typed_buffer_arena" );
      }
      T *try_push_zeroed() { return helpers::typed_try_push_zeroed<T>( s_ ); }
      T *try_push_array_zeroed( std::size_t n ) {
        return helpers::typed_try_push_array_zeroed<T>( s_, n );
      }
      std::size_t count() const { return s_.pos / sizeof( T ); }
      // the most elements held at any time since creation
      std::size_t high_water() const { return helpers::high_water( s_ ) / sizeof( T ); }
      std::size_t capacity() const { return s_.cap / sizeof( T ); }
      T          *data() { return reinterpret_cast<T *>( s_.data ); }
      const T    *data() const { return reinterpret_cast<const T *>( s_.data ); }
      T          &operator[]( std::size_t i ) {
        helpers::check_index( s_, i, sizeof( T ), "typed_buffer_arena" );
        return data()[i];
      }
      const T &operator[]( std::size_t i ) const {
        helpers::check_index( s_, i, sizeof( T ), "typed_buffer_arena" );
        return data()[i];
      }
      T       *begin() { return data(); }
      T       *end() { return data() + count(); }
      const T *begin() const { return data(); }
      const T *end() const { return data() + count(); }
      void     reset() { helpers::rewind_to( s_, 0 ); } // ends the lifetime of every element; O(1)
      bool     pop( std::size_t n = 1 ) { return helpers::typed_pop( s_, n, sizeof( T ) ); }
      T       *last() { return static_cast<T *>( helpers::typed_last( s_, sizeof( T ) ) ); }
      const T *last() const {
        return static_cast<const T *>( helpers::typed_last( s_, sizeof( T ) ) );
      }
      void release() { helpers::release( s_ ); } // lets go of the buffer; then empty
           operator typed_arena_ref<T>() { return typed_arena_ref<T>( s_ ); }

      private:
      arena_state s_;
    };

    // An array of up to `count` T taken from the OS at creation (reserved and committed at
    // once) and given back by the destructor or release(). It never grows; capacity() is
    // exactly `count`. If the OS refuses, construction reports through STYX_MEM_FAIL and aborts.
    template <class T> class typed_fixed_arena {
      public:
      static_assert(
        std::is_trivially_destructible<T>::value,
        "styx arenas never run destructors: T must be trivially destructible"
      );

      explicit typed_fixed_arena( std::size_t count, memory_tracker *tracker = nullptr )
      : s_(
          helpers::make_fixed(
            helpers::element_bytes( count, sizeof( T ), "typed_fixed_arena" ), alignof( T ),
            "typed_fixed_arena"
          )
        ) {
        helpers::tracker_list::link( s_, tracker );
      }
      // At `at.address` (see place_at); an address in use is reported through STYX_MEM_FAIL,
      // then abort.
      typed_fixed_arena( place_at at, std::size_t count, memory_tracker *tracker = nullptr )
      : s_(
          helpers::make_fixed(
            helpers::element_bytes( count, sizeof( T ), "typed_fixed_arena" ), alignof( T ),
            "typed_fixed_arena", at.address
          )
        ) {
        helpers::tracker_list::link( s_, tracker );
      }
      ~typed_fixed_arena() { helpers::release( s_ ); }
      typed_fixed_arena( const typed_fixed_arena & )            = delete;
      typed_fixed_arena &operator=( const typed_fixed_arena & ) = delete;
      typed_fixed_arena( typed_fixed_arena &&other ) noexcept : s_( other.s_ ) {
        helpers::moved( s_, other.s_ );
      }
      typed_fixed_arena &operator=( typed_fixed_arena &&other ) noexcept {
        helpers::move_assign( s_, other.s_ ); // the old memory's lifetime ends here
        return *this;
      }

      T *push() { return helpers::typed_push<T>( s_, "typed_fixed_arena" ); }
      T *push( const T &value ) { return helpers::typed_push<T>( s_, value, "typed_fixed_arena" ); }
      T *push_array( std::size_t n ) {
        return helpers::typed_push_array<T>( s_, n, "typed_fixed_arena" );
      }
      T *try_push() { return helpers::typed_try_push<T>( s_ ); }
      T *try_push( const T &value ) { return helpers::typed_try_push<T>( s_, value ); }
      T *try_push_array( std::size_t n ) { return helpers::typed_try_push_array<T>( s_, n ); }
      T *push_array( const T *values, std::size_t n ) {
        return helpers::typed_push_copies<T>( s_, values, n, "typed_fixed_arena" );
      }
      T *try_push_array( const T *values, std::size_t n ) {
        return helpers::typed_try_push_copies<T>( s_, values, n );
      }
      T *push_zeroed() { return helpers::typed_push_zeroed<T>( s_, "typed_fixed_arena" ); }
      T *push_array_zeroed( std::size_t n ) {
        return helpers::typed_push_array_zeroed<T>( s_, n, "typed_fixed_arena" );
      }
      T *try_push_zeroed() { return helpers::typed_try_push_zeroed<T>( s_ ); }
      T *try_push_array_zeroed( std::size_t n ) {
        return helpers::typed_try_push_array_zeroed<T>( s_, n );
      }
      std::size_t count() const { return s_.pos / sizeof( T ); }
      // the most elements held at any time since creation
      std::size_t high_water() const { return helpers::high_water( s_ ) / sizeof( T ); }
      std::size_t capacity() const { return s_.cap / sizeof( T ); }
      T          *data() { return reinterpret_cast<T *>( s_.data ); }
      const T    *data() const { return reinterpret_cast<const T *>( s_.data ); }
      T          &operator[]( std::size_t i ) {
        helpers::check_index( s_, i, sizeof( T ), "typed_fixed_arena" );
        return data()[i];
      }
      const T &operator[]( std::size_t i ) const {
        helpers::check_index( s_, i, sizeof( T ), "typed_fixed_arena" );
        return data()[i];
      }
      T       *begin() { return data(); }
      T       *end() { return data() + count(); }
      const T *begin() const { return data(); }
      const T *end() const { return data() + count(); }
      void     reset() { helpers::rewind_to( s_, 0 ); } // ends the lifetime of every element; O(1)
      bool     pop( std::size_t n = 1 ) { return helpers::typed_pop( s_, n, sizeof( T ) ); }
      T       *last() { return static_cast<T *>( helpers::typed_last( s_, sizeof( T ) ) ); }
      const T *last() const {
        return static_cast<const T *>( helpers::typed_last( s_, sizeof( T ) ) );
      }
      void release() { helpers::release( s_ ); } // gives the memory back to the OS; then empty
           operator typed_arena_ref<T>() { return typed_arena_ref<T>( s_ ); }

      private:
      arena_state s_;
    };

    // An array of T over `cap` elements of reserved address space, committed as it fills:
    // `initial` elements at creation, then at least `step` elements at a time. As growing_arena,
    // with sizes in elements (in bytes they are rounded up to whole pages). The array never
    // moves, so pointers into it stay valid as it grows.
    template <class T> class typed_growing_arena {
      public:
      static_assert(
        std::is_trivially_destructible<T>::value,
        "styx arenas never run destructors: T must be trivially destructible"
      );

      typed_growing_arena(
        std::size_t initial, std::size_t step, std::size_t cap, memory_tracker *tracker = nullptr
      )
      : s_(
          helpers::make_growing(
            helpers::element_bytes( initial, sizeof( T ), "typed_growing_arena" ),
            helpers::element_bytes( step, sizeof( T ), "typed_growing_arena" ),
            helpers::element_bytes( cap, sizeof( T ), "typed_growing_arena" ), alignof( T ),
            "typed_growing_arena"
          )
        ) {
        helpers::tracker_list::link( s_, tracker );
      }
      // At `at.address` (see place_at); an address in use is reported through STYX_MEM_FAIL,
      // then abort.
      typed_growing_arena(
        place_at at, std::size_t initial, std::size_t step, std::size_t cap,
        memory_tracker *tracker = nullptr
      )
      : s_(
          helpers::make_growing(
            helpers::element_bytes( initial, sizeof( T ), "typed_growing_arena" ),
            helpers::element_bytes( step, sizeof( T ), "typed_growing_arena" ),
            helpers::element_bytes( cap, sizeof( T ), "typed_growing_arena" ), alignof( T ),
            "typed_growing_arena", at.address
          )
        ) {
        helpers::tracker_list::link( s_, tracker );
      }
      ~typed_growing_arena() { helpers::release( s_ ); }
      typed_growing_arena( const typed_growing_arena & )            = delete;
      typed_growing_arena &operator=( const typed_growing_arena & ) = delete;
      typed_growing_arena( typed_growing_arena &&other ) noexcept : s_( other.s_ ) {
        helpers::moved( s_, other.s_ );
      }
      typed_growing_arena &operator=( typed_growing_arena &&other ) noexcept {
        helpers::move_assign( s_, other.s_ ); // the old memory's lifetime ends here
        return *this;
      }

      T *push() { return helpers::typed_push<T>( s_, "typed_growing_arena" ); }
      T *push( const T &value ) {
        return helpers::typed_push<T>( s_, value, "typed_growing_arena" );
      }
      T *push_array( std::size_t n ) {
        return helpers::typed_push_array<T>( s_, n, "typed_growing_arena" );
      }
      T *try_push() { return helpers::typed_try_push<T>( s_ ); }
      T *try_push( const T &value ) { return helpers::typed_try_push<T>( s_, value ); }
      T *try_push_array( std::size_t n ) { return helpers::typed_try_push_array<T>( s_, n ); }
      T *push_array( const T *values, std::size_t n ) {
        return helpers::typed_push_copies<T>( s_, values, n, "typed_growing_arena" );
      }
      T *try_push_array( const T *values, std::size_t n ) {
        return helpers::typed_try_push_copies<T>( s_, values, n );
      }
      T *push_zeroed() { return helpers::typed_push_zeroed<T>( s_, "typed_growing_arena" ); }
      T *push_array_zeroed( std::size_t n ) {
        return helpers::typed_push_array_zeroed<T>( s_, n, "typed_growing_arena" );
      }
      T *try_push_zeroed() { return helpers::typed_try_push_zeroed<T>( s_ ); }
      T *try_push_array_zeroed( std::size_t n ) {
        return helpers::typed_try_push_array_zeroed<T>( s_, n );
      }
      std::size_t count() const { return s_.pos / sizeof( T ); }
      // the most elements held at any time since creation
      std::size_t high_water() const { return helpers::high_water( s_ ) / sizeof( T ); }
      std::size_t capacity() const { return s_.cap / sizeof( T ); }
      T          *data() { return reinterpret_cast<T *>( s_.data ); }
      const T    *data() const { return reinterpret_cast<const T *>( s_.data ); }
      T          &operator[]( std::size_t i ) {
        helpers::check_index( s_, i, sizeof( T ), "typed_growing_arena" );
        return data()[i];
      }
      const T &operator[]( std::size_t i ) const {
        helpers::check_index( s_, i, sizeof( T ), "typed_growing_arena" );
        return data()[i];
      }
      T          *begin() { return data(); }
      T          *end() { return data() + count(); }
      const T    *begin() const { return data(); }
      const T    *end() const { return data() + count(); }
      std::size_t committed() const { return s_.end / sizeof( T ); } // fit without a commit
      void        reset() { helpers::rewind_to( s_, 0 ); } // ends every element's lifetime; O(1)
      bool        pop( std::size_t n = 1 ) { return helpers::typed_pop( s_, n, sizeof( T ) ); }
      T          *last() { return static_cast<T *>( helpers::typed_last( s_, sizeof( T ) ) ); }
      const T    *last() const {
        return static_cast<const T *>( helpers::typed_last( s_, sizeof( T ) ) );
      }
      void reset_and_decommit() { helpers::reset_and_decommit( s_ ); } // and pages above initial
      void release() { helpers::release( s_ ); } // gives the memory back to the OS; then empty
           operator typed_arena_ref<T>() { return typed_arena_ref<T>( s_ ); }

      private:
      arena_state s_;
    };
  } // namespace mem
} // namespace styx
