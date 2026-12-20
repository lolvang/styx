// STYX_MEM_FAIL( msg ) reports an arena that can't give what was asked (a push on a full arena,
// an OS that refuses memory). By default it prints the message to stderr. Define it before
// including styx to report another way (a log, a breakpoint); it may return: the arena code
// aborts right after it, since it has no memory to hand out. A hook that throws or longjmps
// never comes back, so that works too.
#ifndef STYX_MEM_FAIL
#define STYX_MEM_FAIL( msg ) ::styx::mem::helpers::report( msg )
#endif

#include "helpers/arena_helpers.inl"
#include "helpers/typed_arena_helpers.inl"

namespace styx {
  namespace mem {
    // arena_ref

    inline void *arena_ref::push_bytes( std::size_t size, std::size_t align ) {
      return helpers::push( *s_, size, align, "arena" );
    }
    inline void *arena_ref::try_push_bytes( std::size_t size, std::size_t align ) {
      return helpers::try_push( *s_, size, align );
    }
    inline void *arena_ref::push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return helpers::zeroed( helpers::push( *s_, size, align, "arena" ), size );
    }
    inline void *arena_ref::try_push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return helpers::zeroed( helpers::try_push( *s_, size, align ), size );
    }
    template <class T> inline T *arena_ref::push() {
      return helpers::typed_push<T, false>( *s_, "arena" );
    }
    template <class T> inline T *arena_ref::push( const T &value ) {
      return helpers::typed_push<T, false>( *s_, value, "arena" );
    }
    template <class T> inline T *arena_ref::push_array( std::size_t n ) {
      return helpers::typed_push_array<T, false>( *s_, n, "arena" );
    }
    template <class T> inline T *arena_ref::push_array( const T *values, std::size_t n ) {
      return helpers::typed_push_copies<T, false>( *s_, values, n, "arena" );
    }
    template <class T> inline T *arena_ref::try_push() {
      return helpers::typed_try_push<T, false>( *s_ );
    }
    template <class T> inline T *arena_ref::try_push( const T &value ) {
      return helpers::typed_try_push<T, false>( *s_, value );
    }
    template <class T> inline T *arena_ref::try_push_array( std::size_t n ) {
      return helpers::typed_try_push_array<T, false>( *s_, n );
    }
    template <class T> inline T *arena_ref::try_push_array( const T *values, std::size_t n ) {
      return helpers::typed_try_push_copies<T, false>( *s_, values, n );
    }
    template <class T> inline T *arena_ref::push_zeroed() {
      return helpers::typed_push_zeroed<T, false>( *s_, "arena" );
    }
    template <class T> inline T *arena_ref::push_array_zeroed( std::size_t n ) {
      return helpers::typed_push_array_zeroed<T, false>( *s_, n, "arena" );
    }
    template <class T> inline T *arena_ref::try_push_zeroed() {
      return helpers::typed_try_push_zeroed<T, false>( *s_ );
    }
    template <class T> inline T *arena_ref::try_push_array_zeroed( std::size_t n ) {
      return helpers::typed_try_push_array_zeroed<T, false>( *s_, n );
    }
    inline bool arena_ref::resize_last( void *p, std::size_t old_size, std::size_t new_size ) {
      return helpers::resize_last( *s_, p, old_size, new_size );
    }
    inline std::size_t arena_ref::pos() const { return s_->pos; }
    inline std::size_t arena_ref::capacity() const { return s_->cap; }
    inline std::size_t arena_ref::high_water() const { return helpers::high_water( *s_ ); }
    inline std::size_t arena_ref::reset_count() const { return s_->resets; }
    inline bool arena_ref::same_arena( const arena_ref &other ) const { return s_ == other.s_; }
    inline bool arena_ref::pop( std::size_t bytes ) { return helpers::pop( *s_, bytes ); }

    // buffer_arena

    inline buffer_arena::buffer_arena( void *memory, std::size_t bytes, memory_tracker *tracker )
    : s_( helpers::make_buffer( memory, bytes ) ) {
      helpers::tracker_list::link( s_, tracker );
    }
    inline buffer_arena::~buffer_arena() { helpers::release( s_ ); }
    inline buffer_arena::buffer_arena( buffer_arena &&other ) noexcept : s_( other.s_ ) {
      helpers::moved( s_, other.s_ );
    }
    inline buffer_arena &buffer_arena::operator=( buffer_arena &&other ) noexcept {
      helpers::move_assign( s_, other.s_ ); // lets go of the old buffer
      return *this;
    }
    inline void *buffer_arena::push_bytes( std::size_t size, std::size_t align ) {
      return helpers::push( s_, size, align, "buffer_arena" );
    }
    inline void *buffer_arena::try_push_bytes( std::size_t size, std::size_t align ) {
      return helpers::try_push( s_, size, align );
    }
    inline void *buffer_arena::push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return helpers::zeroed( helpers::push( s_, size, align, "buffer_arena" ), size );
    }
    inline void *buffer_arena::try_push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return helpers::zeroed( helpers::try_push( s_, size, align ), size );
    }
    template <class T> inline T *buffer_arena::push() {
      return helpers::typed_push<T, false>( s_, "buffer_arena" );
    }
    template <class T> inline T *buffer_arena::push( const T &value ) {
      return helpers::typed_push<T, false>( s_, value, "buffer_arena" );
    }
    template <class T> inline T *buffer_arena::push_array( std::size_t n ) {
      return helpers::typed_push_array<T, false>( s_, n, "buffer_arena" );
    }
    template <class T> inline T *buffer_arena::push_array( const T *values, std::size_t n ) {
      return helpers::typed_push_copies<T, false>( s_, values, n, "buffer_arena" );
    }
    template <class T> inline T *buffer_arena::try_push() {
      return helpers::typed_try_push<T, false>( s_ );
    }
    template <class T> inline T *buffer_arena::try_push( const T &value ) {
      return helpers::typed_try_push<T, false>( s_, value );
    }
    template <class T> inline T *buffer_arena::try_push_array( std::size_t n ) {
      return helpers::typed_try_push_array<T, false>( s_, n );
    }
    template <class T> inline T *buffer_arena::try_push_array( const T *values, std::size_t n ) {
      return helpers::typed_try_push_copies<T, false>( s_, values, n );
    }
    template <class T> inline T *buffer_arena::push_zeroed() {
      return helpers::typed_push_zeroed<T, false>( s_, "buffer_arena" );
    }
    template <class T> inline T *buffer_arena::push_array_zeroed( std::size_t n ) {
      return helpers::typed_push_array_zeroed<T, false>( s_, n, "buffer_arena" );
    }
    template <class T> inline T *buffer_arena::try_push_zeroed() {
      return helpers::typed_try_push_zeroed<T, false>( s_ );
    }
    template <class T> inline T *buffer_arena::try_push_array_zeroed( std::size_t n ) {
      return helpers::typed_try_push_array_zeroed<T, false>( s_, n );
    }
    inline std::size_t buffer_arena::pos() const { return s_.pos; }
    inline std::size_t buffer_arena::capacity() const { return s_.cap; }
    inline std::size_t buffer_arena::high_water() const { return helpers::high_water( s_ ); }
    inline void        buffer_arena::reset() { helpers::rewind_to( s_, 0 ); }
    inline bool        buffer_arena::pop( std::size_t bytes ) { return helpers::pop( s_, bytes ); }
    inline void        buffer_arena::release() {
      helpers::release( s_ ); // reserved == 0: lets go of the buffer without freeing it
    }
    inline buffer_arena::operator arena_ref() { return arena_ref( s_ ); }

    // fixed_arena

    inline fixed_arena::fixed_arena( std::size_t bytes, memory_tracker *tracker )
    : s_( helpers::make_fixed( bytes, 1, "fixed_arena" ) ) {
      helpers::tracker_list::link( s_, tracker );
    }
    inline fixed_arena::fixed_arena( place_at at, std::size_t bytes, memory_tracker *tracker )
    : s_( helpers::make_fixed( bytes, 1, "fixed_arena", at.address ) ) {
      helpers::tracker_list::link( s_, tracker );
    }
    inline fixed_arena::fixed_arena( const arena_state &s, memory_tracker *tracker ) : s_( s ) {
      helpers::tracker_list::link( s_, tracker );
    }
    inline placed_fixed_arena fixed_arena::try_place(
      place_at at, std::size_t bytes, memory_tracker *tracker
    ) {
      const arena_state s      = helpers::make_fixed( bytes, 1, "fixed_arena", at.address, false );
      const bool        placed = s.data != nullptr || bytes == 0;
      return placed_fixed_arena{ fixed_arena( s, tracker ), placed };
    }
    inline fixed_arena::~fixed_arena() { helpers::release( s_ ); }
    inline fixed_arena::fixed_arena( fixed_arena &&other ) noexcept : s_( other.s_ ) {
      helpers::moved( s_, other.s_ );
    }
    inline fixed_arena &fixed_arena::operator=( fixed_arena &&other ) noexcept {
      helpers::move_assign( s_, other.s_ ); // the old memory's lifetime ends here
      return *this;
    }
    inline void *fixed_arena::push_bytes( std::size_t size, std::size_t align ) {
      return helpers::push( s_, size, align, "fixed_arena" );
    }
    inline void *fixed_arena::try_push_bytes( std::size_t size, std::size_t align ) {
      return helpers::try_push( s_, size, align );
    }
    inline void *fixed_arena::push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return helpers::zeroed( helpers::push( s_, size, align, "fixed_arena" ), size );
    }
    inline void *fixed_arena::try_push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return helpers::zeroed( helpers::try_push( s_, size, align ), size );
    }
    template <class T> inline T *fixed_arena::push() {
      return helpers::typed_push<T, false>( s_, "fixed_arena" );
    }
    template <class T> inline T *fixed_arena::push( const T &value ) {
      return helpers::typed_push<T, false>( s_, value, "fixed_arena" );
    }
    template <class T> inline T *fixed_arena::push_array( std::size_t n ) {
      return helpers::typed_push_array<T, false>( s_, n, "fixed_arena" );
    }
    template <class T> inline T *fixed_arena::push_array( const T *values, std::size_t n ) {
      return helpers::typed_push_copies<T, false>( s_, values, n, "fixed_arena" );
    }
    template <class T> inline T *fixed_arena::try_push() {
      return helpers::typed_try_push<T, false>( s_ );
    }
    template <class T> inline T *fixed_arena::try_push( const T &value ) {
      return helpers::typed_try_push<T, false>( s_, value );
    }
    template <class T> inline T *fixed_arena::try_push_array( std::size_t n ) {
      return helpers::typed_try_push_array<T, false>( s_, n );
    }
    template <class T> inline T *fixed_arena::try_push_array( const T *values, std::size_t n ) {
      return helpers::typed_try_push_copies<T, false>( s_, values, n );
    }
    template <class T> inline T *fixed_arena::push_zeroed() {
      return helpers::typed_push_zeroed<T, false>( s_, "fixed_arena" );
    }
    template <class T> inline T *fixed_arena::push_array_zeroed( std::size_t n ) {
      return helpers::typed_push_array_zeroed<T, false>( s_, n, "fixed_arena" );
    }
    template <class T> inline T *fixed_arena::try_push_zeroed() {
      return helpers::typed_try_push_zeroed<T, false>( s_ );
    }
    template <class T> inline T *fixed_arena::try_push_array_zeroed( std::size_t n ) {
      return helpers::typed_try_push_array_zeroed<T, false>( s_, n );
    }
    inline std::size_t  fixed_arena::pos() const { return s_.pos; }
    inline std::size_t  fixed_arena::capacity() const { return s_.cap; }
    inline std::size_t  fixed_arena::high_water() const { return helpers::high_water( s_ ); }
    inline void         fixed_arena::reset() { helpers::rewind_to( s_, 0 ); }
    inline bool         fixed_arena::pop( std::size_t bytes ) { return helpers::pop( s_, bytes ); }
    inline void         fixed_arena::release() { helpers::release( s_ ); }
    inline fixed_arena::operator arena_ref() { return arena_ref( s_ ); }

    // growing_arena

    inline growing_arena::growing_arena(
      std::size_t initial, std::size_t step, std::size_t cap, memory_tracker *tracker
    )
    : s_( helpers::make_growing( initial, step, cap, 1, "growing_arena" ) ) {
      helpers::tracker_list::link( s_, tracker );
    }
    inline growing_arena::growing_arena(
      place_at at, std::size_t initial, std::size_t step, std::size_t cap, memory_tracker *tracker
    )
    : s_( helpers::make_growing( initial, step, cap, 1, "growing_arena", at.address ) ) {
      helpers::tracker_list::link( s_, tracker );
    }
    inline growing_arena::growing_arena( const arena_state &s, memory_tracker *tracker ) : s_( s ) {
      helpers::tracker_list::link( s_, tracker );
    }
    inline placed_growing_arena growing_arena::try_place(
      place_at at, std::size_t initial, std::size_t step, std::size_t cap, memory_tracker *tracker
    ) {
      const arena_state s =
        helpers::make_growing( initial, step, cap, 1, "growing_arena", at.address, false );
      const bool placed = s.data != nullptr || cap == 0;
      return placed_growing_arena{ growing_arena( s, tracker ), placed };
    }
    inline growing_arena::~growing_arena() { helpers::release( s_ ); }
    inline growing_arena::growing_arena( growing_arena &&other ) noexcept : s_( other.s_ ) {
      helpers::moved( s_, other.s_ );
    }
    inline growing_arena &growing_arena::operator=( growing_arena &&other ) noexcept {
      helpers::move_assign( s_, other.s_ ); // the old memory's lifetime ends here
      return *this;
    }
    inline void *growing_arena::push_bytes( std::size_t size, std::size_t align ) {
      return helpers::push( s_, size, align, "growing_arena" );
    }
    inline void *growing_arena::try_push_bytes( std::size_t size, std::size_t align ) {
      return helpers::try_push( s_, size, align );
    }
    inline void *growing_arena::push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return helpers::zeroed( helpers::push( s_, size, align, "growing_arena" ), size );
    }
    inline void *growing_arena::try_push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return helpers::zeroed( helpers::try_push( s_, size, align ), size );
    }
    template <class T> inline T *growing_arena::push() {
      return helpers::typed_push<T, false>( s_, "growing_arena" );
    }
    template <class T> inline T *growing_arena::push( const T &value ) {
      return helpers::typed_push<T, false>( s_, value, "growing_arena" );
    }
    template <class T> inline T *growing_arena::push_array( std::size_t n ) {
      return helpers::typed_push_array<T, false>( s_, n, "growing_arena" );
    }
    template <class T> inline T *growing_arena::push_array( const T *values, std::size_t n ) {
      return helpers::typed_push_copies<T, false>( s_, values, n, "growing_arena" );
    }
    template <class T> inline T *growing_arena::try_push() {
      return helpers::typed_try_push<T, false>( s_ );
    }
    template <class T> inline T *growing_arena::try_push( const T &value ) {
      return helpers::typed_try_push<T, false>( s_, value );
    }
    template <class T> inline T *growing_arena::try_push_array( std::size_t n ) {
      return helpers::typed_try_push_array<T, false>( s_, n );
    }
    template <class T> inline T *growing_arena::try_push_array( const T *values, std::size_t n ) {
      return helpers::typed_try_push_copies<T, false>( s_, values, n );
    }
    template <class T> inline T *growing_arena::push_zeroed() {
      return helpers::typed_push_zeroed<T, false>( s_, "growing_arena" );
    }
    template <class T> inline T *growing_arena::push_array_zeroed( std::size_t n ) {
      return helpers::typed_push_array_zeroed<T, false>( s_, n, "growing_arena" );
    }
    template <class T> inline T *growing_arena::try_push_zeroed() {
      return helpers::typed_try_push_zeroed<T, false>( s_ );
    }
    template <class T> inline T *growing_arena::try_push_array_zeroed( std::size_t n ) {
      return helpers::typed_try_push_array_zeroed<T, false>( s_, n );
    }
    inline std::size_t growing_arena::pos() const { return s_.pos; }
    inline std::size_t growing_arena::capacity() const { return s_.cap; }
    inline std::size_t growing_arena::committed() const { return s_.end; }
    inline std::size_t growing_arena::high_water() const { return helpers::high_water( s_ ); }
    inline void        growing_arena::reset() { helpers::rewind_to( s_, 0 ); }
    inline bool        growing_arena::pop( std::size_t bytes ) { return helpers::pop( s_, bytes ); }
    inline void        growing_arena::reset_and_decommit() { helpers::reset_and_decommit( s_ ); }
    inline void        growing_arena::release() { helpers::release( s_ ); }
    inline growing_arena::operator arena_ref() { return arena_ref( s_ ); }
  } // namespace mem
} // namespace styx

#include "memory_tracker.inl"
