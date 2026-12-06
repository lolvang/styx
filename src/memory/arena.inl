#include <cstdio>
#include <cstdlib>
#include <cstring>

#if defined( _MSC_VER )
#define STYX_MEM_NOINLINE __declspec( noinline )
#else
#define STYX_MEM_NOINLINE __attribute__( ( noinline ) )
#endif

// STYX_MEM_FAIL( msg ) reports an arena that can't give what was asked (a push on a full arena,
// an OS that refuses memory). By default it prints the message to stderr. Define it before
// including styx to report another way (a log, a breakpoint); it may return: the arena code
// aborts right after it, since it has no memory to hand out. A hook that throws or longjmps
// never comes back, so that works too.
#ifndef STYX_MEM_FAIL
#define STYX_MEM_FAIL( msg ) ::styx::mem::detail::report( msg )
#endif

namespace styx {
  namespace mem {
    namespace detail {
      inline void report( const char *msg ) {
        std::fputs( msg, stderr );
        std::fputc( '\n', stderr );
        std::fflush( stderr );
      }

      // abort() without MSVC's debug-runtime dialog and crash report, as the alignment check's
      // align_fail does; the program ends with exit code 3 as on a plain abort().
      [[noreturn]] inline void abort_quietly() {
#if defined( _MSC_VER )
        _set_abort_behavior( 0, _WRITE_ABORT_MSG | _CALL_REPORTFAULT );
#endif
        std::abort();
      }

      // The state of an arena that owns nothing: a moved-from or released one. end == cap == 0,
      // so every push takes the slow path and finds it full.
      inline arena_state empty_state() { return arena_state{ nullptr, 0, 0, 0, 0, 0, 0 }; }

      // The position the next push aligned to `align` starts at. Aligns the real address, so
      // memory that doesn't start aligned (a buffer_arena's) still gives aligned pushes.
      inline std::size_t aligned_pos( const arena_state &s, std::size_t align ) {
        const std::uintptr_t base    = reinterpret_cast<std::uintptr_t>( s.data );
        const std::uintptr_t mask    = std::uintptr_t( align - 1 );
        const std::uintptr_t aligned = ( base + s.pos + mask ) & ~mask;
        return std::size_t( aligned - base );
      }

      // Where a push of `size` bytes aligned to `align` would start, if it fits in what is usable
      // now: true and `start` set, or false.
      inline bool fits(
        const arena_state &s, std::size_t size, std::size_t align, std::size_t &start
      ) {
        start = aligned_pos( s, align );
        return start <= s.end && size <= s.end - start;
      }

      inline std::size_t round_up( std::size_t n, std::size_t to ) {
        return ( n + to - 1 ) / to * to;
      }

      // Whether a push of `size` bytes aligned to `align` would fit below `cap` if the arena
      // grew all the way: true and `start` set, or false.
      inline bool fits_cap(
        const arena_state &s, std::size_t size, std::size_t align, std::size_t &start
      ) {
        start = aligned_pos( s, align );
        return start <= s.cap && size <= s.cap - start;
      }

      // Commits more of the reserve so that `end` reaches at least `needed`: a whole `step` at
      // least, or what the push needs if that is more, never past `cap`. `end` is a whole number
      // of pages until it reaches `cap`, so the commit starts on a page. False if the OS refuses.
      inline bool grow( arena_state &s, std::size_t needed ) {
        const std::size_t page = os::info().page_size;
        std::size_t       to   = s.end + s.step;
        if( to < needed ) {
          to = round_up( needed, page );
        }
        if( to > s.reserved ) {
          to = s.reserved;
        }
        if( !os::commit( s.data + s.end, to - s.end ) ) {
          return false;
        }
        s.end = to < s.cap ? to : s.cap;
        return true;
      }

      // The slow path: the push doesn't fit in what is usable now. An arena with end < cap
      // grows; the fixed kinds (end == cap) are full. nullptr when the push doesn't fit below
      // cap or the OS refuses the commit.
      STYX_MEM_NOINLINE inline void *push_slow(
        arena_state &s, std::size_t size, std::size_t align
      ) {
        std::size_t start;
        if( s.end == s.cap || !fits_cap( s, size, align, start ) || !grow( s, start + size ) ) {
          return nullptr;
        }
        s.pos = start + size;
        return s.data + start;
      }

      STYX_MEM_NOINLINE inline void push_fail(
        const arena_state &s, std::size_t size, std::size_t align, const char *kind
      ) {
        char        msg[256];
        std::size_t start;
        if( s.end < s.cap && fits_cap( s, size, align, start ) ) {
          std::snprintf(
            msg, sizeof msg,
            "styx: %s: the OS refused to commit memory for a push of %zu bytes (align %zu) at "
            "position %zu",
            kind, size, align, s.pos
          );
        } else {
          std::snprintf(
            msg, sizeof msg, "styx: %s full: push of %zu bytes (align %zu) at position %zu of %zu",
            kind, size, align, s.pos, s.cap
          );
        }
        STYX_MEM_FAIL( msg );
        abort_quietly();
      }

      // `size` bytes aligned to `align` (a power of two), or nullptr when the arena is full.
      inline void *try_push( arena_state &s, std::size_t size, std::size_t align ) {
        std::size_t start;
        if( fits( s, size, align, start ) ) {
          s.pos = start + size;
          return s.data + start;
        }
        return push_slow( s, size, align );
      }

      // As try_push, but never null: a full arena is reported through STYX_MEM_FAIL, then abort.
      inline void *push( arena_state &s, std::size_t size, std::size_t align, const char *kind ) {
        std::size_t start;
        if( fits( s, size, align, start ) ) {
          s.pos = start + size;
          return s.data + start;
        }
        void *p = push_slow( s, size, align );
        if( p == nullptr ) {
          push_fail( s, size, align, kind );
        }
        return p;
      }

      inline void *zeroed( void *p, std::size_t size ) {
        if( p != nullptr ) {
          std::memset( p, 0, size );
        }
        return p;
      }

      // Moves the position back to `pos`, ending the lifetime of everything above it. reset() is
      // rewind_to( s, 0 ); last-in-first-out marks, if ever added, would rewind to a saved pos.
      inline void rewind_to( arena_state &s, std::size_t pos ) { s.pos = pos; }

      // Gives an arena's OS memory back, if it owns any, and leaves the state empty.
      inline void release( arena_state &s ) {
        if( s.reserved != 0 ) {
          os::release( s.data, s.reserved );
        }
        s = empty_state();
      }
    } // namespace detail

    // arena_ref

    inline void *arena_ref::push_bytes( std::size_t size, std::size_t align ) {
      return detail::push( *s_, size, align, "arena" );
    }
    inline void *arena_ref::try_push_bytes( std::size_t size, std::size_t align ) {
      return detail::try_push( *s_, size, align );
    }
    inline void *arena_ref::push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return detail::zeroed( detail::push( *s_, size, align, "arena" ), size );
    }
    inline void *arena_ref::try_push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return detail::zeroed( detail::try_push( *s_, size, align ), size );
    }
    inline std::size_t arena_ref::pos() const { return s_->pos; }
    inline std::size_t arena_ref::capacity() const { return s_->cap; }

    // buffer_arena

    inline buffer_arena::buffer_arena( void *memory, std::size_t bytes )
    : s_{ static_cast<char *>( memory ), 0, bytes, bytes, 0, 0, 0 } {}
    inline buffer_arena::buffer_arena( buffer_arena &&other ) noexcept : s_( other.s_ ) {
      other.s_ = detail::empty_state();
    }
    inline buffer_arena &buffer_arena::operator=( buffer_arena &&other ) noexcept {
      if( this != &other ) {
        s_       = other.s_;
        other.s_ = detail::empty_state();
      }
      return *this;
    }
    inline void *buffer_arena::push_bytes( std::size_t size, std::size_t align ) {
      return detail::push( s_, size, align, "buffer_arena" );
    }
    inline void *buffer_arena::try_push_bytes( std::size_t size, std::size_t align ) {
      return detail::try_push( s_, size, align );
    }
    inline void *buffer_arena::push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return detail::zeroed( detail::push( s_, size, align, "buffer_arena" ), size );
    }
    inline void *buffer_arena::try_push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return detail::zeroed( detail::try_push( s_, size, align ), size );
    }
    inline std::size_t buffer_arena::pos() const { return s_.pos; }
    inline std::size_t buffer_arena::capacity() const { return s_.cap; }
    inline void        buffer_arena::reset() { detail::rewind_to( s_, 0 ); }
    inline void        buffer_arena::release() {
      detail::release( s_ ); // reserved == 0: lets go of the buffer without freeing it
    }
    inline buffer_arena::operator arena_ref() { return arena_ref( s_ ); }

    // fixed_arena

    inline fixed_arena::fixed_arena( std::size_t bytes ) : s_( detail::empty_state() ) {
      if( bytes == 0 ) {
        return;
      }
      const std::size_t page     = os::info().page_size;
      const std::size_t reserved = ( bytes + page - 1 ) / page * page;
      void             *p        = os::reserve( reserved );
      if( p != nullptr && !os::commit( p, reserved ) ) {
        os::release( p, reserved );
        p = nullptr;
      }
      if( p == nullptr ) {
        char msg[128];
        std::snprintf( msg, sizeof msg, "styx: fixed_arena: the OS refused %zu bytes", reserved );
        STYX_MEM_FAIL( msg );
        detail::abort_quietly();
      }
      s_ = arena_state{ static_cast<char *>( p ), 0, bytes, bytes, 0, 0, reserved };
    }
    inline fixed_arena::~fixed_arena() { detail::release( s_ ); }
    inline fixed_arena::fixed_arena( fixed_arena &&other ) noexcept : s_( other.s_ ) {
      other.s_ = detail::empty_state();
    }
    inline fixed_arena &fixed_arena::operator=( fixed_arena &&other ) noexcept {
      if( this != &other ) {
        detail::release( s_ ); // the old memory's lifetime ends here
        s_       = other.s_;
        other.s_ = detail::empty_state();
      }
      return *this;
    }
    inline void *fixed_arena::push_bytes( std::size_t size, std::size_t align ) {
      return detail::push( s_, size, align, "fixed_arena" );
    }
    inline void *fixed_arena::try_push_bytes( std::size_t size, std::size_t align ) {
      return detail::try_push( s_, size, align );
    }
    inline void *fixed_arena::push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return detail::zeroed( detail::push( s_, size, align, "fixed_arena" ), size );
    }
    inline void *fixed_arena::try_push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return detail::zeroed( detail::try_push( s_, size, align ), size );
    }
    inline std::size_t  fixed_arena::pos() const { return s_.pos; }
    inline std::size_t  fixed_arena::capacity() const { return s_.cap; }
    inline void         fixed_arena::reset() { detail::rewind_to( s_, 0 ); }
    inline void         fixed_arena::release() { detail::release( s_ ); }
    inline fixed_arena::operator arena_ref() { return arena_ref( s_ ); }

    // growing_arena

    inline growing_arena::growing_arena( std::size_t initial, std::size_t step, std::size_t cap )
    : s_( detail::empty_state() ) {
      char msg[160];
      if( initial > cap || ( step == 0 && initial < cap ) ) {
        std::snprintf(
          msg, sizeof msg,
          "styx: growing_arena: bad sizes: initial %zu, step %zu, cap %zu (need initial <= cap, "
          "and step > 0 when initial < cap)",
          initial, step, cap
        );
        STYX_MEM_FAIL( msg );
        detail::abort_quietly();
      }
      if( cap == 0 ) {
        return;
      }
      const std::size_t page     = os::info().page_size;
      const std::size_t reserved = detail::round_up( cap, page );
      std::size_t       first    = detail::round_up( initial, page );
      if( first > cap ) {
        first = cap; // the whole reserve: commit it all, end == cap
      }
      void *p = os::reserve( reserved );
      if( p != nullptr && first != 0 && !os::commit( p, detail::round_up( first, page ) ) ) {
        os::release( p, reserved );
        p = nullptr;
      }
      if( p == nullptr ) {
        std::snprintf(
          msg, sizeof msg, "styx: growing_arena: the OS refused %zu bytes (%zu reserved)",
          detail::round_up( first, page ), reserved
        );
        STYX_MEM_FAIL( msg );
        detail::abort_quietly();
      }
      s_ = arena_state{ static_cast<char *>( p ),       0,     first,   cap,
                        detail::round_up( step, page ), first, reserved };
    }
    inline growing_arena::~growing_arena() { detail::release( s_ ); }
    inline growing_arena::growing_arena( growing_arena &&other ) noexcept : s_( other.s_ ) {
      other.s_ = detail::empty_state();
    }
    inline growing_arena &growing_arena::operator=( growing_arena &&other ) noexcept {
      if( this != &other ) {
        detail::release( s_ ); // the old memory's lifetime ends here
        s_       = other.s_;
        other.s_ = detail::empty_state();
      }
      return *this;
    }
    inline void *growing_arena::push_bytes( std::size_t size, std::size_t align ) {
      return detail::push( s_, size, align, "growing_arena" );
    }
    inline void *growing_arena::try_push_bytes( std::size_t size, std::size_t align ) {
      return detail::try_push( s_, size, align );
    }
    inline void *growing_arena::push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return detail::zeroed( detail::push( s_, size, align, "growing_arena" ), size );
    }
    inline void *growing_arena::try_push_bytes_zeroed( std::size_t size, std::size_t align ) {
      return detail::zeroed( detail::try_push( s_, size, align ), size );
    }
    inline std::size_t growing_arena::pos() const { return s_.pos; }
    inline std::size_t growing_arena::capacity() const { return s_.cap; }
    inline std::size_t growing_arena::committed() const { return s_.end; }
    inline void        growing_arena::reset() { detail::rewind_to( s_, 0 ); }
    inline void        growing_arena::reset_and_decommit() {
      detail::rewind_to( s_, 0 );
      if( s_.end > s_.initial ) {
        // initial is a whole number of pages here (it is below end, so below cap), and the
        // committed pages run to end rounded up to a page.
        const std::size_t top = detail::round_up( s_.end, os::info().page_size );
        os::decommit( s_.data + s_.initial, top - s_.initial );
        s_.end = s_.initial;
      }
    }
    inline void           growing_arena::release() { detail::release( s_ ); }
    inline growing_arena::operator arena_ref() { return arena_ref( s_ ); }
  } // namespace mem
} // namespace styx

#undef STYX_MEM_NOINLINE
