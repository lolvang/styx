#pragma once
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>

#include "../../helpers/compiler.inl"

// The arenas' shared code (namespace styx::mem::helpers, not part of the API): the push, grow,
// reset and release logic over an arena_state, and the OS setup of each kind. The arena classes
// in arena.h are thin one-line calls into these. Code outside styx::mem calls them at its own
// risk: they may change without notice.

// STYX_MEM_POISON (opt-in, any build): keep the memory at and above an arena's position from
// being used by mistake. Built with AddressSanitizer, the arenas poison [pos, end): pushes
// unpoison what they hand out, a reset or rewind poisons what it frees, a grow poisons the new
// pages, and any access above the position is reported with its stack. Without ASan, a reset or
// rewind fills what it frees with 0xDD, so a stale read shows obvious garbage. Without
// STYX_MEM_POISON the hooks below are empty and a reset is one store.
// STYX_MEM_ASAN is set here (not by the user) when both are on.
#if defined( STYX_MEM_POISON ) && !defined( STYX_MEM_ASAN )
#if defined( __SANITIZE_ADDRESS__ )
#define STYX_MEM_ASAN 1
#elif defined( __has_feature )
#if __has_feature( address_sanitizer )
#define STYX_MEM_ASAN 1
#endif
#endif
#endif
#if defined( STYX_MEM_ASAN )
#include <sanitizer/asan_interface.h>
#endif
#if defined( _MSC_VER ) && !defined( __clang__ )
#include <intrin.h> // __iso_volatile_load64 / store64
#endif

namespace styx {
  namespace mem {
    namespace helpers {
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

      // The fields a memory_tracker polls (pos, end, high) are written with a relaxed atomic
      // store and read by the tracker with a relaxed atomic load, through compiler intrinsics
      // (no <atomic>: the state stays a plain copyable struct). On x86-64 and ARM64 both are
      // plain moves; they only make a read from another thread well-defined.
      static_assert( sizeof( std::size_t ) == 8, "the relaxed stores are 64-bit" );
      inline void store_relaxed( std::size_t &field, std::size_t value ) {
#if defined( _MSC_VER ) && !defined( __clang__ )
        __iso_volatile_store64(
          reinterpret_cast<volatile long long *>( &field ), static_cast<long long>( value )
        );
#else
        __atomic_store_n( &field, value, __ATOMIC_RELAXED );
#endif
      }
      inline std::size_t load_relaxed( const std::size_t &field ) {
#if defined( _MSC_VER ) && !defined( __clang__ )
        return static_cast<std::size_t>(
          __iso_volatile_load64( reinterpret_cast<const volatile long long *>( &field ) )
        );
#else
        return __atomic_load_n( &field, __ATOMIC_RELAXED );
#endif
      }

      // The most bytes the arena has held: high keeps the peaks of earlier fills (rewind_to
      // records them), pos is the current one.
      inline std::size_t high_water( const arena_state &s ) {
        return s.pos > s.high ? s.pos : s.high;
      }

      // The byte a reset fills freed memory with under STYX_MEM_POISON without ASan.
      constexpr unsigned char poison_fill = 0xDD;

      // The poison hooks (see STYX_MEM_POISON above); empty without it.

      // [p, p + n) is no longer in use: poisoned under ASan, filled with poison_fill without.
      inline void poison_freed( char *p, std::size_t n ) {
#if defined( STYX_MEM_ASAN )
        ASAN_POISON_MEMORY_REGION( p, n );
#elif defined( STYX_MEM_POISON )
        std::memset( p, poison_fill, n );
#else
        (void)p;
        (void)n;
#endif
      }

      // [p, p + n) is new, not yet pushed memory: poisoned under ASan (it is fresh, so nothing
      // to fill without).
      inline void poison_new( char *p, std::size_t n ) {
#if defined( STYX_MEM_ASAN )
        ASAN_POISON_MEMORY_REGION( p, n );
#else
        (void)p;
        (void)n;
#endif
      }

      // [p, p + n) is handed out by a push, or given back to its owner (a released buffer, OS
      // memory about to be released): unpoisoned under ASan.
      inline void unpoison( char *p, std::size_t n ) {
#if defined( STYX_MEM_ASAN )
        ASAN_UNPOISON_MEMORY_REGION( p, n );
#else
        (void)p;
        (void)n;
#endif
      }

      // The state of an arena that owns nothing: a moved-from or released one. end == cap == 0,
      // so every push takes the slow path and finds it full. The make_ functions start from it
      // and set the fields they need.
      inline arena_state empty_state() {
        return arena_state{}; // every field zero or null
      }

      // A memory_tracker's list of arenas (memory_tracker.h), run through the arenas' own states:
      // the arena classes call these from their constructors, moves, release and destructor,
      // the tracker from its destructor. All on the tracker's thread.
      struct tracker_list {
        // Puts s at the head of t's list; nothing when t is null.
        static void link( arena_state &s, memory_tracker *t ) {
          if( t == nullptr ) {
            return;
          }
          s.link = arena_link{ t, nullptr, t->head_ };
          if( t->head_ != nullptr ) {
            t->head_->link.prev = &s;
          }
          t->head_ = &s;
        }
        // Takes s out of its tracker's list, if it is in one.
        static void unlink( arena_state &s ) {
          memory_tracker *t = s.link.tracker;
          if( t == nullptr ) {
            return;
          }
          if( s.link.prev != nullptr ) {
            s.link.prev->link.next = s.link.next;
          } else {
            t->head_ = s.link.next;
          }
          if( s.link.next != nullptr ) {
            s.link.next->link.prev = s.link.prev;
          }
          s.link = arena_link{ nullptr, nullptr, nullptr };
        }
        // s is a copy of a tracked state at a new address (a move): its neighbours, or the
        // tracker's head, now point at s instead of the old address.
        static void moved_to( arena_state &s ) {
          memory_tracker *t = s.link.tracker;
          if( t == nullptr ) {
            return;
          }
          if( s.link.prev != nullptr ) {
            s.link.prev->link.next = &s;
          } else {
            t->head_ = &s;
          }
          if( s.link.next != nullptr ) {
            s.link.next->link.prev = &s;
          }
        }
        // t has taken over another tracker's list (a move): every arena in it now points at t.
        static void adopt( memory_tracker &t ) {
          for( arena_state *s = t.head_; s != nullptr; s = s->link.next ) {
            s->link.tracker = &t;
          }
        }
        // Every arena in t's list leaves it (t is being destroyed, or move-assigned to).
        static void clear( memory_tracker &t ) {
          arena_state *s = t.head_;
          while( s != nullptr ) {
            arena_state *next = s->link.next;
            s->link           = arena_link{ nullptr, nullptr, nullptr };
            s                 = next;
          }
          t.head_ = nullptr;
        }
      };

      // A move constructor's body: `to` was copied from `from`; it takes from's place in its
      // tracker's list, and from is left empty.
      inline void moved( arena_state &to, arena_state &from ) {
        tracker_list::moved_to( to );
        from = empty_state();
      }

      inline void release( arena_state &s );

      // A move assignment: the old state of `to` ends (released, and out of its tracker), then
      // `to` takes `from`'s state and its place in its tracker's list.
      inline void move_assign( arena_state &to, arena_state &from ) {
        if( &to == &from ) {
          return;
        }
        release( to );
        to = from;
        moved( to, from );
      }

      // The position the next push aligned to `align` starts at. Aligns the real address, so
      // memory that doesn't start aligned (a buffer_arena's) still gives aligned pushes.
      // The largest power of two p is a multiple of (0 for nullptr): an arena's data_align.
      inline std::size_t address_align( const void *p ) {
        const std::uintptr_t a = reinterpret_cast<std::uintptr_t>( p );
        return std::size_t( a & ( ~a + 1 ) );
      }

      // The first position at or after pos whose address is a multiple of `align`. When the
      // data is aligned at least as much (the usual case: OS arenas start on a page), aligning
      // pos is enough; only a larger alignment needs the data's address. Keeping the address
      // out of the usual case takes two operations off the chain from one push's pos to the
      // next (explorations/arena_push).
      STYX_NOINLINE inline std::size_t aligned_pos_by_address(
        const arena_state &s, std::size_t align
      ) {
        const std::uintptr_t base    = reinterpret_cast<std::uintptr_t>( s.data );
        const std::uintptr_t mask    = std::uintptr_t( align - 1 );
        const std::uintptr_t aligned = ( base + s.pos + mask ) & ~mask;
        return std::size_t( aligned - base );
      }
      inline std::size_t aligned_pos( const arena_state &s, std::size_t align ) {
        if( !STYX_LIKELY( align <= s.data_align ) ) {
          return aligned_pos_by_address( s, align ); // rare: kept out of the push's code
        }
        const std::size_t mask = align - 1;
        return ( s.pos + mask ) & ~mask;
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
        const std::size_t old_end = s.end;
        store_relaxed( s.end, to < s.cap ? to : s.cap );
        poison_new( s.data + old_end, s.end - old_end );
        return true;
      }

      // The slow path: the push doesn't fit in what is usable now. An arena with end < cap
      // grows; the fixed kinds (end == cap) are full. nullptr when the push doesn't fit below
      // cap or the OS refuses the commit.
      STYX_NOINLINE inline void *push_slow( arena_state &s, std::size_t size, std::size_t align ) {
        std::size_t start;
        if( s.end == s.cap || !fits_cap( s, size, align, start ) || !grow( s, start + size ) ) {
          return nullptr;
        }
        store_relaxed( s.pos, start + size );
        unpoison( s.data + start, size );
        return s.data + start;
      }

      [[noreturn]] STYX_NOINLINE inline void push_fail(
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
        if( STYX_LIKELY( fits( s, size, align, start ) ) ) {
          store_relaxed( s.pos, start + size );
          unpoison( s.data + start, size );
          return s.data + start;
        }
        return push_slow( s, size, align );
      }

      // As try_push, but never null: a full arena is reported through STYX_MEM_FAIL, then abort.
      inline void *push( arena_state &s, std::size_t size, std::size_t align, const char *kind ) {
        std::size_t start;
        if( STYX_LIKELY( fits( s, size, align, start ) ) ) {
          store_relaxed( s.pos, start + size );
          unpoison( s.data + start, size );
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

      // Moves the position down to `pos` (at or below it), freeing what was above, without
      // counting a reset: rewind_to and resize_last share it.
      inline void lower_pos( arena_state &s, std::size_t pos ) {
        if( pos < s.pos ) {
          poison_freed( s.data + pos, s.pos - pos );
        }
        if( s.pos > s.high ) {
          store_relaxed( s.high, s.pos ); // the fill being rewound may be the peak
        }
        store_relaxed( s.pos, pos );
      }

      // Moves the position back to `pos`, ending the lifetime of everything above it, and counts
      // a reset. reset() is rewind_to( s, 0 ); last-in-first-out marks, if ever added, would
      // rewind to a saved pos.
      inline void rewind_to( arena_state &s, std::size_t pos ) {
        lower_pos( s, pos );
        ++s.resets;
      }

      // Resizes the block at p, `old_size` bytes, to `new_size` in place when it ends at the
      // position and the new size fits below cap, committing more on a growing arena. True when
      // it did; false leaves the arena as it was. The block's end is compared as an address,
      // so a p from another arena is simply not the last block.
      inline bool resize_last(
        arena_state &s, void *p, std::size_t old_size, std::size_t new_size
      ) {
        const std::uintptr_t block = reinterpret_cast<std::uintptr_t>( p );
        if(
          s.data == nullptr || old_size > s.pos ||
          block + old_size != reinterpret_cast<std::uintptr_t>( s.data ) + s.pos
        ) {
          return false;
        }
        const std::size_t start = s.pos - old_size;
        if( new_size <= old_size ) {
          lower_pos( s, start + new_size );
          return true;
        }
        if( new_size > s.end - start ) {
          if( s.end == s.cap || new_size > s.cap - start || !grow( s, start + new_size ) ) {
            return false;
          }
        }
        unpoison( s.data + s.pos, new_size - old_size );
        store_relaxed( s.pos, start + new_size );
        return true;
      }

      // Gives an arena's OS memory back, if it owns any, and leaves the state empty. A buffer goes
      // back to its owner unpoisoned. The reset count goes on, so a collection made before the
      // release sees it changed.
      inline void release( arena_state &s ) {
        tracker_list::unlink( s );
        unpoison( s.data, s.end );
        if( s.reserved != 0 ) {
          os::release( s.data - s.lead, s.reserved );
        }
        const std::size_t resets = s.resets + 1;
        s                        = empty_state();
        s.resets                 = resets;
      }

      [[noreturn]] inline void fail( const char *msg ) {
        STYX_MEM_FAIL( msg );
        abort_quietly();
      }

      // Moves the position down by `bytes`, ending the lifetime of the last pushes, and keeps the
      // memory for the pushes that follow; false, changing nothing, when fewer bytes are in use.
      // Not counted as a reset: collections made earlier keep passing the STYX_MEM_CHECK reset
      // check, so one whose memory was popped isn't caught.
      inline bool pop( arena_state &s, std::size_t bytes ) {
        if( bytes > s.pos ) {
          return false;
        }
        lower_pos( s, s.pos - bytes );
        return true;
      }

      // Reserves address space for `bytes` (a whole number of pages) of data starting at a
      // multiple of `align`. A reservation starts on the reserve granularity (64 KiB on Windows,
      // a page elsewhere); a larger alignment reserves `align` more and starts the data inside,
      // `lead` bytes in. Returns the data, or nullptr if the OS refuses.
      inline char *reserve_aligned(
        std::size_t bytes, std::size_t align, std::size_t &reserved, std::size_t &lead,
        void *address
      ) {
        if( address != nullptr ) {
          // Exactly there, data at the reservation's start, or nothing (os::reserve_at refuses
          // an address that isn't a multiple of the reserve granularity).
          if( reinterpret_cast<std::uintptr_t>( address ) % align != 0 ) {
            return nullptr;
          }
          reserved = bytes;
          lead     = 0;
          return static_cast<char *>( os::reserve_at( address, bytes ) );
        }
        const std::size_t granularity = os::info().reserve_granularity;
        const std::size_t extra       = align > granularity ? align : 0;
        if( bytes > SIZE_MAX / 2 - extra ) {
          return nullptr; // no address space is that large
        }
        reserved   = bytes + extra;
        char *base = static_cast<char *>( os::reserve( reserved ) );
        if( base == nullptr ) {
          return nullptr;
        }
        const std::uintptr_t mask = std::uintptr_t( align - 1 );
        char                *data =
          reinterpret_cast<char *>( ( reinterpret_cast<std::uintptr_t>( base ) + mask ) & ~mask );
        lead = std::size_t( data - base );
        return data;
      }

      // The state of an arena over `bytes` of memory the caller owns; all of it usable at once.
      inline arena_state make_buffer( void *memory, std::size_t bytes ) {
        poison_new( static_cast<char *>( memory ), bytes );
        arena_state s = empty_state();
        s.data        = static_cast<char *>( memory );
        s.end         = bytes;
        s.cap         = bytes;
        s.data_align  = address_align( memory );
        return s;
      }

      // Rewinds to 0 and gives the committed pages above `initial` back to the OS. `initial` is
      // a whole number of pages here (it is below end, so below cap), and the committed pages
      // run to end rounded up to a page.
      inline void reset_and_decommit( arena_state &s ) {
        rewind_to( s, 0 );
        if( s.end > s.initial ) {
          const std::size_t top = round_up( s.end, os::info().page_size );
          os::decommit( s.data + s.initial, top - s.initial );
          store_relaxed( s.end, s.initial );
        }
      }

      // The state of a fixed arena of `bytes`, its data aligned to `align`: reserved and
      // committed at once, at `address` if it isn't null (see place_at). An OS refusal goes
      // through STYX_MEM_FAIL, then abort; unless `must` is false, which returns an empty state
      // instead (data null), for try_place.
      inline arena_state make_fixed(
        std::size_t bytes, std::size_t align, const char *kind, void *address = nullptr,
        bool must = true
      ) {
        if( bytes == 0 ) {
          return empty_state();
        }
        const std::size_t page     = os::info().page_size;
        const std::size_t body     = bytes > SIZE_MAX / 2 ? bytes : round_up( bytes, page );
        std::size_t       reserved = 0, lead = 0;
        char             *data = reserve_aligned( body, align, reserved, lead, address );
        if( data != nullptr && !os::commit( data, body ) ) {
          os::release( data - lead, reserved );
          data = nullptr;
        }
        if( data == nullptr ) {
          if( !must ) {
            return empty_state();
          }
          char msg[192];
          if( address != nullptr ) {
            std::snprintf(
              msg, sizeof msg, "styx: %s: the OS refused %zu bytes at %p", kind, body, address
            );
          } else {
            std::snprintf( msg, sizeof msg, "styx: %s: the OS refused %zu bytes", kind, body );
          }
          fail( msg );
        }
        poison_new( data, bytes );
        arena_state s = empty_state();
        s.data        = data;
        s.end         = bytes;
        s.cap         = bytes;
        s.reserved    = reserved;
        s.lead        = lead;
        s.data_align  = address_align( data );
        return s;
      }

      // The state of a growing arena, its data aligned to `align`: `cap` bytes reserved,
      // `initial` committed, at `address` if it isn't null (see place_at). Bad sizes or an OS
      // refusal go through STYX_MEM_FAIL, then abort; unless `must` is false, when an OS
      // refusal returns an empty state instead (data null), for try_place.
      inline arena_state make_growing(
        std::size_t initial, std::size_t step, std::size_t cap, std::size_t align, const char *kind,
        void *address = nullptr, bool must = true
      ) {
        char msg[192];
        if( initial > cap || ( step == 0 && initial < cap ) ) {
          std::snprintf(
            msg, sizeof msg,
            "styx: %s: bad sizes: initial %zu, step %zu, cap %zu (need initial <= cap, and step "
            "> 0 when initial < cap)",
            kind, initial, step, cap
          );
          fail( msg );
        }
        if( cap == 0 ) {
          return empty_state();
        }
        const std::size_t page  = os::info().page_size;
        const std::size_t body  = cap > SIZE_MAX / 2 ? cap : round_up( cap, page );
        std::size_t       first = round_up( initial, page );
        if( first > cap ) {
          first = cap; // the whole reserve: commit it all, end == cap
        }
        std::size_t reserved = 0, lead = 0;
        char       *data = reserve_aligned( body, align, reserved, lead, address );
        if( data != nullptr && first != 0 && !os::commit( data, round_up( first, page ) ) ) {
          os::release( data - lead, reserved );
          data = nullptr;
        }
        if( data == nullptr ) {
          if( !must ) {
            return empty_state();
          }
          if( address != nullptr ) {
            std::snprintf(
              msg, sizeof msg, "styx: %s: the OS refused %zu bytes (%zu reserved) at %p", kind,
              round_up( first, page ), body, address
            );
          } else {
            std::snprintf(
              msg, sizeof msg, "styx: %s: the OS refused %zu bytes (%zu reserved)", kind,
              round_up( first, page ), body
            );
          }
          fail( msg );
        }
        const std::size_t grow_by = step > SIZE_MAX / 2 ? body : round_up( step, page );
        poison_new( data, first );
        arena_state s = empty_state();
        s.data        = data;
        s.end         = first;
        s.cap         = cap;
        s.step        = grow_by;
        s.initial     = first;
        s.reserved    = reserved;
        s.lead        = lead;
        s.data_align  = address_align( data );
        return s;
      }
    } // namespace helpers
  } // namespace mem
} // namespace styx
