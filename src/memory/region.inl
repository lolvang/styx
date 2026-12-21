#pragma once
#include <cstdio>

namespace styx {
  namespace mem {
    namespace helpers {
      // Bytes from the region's start to its first arena slice: the header and max_arenas
      // states, rounded up to a page. 0 when max_arenas is too large for any address space.
      inline std::size_t region_head_bytes( std::uint32_t max_arenas ) {
        const std::size_t page = os::info().page_size;
        const std::size_t raw  = sizeof( region_header ) + alignof( arena_state ) +
                                 std::size_t( max_arenas ) * sizeof( arena_state );
        return round_up( raw, page );
      }

      inline arena_state *region_states( region_header *h ) {
        const std::uintptr_t after = reinterpret_cast<std::uintptr_t>( h + 1 );
        const std::uintptr_t mask  = std::uintptr_t( alignof( arena_state ) - 1 );
        return reinterpret_cast<arena_state *>( ( after + mask ) & ~mask );
      }

      // Reserves the region and commits its header and bookkeeping; the header filled in, no
      // arenas. Null when the OS refuses (the address in use or misaligned), unless `must`,
      // which reports through STYX_MEM_FAIL. Bad sizes always do.
      inline region_header *make_region(
        void *address, std::size_t bytes, std::uint32_t max_arenas, bool must
      ) {
        char              msg[192];
        const std::size_t head = region_head_bytes( max_arenas );
        if( bytes > SIZE_MAX / 2 || head >= bytes ) {
          std::snprintf(
            msg, sizeof msg,
            "styx: region: bad sizes: %zu bytes can't hold the header of %u arenas (%zu bytes) "
            "and any arena",
            bytes, unsigned( max_arenas ), head
          );
          fail( msg );
        }
        const std::size_t body = round_up( bytes, os::info().page_size );
        char             *base = static_cast<char *>( os::reserve_at( address, body ) );
        if( base != nullptr && !os::commit( base, head ) ) {
          os::release( base, body );
          base = nullptr;
        }
        if( base == nullptr ) {
          if( !must ) {
            return nullptr;
          }
          std::snprintf(
            msg, sizeof msg, "styx: region: the OS refused %zu bytes at %p", body, address
          );
          fail( msg );
        }
        region_header *h  = reinterpret_cast<region_header *>( base );
        h->magic          = region_magic;
        h->base           = base;
        h->bytes          = body;
        h->used           = head;
        h->arena_count    = 0;
        h->arena_capacity = max_arenas;
        for( std::uint32_t i = 0; i < region_root_count; ++i ) {
          h->roots[i] = nullptr;
        }
        arena_state *s = region_states( h );
        for( std::uint32_t i = 0; i < max_arenas; ++i ) {
          s[i] = empty_state();
        }
        return h;
      }

      // Gives a region's reservation back; its arenas leave their tracker first.
      inline void release_region( region_header *h ) {
        if( h == nullptr ) {
          return;
        }
        arena_state *s = region_states( h );
        for( std::uint32_t i = 0; i < h->arena_count; ++i ) {
          tracker_list::unlink( s[i] );
          unpoison( s[i].data, s[i].end );
        }
        os::release( h->base, h->bytes );
      }
    } // namespace helpers

    inline region::region(
      place_at at, std::size_t bytes, std::uint32_t max_arenas, memory_tracker *tracker
    )
    : h_( helpers::make_region( at.address, bytes, max_arenas, true ) ), tracker_( tracker ) {}

    inline region::region( region_header *h, memory_tracker *tracker )
    : h_( h ), tracker_( tracker ) {}

    inline placed_region region::try_place(
      place_at at, std::size_t bytes, std::uint32_t max_arenas, memory_tracker *tracker
    ) {
      region_header *h = helpers::make_region( at.address, bytes, max_arenas, false );
      return placed_region{ region( h, tracker ), h != nullptr };
    }

    inline region::~region() { helpers::release_region( h_ ); }

    // The arenas' bookkeeping is in the region, so a move hands over the pointer and nothing in
    // the region changes.
    inline region::region( region &&other ) noexcept : h_( other.h_ ), tracker_( other.tracker_ ) {
      other.h_ = nullptr;
    }
    inline region &region::operator=( region &&other ) noexcept {
      if( this != &other ) {
        helpers::release_region( h_ );
        h_       = other.h_;
        tracker_ = other.tracker_;
        other.h_ = nullptr;
      }
      return *this;
    }

    inline arena_state *region::states() const { return helpers::region_states( h_ ); }

    inline arena_state &region::state( std::uint32_t i, const char *what ) const {
      if( h_ == nullptr || i >= h_->arena_count ) {
        char msg[128];
        std::snprintf(
          msg, sizeof msg, "styx: region: %s: no arena %u (%u added)", what, unsigned( i ),
          unsigned( h_ == nullptr ? 0 : h_->arena_count )
        );
        helpers::fail( msg );
      }
      return states()[i];
    }

    inline arena_ref region::add_arena( std::size_t initial, std::size_t step, std::size_t cap ) {
      char msg[192];
      if( initial > cap || ( step == 0 && initial < cap ) || cap == 0 ) {
        std::snprintf(
          msg, sizeof msg,
          "styx: region: bad sizes: initial %zu, step %zu, cap %zu (need 0 < cap, initial <= "
          "cap, and step > 0 when initial < cap)",
          initial, step, cap
        );
        helpers::fail( msg );
      }
      if( h_ == nullptr || h_->arena_count == h_->arena_capacity || cap > space_left() ) {
        std::snprintf(
          msg, sizeof msg,
          "styx: region: no room for an arena of %zu bytes (%zu bytes and %u "
          "arenas left)",
          cap, space_left(), unsigned( arenas_left() )
        );
        helpers::fail( msg );
      }
      const std::size_t page  = os::info().page_size;
      const std::size_t slice = helpers::round_up( cap, page );
      std::size_t       first = helpers::round_up( initial, page );
      if( first > cap ) {
        first = cap; // the whole slice: commit it all, end == cap
      }
      char *data = h_->base + h_->used;
      if( first != 0 && !os::commit( data, helpers::round_up( first, page ) ) ) {
        std::snprintf(
          msg, sizeof msg, "styx: region: the OS refused to commit %zu bytes",
          helpers::round_up( first, page )
        );
        helpers::fail( msg );
      }
      helpers::poison_new( data, first );
      arena_state &s = states()[h_->arena_count];
      s              = helpers::empty_state();
      s.data         = data;
      s.end          = first;
      s.cap          = cap;
      s.step         = step > SIZE_MAX / 2 ? slice : helpers::round_up( step, page );
      s.initial      = first;
      s.reserved     = slice; // the grow limit; the region, not the arena, releases it
      s.data_align   = helpers::address_align( data );
      h_->used += slice;
      h_->arena_count += 1;
      helpers::tracker_list::link( s, tracker_ );
      return arena_ref( s );
    }

    template <class T>
    typed_arena_ref<T> region::add_typed_arena(
      std::size_t initial, std::size_t step, std::size_t cap
    ) {
      add_arena(
        helpers::element_bytes( initial, sizeof( T ), "region" ),
        helpers::element_bytes( step, sizeof( T ), "region" ),
        helpers::element_bytes( cap, sizeof( T ), "region" )
      );
      return typed_arena_ref<T>( states()[h_->arena_count - 1] );
    }

    template <class T> typed_arena_ref<T> region::typed_arena( std::uint32_t i ) {
      arena_state &s = state( i, "typed_arena" );
      if( s.pos % sizeof( T ) != 0 ) {
        char msg[128];
        std::snprintf(
          msg, sizeof msg,
          "styx: region: typed_arena: arena %u holds %zu bytes, not a whole number of %zu-byte "
          "elements",
          unsigned( i ), s.pos, sizeof( T )
        );
        helpers::fail( msg );
      }
      return typed_arena_ref<T>( s );
    }

    inline std::uint32_t region::arena_count() const { return h_ == nullptr ? 0 : h_->arena_count; }
    inline arena_ref region::arena( std::uint32_t i ) { return arena_ref( state( i, "arena" ) ); }
    inline void region::reset( std::uint32_t i ) { helpers::rewind_to( state( i, "reset" ), 0 ); }
    inline void region::reset_and_decommit( std::uint32_t i ) {
      helpers::reset_and_decommit( state( i, "reset_and_decommit" ) );
    }
    inline void region::reset_all() {
      for( std::uint32_t i = 0; i < arena_count(); ++i ) {
        helpers::rewind_to( states()[i], 0 );
      }
    }

    inline void region::set_root( std::uint32_t i, void *p ) {
      if( h_ == nullptr || i >= region_root_count ) {
        helpers::fail( "styx: region: set_root: no such root slot" );
      }
      h_->roots[i] = p;
    }
    inline void *region::root( std::uint32_t i ) const {
      if( h_ == nullptr || i >= region_root_count ) {
        helpers::fail( "styx: region: root: no such root slot" );
      }
      return h_->roots[i];
    }

    inline char       *region::base() const { return h_ == nullptr ? nullptr : h_->base; }
    inline std::size_t region::size() const { return h_ == nullptr ? 0 : h_->bytes; }
    inline std::size_t region::used() const { return h_ == nullptr ? 0 : h_->used; }
    inline std::size_t region::space_left() const {
      return h_ == nullptr ? 0 : h_->bytes - h_->used;
    }
    inline std::uint32_t region::arenas_left() const {
      return h_ == nullptr ? 0 : h_->arena_capacity - h_->arena_count;
    }

    inline void region::release() {
      helpers::release_region( h_ );
      h_ = nullptr;
    }

    inline bool region::dump( region_write_fn write, void *context, region_layout layout ) const {
      if( h_ == nullptr ) {
        helpers::fail( "styx: region: dump: the region is empty" );
      }
      region_dump_header d;
      d.magic          = region_dump_magic;
      d.format         = region_dump_format;
      d.pointer_bytes  = sizeof( void * );
      d.page_size      = os::info().page_size;
      d.styx_layout    = layout.styx;
      d.caller_layout  = layout.caller;
      d.base           = reinterpret_cast<std::uintptr_t>( h_->base );
      d.bytes          = h_->bytes;
      d.head_bytes     = helpers::region_head_bytes( h_->arena_capacity );
      d.arena_count    = h_->arena_count;
      d.arena_capacity = h_->arena_capacity;
      if( !write( context, &d, sizeof d ) || !write( context, h_->base, d.head_bytes ) ) {
        return false;
      }
      const arena_state *s = states();
      for( std::uint32_t i = 0; i < h_->arena_count; ++i ) {
        if( s[i].pos != 0 && !write( context, s[i].data, s[i].pos ) ) {
          return false;
        }
      }
      return true;
    }

    namespace helpers {
      // A dumped head as read back: does it describe the region `d` says it is? Checks the
      // header against the dump header and each arena's bookkeeping against the region's
      // bounds, so a damaged dump can't make the restore commit or read outside the region.
      inline bool region_head_sane( const region_header *h, const region_dump_header &d ) {
        const std::uintptr_t base = std::uintptr_t( d.base );
        if(
          h->magic != region_magic || reinterpret_cast<std::uintptr_t>( h->base ) != base ||
          h->bytes != d.bytes || h->arena_count != d.arena_count ||
          h->arena_capacity != d.arena_capacity || h->used < d.head_bytes || h->used > d.bytes
        ) {
          return false;
        }
        const std::size_t  page  = os::info().page_size;
        const arena_state *s     = region_states( const_cast<region_header *>( h ) );
        std::uintptr_t     slice = base + d.head_bytes; // where arena i's slice must start
        for( std::uint32_t i = 0; i < h->arena_count; ++i ) {
          const std::uintptr_t data = reinterpret_cast<std::uintptr_t>( s[i].data );
          if(
            data != slice || s[i].reserved != round_up( s[i].cap, page ) || s[i].cap == 0 ||
            s[i].pos > s[i].end || s[i].end > s[i].cap ||
            ( s[i].end != s[i].cap && s[i].end % page != 0 ) ||
            s[i].reserved > base + h->used - data
          ) {
            return false;
          }
          slice += s[i].reserved;
        }
        return slice == base + h->used;
      }
    } // namespace helpers

    // Gives back a reservation a failed restore made, and says why it failed.
    inline restored_region region::restore_failed(
      char *base, std::size_t bytes, region_restore_status why, region_layout dumped,
      memory_tracker *tracker
    ) {
      if( base != nullptr ) {
        os::release( base, bytes );
      }
      return restored_region{ region( nullptr, tracker ), why, dumped };
    }

    inline restored_region region::restore(
      region_read_fn read, void *context, region_layout layout, region_layout_check check,
      memory_tracker *tracker
    ) {
      region_dump_header d;
      region_layout      dumped = { 0, 0 };
      if( !read( context, &d, sizeof d ) ) {
        return restore_failed( nullptr, 0, region_read_failed, dumped, tracker );
      }
      if( d.magic != region_dump_magic || d.format != region_dump_format ) {
        return restore_failed( nullptr, 0, region_not_a_dump, dumped, tracker );
      }
      dumped = region_layout{ d.styx_layout, d.caller_layout };
      if( d.pointer_bytes != sizeof( void * ) || d.page_size != os::info().page_size ) {
        return restore_failed( nullptr, 0, region_other_machine, dumped, tracker );
      }
      if(
        check == region_check_layout &&
        ( d.styx_layout != layout.styx || d.caller_layout != layout.caller )
      ) {
        return restore_failed( nullptr, 0, region_layout_differs, dumped, tracker );
      }
      if(
        d.arena_count > d.arena_capacity || d.arena_capacity > ( 1u << 24 ) ||
        d.head_bytes != helpers::region_head_bytes( d.arena_capacity ) || d.head_bytes >= d.bytes ||
        d.bytes > SIZE_MAX / 2 || d.base == 0 || d.base % os::info().reserve_granularity != 0 ||
        d.bytes % os::info().page_size != 0
      ) {
        return restore_failed( nullptr, 0, region_corrupt, dumped, tracker );
      }
      const std::size_t bytes = std::size_t( d.bytes );
      char             *base =
        static_cast<char *>( os::reserve_at( reinterpret_cast<void *>( d.base ), bytes ) );
      if( base == nullptr ) {
        return restore_failed( nullptr, 0, region_address_in_use, dumped, tracker );
      }
      if( !os::commit( base, std::size_t( d.head_bytes ) ) ) {
        helpers::fail( "styx: region: restore: the OS refused to commit the region's head" );
      }
      if( !read( context, base, std::size_t( d.head_bytes ) ) ) {
        return restore_failed( base, bytes, region_read_failed, dumped, tracker );
      }
      region_header *h = reinterpret_cast<region_header *>( base );
      if( !helpers::region_head_sane( h, d ) ) {
        return restore_failed( base, bytes, region_corrupt, dumped, tracker );
      }
      const std::size_t page = os::info().page_size;
      arena_state      *s    = helpers::region_states( h );
      for( std::uint32_t i = 0; i < h->arena_count; ++i ) {
        s[i].link = arena_link{ nullptr, nullptr, nullptr };
        if( s[i].end != 0 && !os::commit( s[i].data, helpers::round_up( s[i].end, page ) ) ) {
          helpers::fail( "styx: region: restore: the OS refused to commit an arena" );
        }
        helpers::poison_new( s[i].data, s[i].end );
        if( s[i].pos != 0 && !read( context, s[i].data, s[i].pos ) ) {
          return restore_failed( base, bytes, region_read_failed, dumped, tracker );
        }
      }
      for( std::uint32_t i = 0; i < h->arena_count; ++i ) {
        helpers::tracker_list::link( s[i], tracker );
      }
      return restored_region{ region( h, tracker ), region_restored, dumped };
    }
  } // namespace mem
} // namespace styx
