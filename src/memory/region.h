#pragma once
#include <cstddef>
#include <cstdint>

#include "arena.h"
#include "typed_arena.h"

namespace styx {
  namespace mem {
    // A region: one reservation at a fixed address that holds a header, the bookkeeping of the
    // arenas inside it, and their memory. Each arena gets its own slice of the region's
    // address space, committed as it fills, like a growing arena. Code pushes into them through
    // arena references, as collections do.
    //
    // Because the arenas' bookkeeping lives in the region, not in an object the caller holds,
    // arena references to them stay valid when the region object moves, and everything a
    // collection points at (its data and its arena) is inside the region. A region whose data
    // points only into itself can therefore be dumped and restored at the same address by a
    // later run, every pointer valid. The header's root slots hold the caller's top-level
    // objects, so a restored run can find them.
    //
    // What may point out of a region: styx's own types store pointers only into the arena they
    // were built in (a hull's arrays, a collection's data), into the arena whose reference they
    // hold, or to something the caller gave them: a shape's hull, a text slice's characters.
    // So everything stays inside when the hulls, the texts and the arenas are the region's
    // own; a slice of a string literal or a shape over a hull elsewhere points out. The
    // tracker links of the region's arenas point out too, and a restore clears them.
    //
    // Layout, from the region's address:
    //
    //   region_header      the region's size, its arenas' count and the roots
    //   arena_state[n]     the bookkeeping of up to n arenas (max_arenas at creation)
    //   (to a page)
    //   arena slices       each arena's cap, rounded up to a page, in the order they were added
    //
    // The header and bookkeeping are committed at creation; each arena commits `initial` when
    // added and grows by `step`, as a growing arena does. Bad sizes, a region too small for its
    // header, and an arena that doesn't fit in the space or the slots left are reported
    // through STYX_MEM_FAIL, then abort; space_left() and arenas_left() say what still fits.
    constexpr std::uint32_t region_root_count = 8;

    struct region_header {
      std::uint64_t magic;          // region_magic, so a restore can tell a region from noise
      char         *base;           // the region's first byte: this header
      std::size_t   bytes;          // the reservation, from base
      std::size_t   used;           // bytes from base handed out so far (header and slices)
      std::uint32_t arena_count;    // arenas added
      std::uint32_t arena_capacity; // max_arenas
      void         *roots[region_root_count]; // the caller's top-level objects; null when unset
    };

    constexpr std::uint64_t region_magic = 0x6e6f69676572'7873ull; // "sxregion", little-endian

    // ---- Dumps ----
    //
    // A region is dumped through a write function and restored through a read function the
    // caller gives, each called with the caller's context pointer; styx does no file I/O. Each
    // returns false when it couldn't move all `bytes`.
    typedef bool ( *region_write_fn )( void *context, const void *data, std::size_t bytes );
    typedef bool ( *region_read_fn )( void *context, void *data, std::size_t bytes );

    // What a dump must match to be restored: styx's layout fingerprint, for the highest layer
    // whose types the region holds (mem::layout_fingerprint, col::layout_fingerprint or
    // geometric::layout_fingerprint), and the caller's own layout version, bumped whenever a
    // struct it stores in the region changes. Code changes that leave layouts alone keep dumps
    // loadable.
    struct region_layout {
      std::uint64_t styx;
      std::uint64_t caller;
    };

    enum region_restore_status : std::uint32_t {
      region_restored       = 0,
      region_read_failed    = 1, // the read function returned false
      region_not_a_dump     = 2, // no dump header, or a format this build doesn't read
      region_other_machine  = 3, // dumped with another pointer size or page size
      region_layout_differs = 4, // the layout fingerprint or version differs (and was checked)
      region_address_in_use = 5, // something in this process already holds the dump's range
      region_corrupt        = 6, // the header or the arenas' bookkeeping doesn't add up
    };

    enum region_layout_check : std::uint32_t {
      region_check_layout,      // refuse a dump whose layout differs
      region_skip_layout_check, // restore it anyway, at the caller's risk (0.6 of the plan)
    };

    // The start of a dump. The head of the region (its header and bookkeeping) follows, then
    // each arena's used bytes in order.
    struct region_dump_header {
      std::uint64_t magic;  // region_dump_magic
      std::uint32_t format; // region_dump_format
      std::uint32_t pointer_bytes;
      std::uint64_t page_size;
      std::uint64_t styx_layout;
      std::uint64_t caller_layout;
      std::uint64_t base;       // the region's address
      std::uint64_t bytes;      // its reservation
      std::uint64_t head_bytes; // header and bookkeeping, a whole number of pages
      std::uint32_t arena_count;
      std::uint32_t arena_capacity;
    };

    constexpr std::uint64_t region_dump_magic = 0x31706d75'64727873ull; // "sxrdump1", little-endian
    constexpr std::uint32_t region_dump_format = 1;

    // ---- Layout fingerprints ----
    //
    // A 64-bit hash of the sizes, alignments and member offsets of the types a layer can put in
    // a region, computed at compile time. Each layer's includes the layers below it, so a region
    // holding hulls passes geometric::layout_fingerprint(). The CPU level and options change it
    // only where they change a layout (a vec3's size, say).
    constexpr std::uint64_t layout_basis = 0xcbf29ce484222325ull;
    constexpr std::uint64_t layout_mix( std::uint64_t h, std::uint64_t v ) {
      for( int i = 0; i < 8; ++i ) {
        h ^= ( v >> ( 8 * i ) ) & 0xff;
        h *= 0x100000001b3ull;
      }
      return h;
    }
#define STYX_LAYOUT_TYPE( h, T ) \
  h = styx::mem::layout_mix( styx::mem::layout_mix( h, sizeof( T ) ), alignof( T ) )
#define STYX_LAYOUT_FIELD( h, T, f ) \
  h = styx::mem::layout_mix( styx::mem::layout_mix( h, offsetof( T, f ) ), sizeof( T::f ) )

    constexpr std::uint64_t layout_fingerprint() {
      std::uint64_t h = layout_basis;
      h               = layout_mix( h, sizeof( void * ) );
      h               = layout_mix( h, sizeof( std::size_t ) );
      STYX_LAYOUT_TYPE( h, arena_state );
      STYX_LAYOUT_FIELD( h, arena_state, data );
      STYX_LAYOUT_FIELD( h, arena_state, pos );
      STYX_LAYOUT_FIELD( h, arena_state, end );
      STYX_LAYOUT_FIELD( h, arena_state, cap );
      STYX_LAYOUT_FIELD( h, arena_state, step );
      STYX_LAYOUT_FIELD( h, arena_state, initial );
      STYX_LAYOUT_FIELD( h, arena_state, reserved );
      STYX_LAYOUT_FIELD( h, arena_state, lead );
      STYX_LAYOUT_FIELD( h, arena_state, data_align );
      STYX_LAYOUT_FIELD( h, arena_state, high );
      STYX_LAYOUT_FIELD( h, arena_state, resets );
      STYX_LAYOUT_FIELD( h, arena_state, link );
      STYX_LAYOUT_TYPE( h, arena_ref );
      STYX_LAYOUT_TYPE( h, region_header );
      STYX_LAYOUT_FIELD( h, region_header, magic );
      STYX_LAYOUT_FIELD( h, region_header, base );
      STYX_LAYOUT_FIELD( h, region_header, bytes );
      STYX_LAYOUT_FIELD( h, region_header, used );
      STYX_LAYOUT_FIELD( h, region_header, arena_count );
      STYX_LAYOUT_FIELD( h, region_header, arena_capacity );
      STYX_LAYOUT_FIELD( h, region_header, roots );
      return h;
    }

    struct placed_region;
    struct restored_region;

    class region {
      public:
      // A region of `bytes` at `at.address` (a multiple of os::info().reserve_granularity), with
      // room for the bookkeeping of `max_arenas` arenas. An address in use is reported through
      // STYX_MEM_FAIL, then abort; try_place reports it instead. Arenas added later are linked
      // to `tracker` if it isn't null.
      region(
        place_at at, std::size_t bytes, std::uint32_t max_arenas, memory_tracker *tracker = nullptr
      );
      // As the constructor, but an address the OS refuses returns an empty region and placed
      // false (bad sizes still abort).
      static placed_region try_place(
        place_at at, std::size_t bytes, std::uint32_t max_arenas, memory_tracker *tracker = nullptr
      );
      ~region();
      region( const region & )            = delete;
      region &operator=( const region & ) = delete;
      region( region &&other ) noexcept;
      region &operator=( region &&other ) noexcept;

      // Adds an arena with a slice of `cap` bytes (rounded up to a page), `initial` committed
      // now and at least `step` more at a time as it fills; the sizes mean what they mean for a
      // growing arena. The reference stays valid for the region's life, across moves.
      arena_ref add_arena( std::size_t initial, std::size_t step, std::size_t cap );

      // As add_arena, sized in elements of T, for an arena that holds one array of T: its
      // typed reference has count(), operator[] and data() as a typed growing arena has.
      template <class T>
      typed_arena_ref<T> add_typed_arena( std::size_t initial, std::size_t step, std::size_t cap );
      // The i-th arena added, typed. It must hold only T (its position a whole number of T),
      // as one added by add_typed_arena<T> does; anything else is reported through
      // STYX_MEM_FAIL.
      template <class T> typed_arena_ref<T> typed_arena( std::uint32_t i );

      std::uint32_t arena_count() const;
      arena_ref     arena( std::uint32_t i ); // the i-th arena added
      void          reset( std::uint32_t i ); // ends the lifetime of everything in arena i; O(1)
      void          reset_and_decommit( std::uint32_t i ); // and gives its pages above initial back
      void          reset_all();

      void  set_root( std::uint32_t i, void *p ); // i < region_root_count
      void *root( std::uint32_t i ) const;

      char         *base() const;       // the region's address; null when empty
      std::size_t   size() const;       // its reservation in bytes
      std::size_t   used() const;       // bytes handed out to the header and arenas
      std::size_t   space_left() const; // the largest cap add_arena can still take
      std::uint32_t arenas_left() const;

      void release(); // gives the whole reservation back now; every arena reference ends; empty

      // Writes the region through `write`: a region_dump_header with `layout`, the head, and
      // each arena's used bytes (not its free or uncommitted space). False when write fails.
      // Nothing may push into the region meanwhile.
      bool dump( region_write_fn write, void *context, region_layout layout ) const;
      // Rebuilds a dumped region at its address in this process, with every pointer in it valid
      // again (pointers into the region only, see above). The status says why it failed, and
      // then the region is empty and nothing is reserved. The arenas' tracker links are cleared,
      // then linked to `tracker` if it isn't null. Their reset counts and peaks are the dump's.
      static restored_region restore(
        region_read_fn read, void *context, region_layout layout,
        region_layout_check check = region_check_layout, memory_tracker *tracker = nullptr
      );

      private:
      explicit region( region_header *h, memory_tracker *tracker );
      static restored_region restore_failed(
        char *base, std::size_t bytes, region_restore_status why, region_layout dumped,
        memory_tracker *tracker
      );
      arena_state *states() const;
      arena_state &state( std::uint32_t i, const char *what ) const;

      region_header  *h_;
      memory_tracker *tracker_;
    };

    // region::try_place's result: the region, and whether it got its address (when not, the
    // region is empty and holds no memory).
    struct placed_region {
      region r;
      bool   placed;
    };

    // region::restore's result: the region (empty unless restored), why, and the layout the dump
    // was taken with (zero when the header couldn't be read).
    struct restored_region {
      region                r;
      region_restore_status status;
      region_layout         dumped;
    };
  } // namespace mem
} // namespace styx

#include "region.inl"
