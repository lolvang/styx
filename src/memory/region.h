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

    struct placed_region;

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

      private:
      explicit region( region_header *h, memory_tracker *tracker );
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
  } // namespace mem
} // namespace styx

#include "region.inl"
