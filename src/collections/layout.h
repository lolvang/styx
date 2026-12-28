#pragma once
#include <cstddef>
#include <cstdint>

#include "../memory/region.h"
#include "array.h"
#include "map.h"
#include "ring.h"
#include "scan_array.h"
#include "slice.h"
#include "str.h"
#include "string_builder.h"
#include "unstable_map.h"

namespace styx {
  namespace col {
    // The layout fingerprint of the collections layer (region.h, "Layout fingerprints"): the
    // memory layer's and the collections' own. A collection's layout doesn't depend on its
    // element type, so one instance stands for each. hash_map, block_array, scan_array and
    // string_builder have private members or a base with members, so only their size and alignment
    // count.
    constexpr uint64 layout_fingerprint() {
      typedef fixed_array<uint64> array_t;
      typedef ring_buffer<uint64> ring_t;
      typedef fifo_queue<uint64>  fifo_t;
      typedef block_ring<uint64>  block_ring_t;
      typedef slice<uint64>       slice_t;
      uint64                      h = mem::layout_fingerprint();
      STYX_LAYOUT_TYPE( h, array_t );
      STYX_LAYOUT_FIELD( h, array_t, arena );
      STYX_LAYOUT_FIELD( h, array_t, data );
      STYX_LAYOUT_FIELD( h, array_t, count );
      STYX_LAYOUT_FIELD( h, array_t, cap );
      STYX_LAYOUT_FIELD( h, array_t, resets );
      STYX_LAYOUT_TYPE( h, ring_t );
      STYX_LAYOUT_FIELD( h, ring_t, arena );
      STYX_LAYOUT_FIELD( h, ring_t, data );
      STYX_LAYOUT_FIELD( h, ring_t, cap );
      STYX_LAYOUT_FIELD( h, ring_t, mask );
      STYX_LAYOUT_FIELD( h, ring_t, resets );
      STYX_LAYOUT_TYPE( h, fifo_t );
      STYX_LAYOUT_FIELD( h, fifo_t, ring );
      STYX_LAYOUT_FIELD( h, fifo_t, first );
      STYX_LAYOUT_FIELD( h, fifo_t, next );
      STYX_LAYOUT_TYPE( h, block_ring_t );
      STYX_LAYOUT_FIELD( h, block_ring_t, arena );
      STYX_LAYOUT_FIELD( h, block_ring_t, data );
      STYX_LAYOUT_FIELD( h, block_ring_t, cap );
      STYX_LAYOUT_FIELD( h, block_ring_t, first );
      STYX_LAYOUT_FIELD( h, block_ring_t, next );
      STYX_LAYOUT_FIELD( h, block_ring_t, slot );
      STYX_LAYOUT_FIELD( h, block_ring_t, resets );
      STYX_LAYOUT_TYPE( h, slice_t );
      STYX_LAYOUT_FIELD( h, slice_t, data );
      STYX_LAYOUT_FIELD( h, slice_t, count );
      STYX_LAYOUT_TYPE( h, str_slice );
      STYX_LAYOUT_FIELD( h, str_slice, data );
      STYX_LAYOUT_FIELD( h, str_slice, size );
      STYX_LAYOUT_TYPE( h, str );
      typedef fixed_unstable_map<uint64, uint64> unstable_t;
      STYX_LAYOUT_TYPE( h, unstable_t );
      STYX_LAYOUT_FIELD( h, unstable_t, arena );
      STYX_LAYOUT_FIELD( h, unstable_t, entries );
      STYX_LAYOUT_FIELD( h, unstable_t, tags );
      STYX_LAYOUT_FIELD( h, unstable_t, count );
      STYX_LAYOUT_FIELD( h, unstable_t, cap );
      STYX_LAYOUT_FIELD( h, unstable_t, mask );
      STYX_LAYOUT_FIELD( h, unstable_t, resets );
      typedef hash_map<uint64, uint64> map_t;
      typedef block_array<uint64>      block_array_t;
      typedef scan_array<uint64>       scan_array_t;
      STYX_LAYOUT_TYPE( h, map_t );
      STYX_LAYOUT_TYPE( h, block_array_t );
      STYX_LAYOUT_TYPE( h, scan_array_t );
      STYX_LAYOUT_TYPE( h, string_builder );
      return h;
    }
  } // namespace col
} // namespace styx
