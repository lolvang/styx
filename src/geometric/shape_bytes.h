#pragma once

#include "../collections/collections.h"
#include "../memory/memory.h"
#include "combined.h"
#include "shape.h"

namespace styx {
  namespace geometric {
    // Shape cores as bytes, for a caller who stores them (physics/storing.h does).
    //
    // A hull is not among the bytes, only a number that stands for it: a shape borrows its hull,
    // and the one who owns the hulls has them in memory again before the shapes are read. So one
    // rock that is used by a thousand shapes is there once. The caller gives a table of the hulls
    // and their numbers, both ways; nothing keeps it after the call.
    struct named_hull {
      uint64     name; // the caller's own, always the same for this hull
      shape_core core; // of any shape that uses the hull; its radius isn't read
      // what the name stands for instead, when it isn't a hull. Its parts' hulls need no names
      const combined_shape *combined = nullptr;
    };

    // The table's hulls in the order that write_core needs, and in read_core's. They lie in the
    // arena, sizeof( named_hull ) each.
    struct hulls_by_data {
      col::slice<named_hull> items;
    };
    struct hulls_by_name {
      col::slice<named_hull> items;
    };
    hulls_by_data sort_by_data( col::slice<const named_hull> hulls, mem::arena_ref arena );
    hulls_by_name sort_by_name( col::slice<const named_hull> hulls, mem::arena_ref arena );

    // At most 52 bytes. False when its hull is not in the table: then it is written as a point.
    bool write_core( mem::byte_stream &s, const shape_core &core, const hulls_by_data &hulls );
    // The same for a combined shape: 12 bytes, which read_core reads too.
    bool write_combined(
      mem::byte_stream &s, const combined_shape *combined, const hulls_by_data &hulls
    );

    enum read_core_status : uint32 {
      read_core_ok      = 0,
      read_core_damaged = 1, // the stream ended, or no core has such numbers
      read_core_unknown = 2, // its hull or combined shape is not in the table
    };
    struct read_core_res {
      read_core_status      status;
      shape_core            core;               // a point unless it went well
      const combined_shape *combined = nullptr; // when it is one: the core is then a point
    };
    read_core_res read_core( mem::byte_stream &s, const hulls_by_name &hulls );

    // Vectors in a stream (memory/byte_stream.h), without the padding they have in memory.
    void pass( mem::byte_stream &s, vec3 &v );
    void pass( mem::byte_stream &s, quat &q );
    void pass( mem::byte_stream &s, mat3 &m );
  } // namespace geometric
} // namespace styx

#include "shape_bytes.inl"
