#pragma once

#include "../geometric/geometric.h"
#include "contacts.h"

namespace styx {
  namespace physics {
    // Bodies as bytes, to take a part of the world out and put it back later:
    //
    //   // out: the borders first, then what they leave outside
    //   w.loaded                       = box;
    //   const col::slice<body_id> gone = find_outside( w, box, memory, scratch );
    //   const uint32 count             = uint32( gone.count );
    //   const saved_bodies cell = save_bodies( w, gone.data, count, hulls, memory, scratch );
    //   remove_bodies( w, gone.data, count, scratch );
    //
    //   // in, 500 bodies per step
    //   body_load l = start_load( cell.bytes, hulls, memory );
    //   while( load_some( w, l, 500, o.contacts, scratch ) ) {
    //     step( w, state, dt, o, scratch );
    //   }
    //   w.loaded = larger_box;
    //
    // The bytes hold the bodies with all that belongs to them, their joints, and what the contacts
    // of the sleeping ones gave. They hold no pointers and no slots, so they can go to a file and
    // into another world. Files, compression and when to do it are the caller's.
    //
    // Hulls are not among them, nor what bodies of several parts are made of. A body borrows those,
    // and the bytes hold the number that the caller's table gives them (geometric::named_hull,
    // shape_bytes.h). An empty table does when there are none.

    enum storing_status : uint32 {
      storing_ok           = 0,
      storing_joint_split  = 1, // a body is joined to one that is not among them
      storing_unnamed_hull = 2, // a hull or combined shape that is not in the table
      storing_damaged      = 3, // the bytes are not what save_bodies made, or of another version
      storing_unsound      = 4, // a body whose position, speed or mass is no number
    };

    // What stored positions are relative to, for a world whose origin moves (move_origin in
    // world.h). Bytes made with one place at the origin can then be loaded with another there.
    struct stored_origin {
      vec3  at;      // taken from each position as it is stored, and added as it is loaded
      int64 cell[3]; // goes along in the bytes and is not read: the caller's name for the place
    };

    struct saved_bodies {
      storing_status          status;
      body_id                 at;    // when not ok: a body that it failed at
      col::slice<const uint8> bytes; // none when not ok
    };

    // The bodies as they are now, for between steps; stale ids and those given twice are left out.
    // The world stays as it is. Static bodies come first among the bytes, then the others in the
    // order given.
    //
    // What two sleeping or frozen bodies gave each other is stored, so that a pile stands as it
    // did. For a contact with a body that is not among them, such as a large piece of ground that
    // stays, that needs a lasting_id in the other one.
    //
    // The bytes lie in `memory` for the caller to give back: about 320 for a box that sleeps, 155
    // for one that is static, 390 per joint and 114 per contact with 4 points. Scratch, another
    // arena, holds 4 bytes per body in the world, 16 per body saved, 4 per joint and per contact
    // in the world and the table of hulls, and is given back.
    saved_bodies save_bodies(
      const world &w, const body_id *ids, uint32 count,
      col::slice<const geometric::named_hull> hulls, mem::arena_ref memory, mem::arena_ref scratch,
      const stored_origin &origin = stored_origin{ vec3( 0, 0, 0 ), { 0, 0, 0 } }
    );

    // A load on its way.
    struct body_load {
      storing_status status;
      uint32         bodies, joints; // how many there are in all: the world needs room for them
      uint32         loaded;         // the bodies that are in the world so far
      body_id       *ids;            // theirs, in the order of the bytes
      col::slice<const uint8>  bytes;
      usize                    at; // where in them the next body is
      geometric::hulls_by_name hulls;
      // The cell that was given when they were saved. Set `at`, 0 until then, before load_some to
      // where that is now
      stored_origin origin;
    };

    // Looks through the bytes and changes nothing yet. Bytes that were damaged, cut short or made
    // up are refused, whatever is in them, and so are those with a hull that the table lacks.
    //
    // The bytes must stay until the load is done, and lie anywhere. `memory` keeps 8 bytes per body
    // and the table of hulls until then.
    body_load start_load(
      col::slice<const uint8> bytes, col::slice<const geometric::named_hull> hulls,
      mem::arena_ref memory
    );

    // Puts up to `most` more bodies in the world, with their joints to those already there. True
    // while there are more.
    //
    // Sleeping bodies come back asleep, with their contacts, which are searched for as they come:
    // `o` is the step's own. Others come frozen (borders.h), and go on with their speed from the
    // next step on, once they are inside w.loaded. So load a part at a time only outside it, or
    // what is there would move while the rest is missing; nothing outside does.
    //
    // It doesn't look whether a body is in the world already. A full world is reported through
    // STYX_MEM_FAIL, then abort. Does nothing for a load that is not ok. Scratch is given back: as
    // for find_contacts, with one pair's manifold at a time.
    bool load_some(
      world &w, body_load &l, uint32 most, const contact_options &o, mem::arena_ref scratch
    );

    // All at once.
    body_load load_bodies(
      world &w, col::slice<const uint8> bytes, col::slice<const geometric::named_hull> hulls,
      const contact_options &o, mem::arena_ref memory, mem::arena_ref scratch
    );
  } // namespace physics
} // namespace styx

#include "storing.inl"
