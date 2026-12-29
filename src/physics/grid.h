#pragma once

#include "borders.h"
#include "storing.h"

namespace styx {
  namespace physics {
    // A world of any size, of which the part round a focus, such as the player, is loaded: a square
    // or a cube of N x N or N x N x N cells with the focus in the middle one. As the focus moves
    // into another cell, those far behind it leave as bytes and those ahead come in, some bodies
    // per step. Built on borders.h and storing.h, which a caller with another scheme can use alone.
    //
    //   cell_grid g = make_grid( options, grid_memory );
    //   // before each step:
    //   const grid_work now = move_grid( w, g, focus, hulls, o.contacts, out, scratch );
    //   for each now.stored:  add its bytes at the end of what the store has for its place
    //   for each now.wanted:  begin to read the place, and call give_place once it is read
    //   for each now.done:    when loaded, delete the place from the store; let go of the bytes
    //   out.reset();
    //   step( w, state, dt, o, scratch );
    //
    // Files, threads and compression are the caller's. A place may take any number of steps to
    // read: what isn't there yet is outside w.loaded, which move_grid keeps, and stands still.
    //
    // The centre of the middle cell is always at 0, so positions are short and precise near the
    // focus however far it goes. When the grid moves, all positions shift by whole cells, and
    // `shift` says by how much: add it to the camera and whatever else you keep a position of. A
    // side that is a whole number, or one of halves or quarters, shifts without rounding.
    //
    // For the same distance from the focus to the edge, more and smaller cells load less of the
    // world and less at a time, but more often. Cells should be larger than anything that moves,
    // with all that it is joined to.

    // A cell by its number along each axis.
    struct grid_cell {
      int64 at[3];
    };

    struct grid_options {
      // The cell whose centre is at 0 to begin with, such as cell_grid::middle from when the game
      // was saved
      grid_cell start = { { 0, 0, 0 } };
      fp64      side  = 100; // of a cell, m; the same for as long as a world is stored
      // Cells loaded on each side of the one in the middle, so N = 2 * around + 1 is always odd:
      // 1 for 3 x 3, 2 for 5 x 5
      uint32 around = 1;
      bool   cubes  = false; // cells above each other too; else each reaches up and down forever
      // How far out of the middle cell the focus goes before the grid moves, in sides, so that one
      // that wanders over a border and back doesn't move it each time
      fp64 past = 0.1;
      // Bodies saved, removed or loaded per call, in all. What is joined is saved together, however
      // many they are.
      uint32 bodies_per_step = 500;
    };

    // Where bodies are stored: inside a cell, or over the border between cells that lie next to
    // each other, so that they come in with whichever of these is loaded first and are stored once.
    // Along each axis cell k is 2 k and the border between k and k + 1 is 2 k + 1. The caller only
    // needs to tell places apart.
    struct place_id {
      int64 x, y, z;
    };
    inline bool operator==( const place_id &a, const place_id &b ) {
      return a.x == b.x && a.y == b.y && a.z == b.z;
    }
    inline bool operator!=( const place_id &a, const place_id &b ) { return !( a == b ); }

    // The place of what reaches over more than one border along an axis, such as ground under the
    // whole world. It is loaded first and doesn't leave until the grid closes.
    constexpr place_id place_everywhere = { INT64_MIN, INT64_MIN, INT64_MIN };

    enum place_state : uint8 {
      place_absent = 0,
      place_wanted = 1, // asked for
      place_given  = 2, // its bytes are here
      place_loaded = 3,
    };
    struct grid_place {
      place_id                id;
      place_state             state;
      col::slice<const uint8> bytes;
    };
    // The caller changes only `closing`, between calls. The rest is move_grid's.
    struct cell_grid {
      grid_options   options;
      mem::arena_ref memory;
      bool           closing    = false; // everything is to leave, as when the game is saved
      bool           open       = false; // it has a middle
      bool           emptied    = false; // it has closed, and what left was listed
      grid_cell      middle     = {};    // its centre is at 0
      bool           any_loaded = false;
      grid_cell      lower = {}, upper = {}; // the first and last cell of w.loaded, if any
      grid_place *places = nullptr; // those of the cells round the middle; everywhere is the last
      uint32      place_count = 0;

      // What is leaving: all of it is saved before any is removed, so that what the bodies gave
      // each other is stored with both
      body_id  *leaving       = nullptr;
      uint32   *leaving_group = nullptr; // where each one's joined bodies begin in the list
      place_id *leaving_place = nullptr;
      uint32    leaving_count = 0, saved = 0, removed = 0;

      // The next place to load, when the world had no room for it, and what it holds, so that it
      // isn't looked through at every call while it waits. No bodies: none waits
      place_id waiting        = {};
      uint64   waiting_bodies = 0, waiting_joints = 0;

      bool       loading    = false;
      grid_place now        = {}; // being loaded
      usize      next_block = 0;
      bool       in_block   = false;
      body_load  block      = {};
      usize      mark       = 0;
    };

    // The memory, for as long as the grid is used, holds 48 bytes per place: ( 2 N + 1 )^2 of them,
    // or ^3 for cubes. While bodies leave or come it also holds up to 36 bytes for each. Nothing
    // else may use it.
    cell_grid make_grid( const grid_options &o, mem::arena_ref memory );

    struct stored_place {
      place_id                place;
      col::slice<const uint8> bytes;
    };
    enum place_result : uint32 {
      place_came         = 0, // its bodies are in the world, and must not be in the store any more
      place_dropped      = 1, // the focus went elsewhere before it was loaded: it stays stored
      place_damaged      = 2, // refused, none of it is loaded: set it aside, and go on without
      place_unnamed_hull = 3, // the same, for a hull that is not in the table
    };
    struct done_place {
      place_id     place;
      place_result result; // whichever it is, the bytes given for it are not needed any more
    };

    struct grid_work {
      col::slice<stored_place> stored;
      col::slice<place_id>     wanted;
      col::slice<done_place>   done;
      // What was added to all positions in the world, the focus's too: 0 unless the grid moved
      vec3 shift;
      // From the focus to the closest border of w.loaded, below 0 outside it: slow down or show a
      // loading screen when it gets small. Unbounded below 0 when nothing is loaded.
      fp64 to_edge;
      bool settled; // nothing leaves, is loaded or is waited for
      bool full;    // loading waits, since the world has no room for the next place
      // A body that can't be stored, or of generation 0: its hull is not in the table, or its
      // position or speed is no number. It stays in the world with what it is joined to
      body_id unstored;
    };

    // Call it between steps. It moves the grid when the focus has left the middle cell, saves and
    // removes what leaves, loads what was given, and sets w.loaded.
    //
    // `focus` is a position like any other, relative to the middle cell as it was before the call.
    //
    // Give the bodies a lasting_id each (body in world.h), or piles that are stored in several
    // parts lose what the parts gave each other.
    //
    // A body leaves when it, and all that it is joined to, lies wholly outside the cells: until
    // then it stands still. Don't change bodies outside w.loaded while the grid isn't settled.
    //
    // A place that was never stored is asked for as well: give no bytes for it, or make its bodies
    // then, with add_body, round place_centre, and give none.
    //
    // With `closing` all bodies leave, whatever the focus is, until `settled`; those the grid can't
    // store are still in the world. Then the world is empty, and all that there is, is stored.
    //
    // What it returns lies in `out`, another arena, for the caller to give back before the next
    // call. Scratch holds up to 84 bytes per body in the world when the grid moves.
    grid_work move_grid(
      world &w, cell_grid &g, const vec3 &focus, col::slice<const geometric::named_hull> hulls,
      const contact_options &o, mem::arena_ref out, mem::arena_ref scratch
    );

    // The bytes of a place that was wanted: all that was stored there, one after another, or none.
    // They must stay until the place is among those done. False when it isn't wanted any more:
    // then it stays stored, and will be asked for again.
    bool give_place( cell_grid &g, place_id place, col::slice<const uint8> bytes );

    // Where a place is now: the centre of the cell, or of the border between cells.
    vec3 place_centre( const cell_grid &g, place_id place );
  } // namespace physics
} // namespace styx

#include "grid.inl"
