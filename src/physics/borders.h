#pragma once

#include "../memory/memory.h"
#include "world.h"

// A world that is larger than what is loaded: beyond world::loaded time stands still.

namespace styx {
  namespace physics {
    // Freezes the awake bodies that reach outside w.loaded, and those joined to them, and releases
    // the frozen ones that no longer do. step does this first.
    //
    // A frozen body counts as asleep (body::frozen), and nothing wakes it: what hits it bounces off
    // and what lies on it lies still, as on something static. Once it is released it goes on with
    // the speed it had. Everything that is joined, also through others, but not through something
    // static, freezes and is released together.
    //
    // Sleeping bodies sleep on wherever they are. One outside that something wakes is frozen at the
    // next step, and may move for the step in between.
    //
    // Set w.loaded between steps, as a part of the world comes or goes. Costs nothing without
    // borders. Otherwise it looks at the bodies that are awake or frozen, and at all joints while
    // any body reaches outside. Scratch holds 1 byte per body in the world and is given back.
    void freeze_outside( world &w, mem::arena_ref scratch );

    // The bodies that can go when only `box` is loaded any longer: those that lie wholly outside
    // it, static ones too. What is joined, also through others and static ones, stays for as long
    // as any of it is inside, so no joint is split. For save_bodies (storing.h) and remove_bodies.
    //
    // Reads where the last step left the bodies: call update_boxes (world.h) first if you moved
    // any. The ids lie in the arena, by slot, 8 bytes each, for the caller to give back; scratch,
    // another arena, holds 5 bytes per body in the world.
    col::slice<body_id> find_outside(
      const world &w, const geometric::axis_box &box, mem::arena_ref arena, mem::arena_ref scratch
    );
  } // namespace physics
} // namespace styx

#include "borders.inl"
