#pragma once

#include "world.h"

namespace styx {
  namespace physics {
    // Bodies that touch or are joined form an island; static ones belong to none. When all the
    // bodies of an island have been slow for a while it falls asleep, all of it: the solvers then
    // take its bodies as static, and a step doesn't look at them at all, only at the joints. An island wakes, all of it, when a
    // body that is awake touches it, or one of its bodies is woken (wake, world.h).
    //
    // Nothing else wakes it. Wake the bodies yourself after changing gravity, or after moving a
    // static body away from under them.
    struct sleep_options {
      // Off, nothing falls asleep, and step wakes what is asleep.
      bool enabled = true;
      // m/s: a body is slow while its speed, and the spin's at the furthest its shape can reach,
      // are together below this.
      fp64 speed = 0.05;
      fp64 time  = 0.5; // s, how long an island's bodies must all have been slow
    };

    // Between the contact search and the solver: finds the islands, and wakes those with a body
    // that is awake.
    //
    // Returns the island of each awake body by slot, for sleep_islands: the lowest slot in it. The
    // other places hold nothing. The array lies in scratch, for the caller to give back, with 4
    // bytes per slot.
    const uint32 *wake_islands( world &w, mem::arena_ref scratch );

    // After the solver, dt being its step: puts the islands to sleep that have been slow for long
    // enough. Scratch, 8 bytes per slot, is given back.
    void sleep_islands(
      world &w, const uint32 *island, fp64 dt, const sleep_options &o, mem::arena_ref scratch
    );
  } // namespace physics
} // namespace styx

#include "sleep.inl"
