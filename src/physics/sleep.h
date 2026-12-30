#pragma once

#include "world.h"

namespace styx {
  namespace physics {
    // Bodies that touch or are joined form an island; static ones belong to none. When all the
    // bodies of an island have been slow for a while it falls asleep, all of it: the solvers then
    // take its bodies as static, and a step doesn't look at them at all, only at their joints.
    //
    // What fell asleep together wakes together: when something fast touches one of them, with all
    // that they lie against, or when one is woken (wake, world.h) or joined to something awake.
    //
    // One body that moves, such as a ball that rolls along a heap or the last of a row of dominoes,
    // would keep all the others awake. So a body that has been slow for longer doesn't wait for the
    // whole island, only for those that it touches: next to what moves a few stay awake, and the
    // rest sleeps. What is joined still sleeps together only.
    //
    // Such a sleeper touches bodies that are awake. It wakes when one of them pushes harder than it
    // did while both lay still, or when it leaned on one that has gone or gone elsewhere: otherwise
    // it would hang in the air.
    //
    // A motor that has torque left keeps its bodies awake, however slowly it turns them. One that
    // is stuck, or at its target, may sleep.
    //
    // Nothing else wakes a sleeper. Wake the bodies yourself after changing gravity, or after
    // moving a static body away from under them.
    struct sleep_options {
      // Off, nothing falls asleep, and step wakes what is asleep.
      bool enabled = true;
      // m/s: a body is slow while its speed, and the spin's at the furthest its shape can reach,
      // are together below this.
      fp64 speed = 0.05;
      fp64 time  = 0.5; // s, how long an island's bodies must all have been slow
      // m/s, measured as `speed`: what is awake and slower than this doesn't wake what it touches
      // at once. At 0 everything awake does, and islands only sleep whole.
      fp64 gentle_speed = 0.2;
      // How much longer than `time` a body waits for its whole island, s.
      fp64 gentle_wait = 0.5;
      // How much harder one may push before the sleeper wakes, as a share of the largest force
      // between them while both lay still, or of its weight if that is more. Below 1 a stack may
      // wake itself, as the forces in it rise when its top falls asleep.
      fp64 gentle_push = 1;
      // How far the place where they touch may wander over the sleeper, and what it leaned on there
      // may move, as a share of the sleeper's bound (world.h). It wakes when both have.
      fp64 gentle_shift = 0.1;
    };

    // Between the contact search, which wakes what is touched, and the solver: wakes what is joined
    // to a body that is awake, and finds the islands.
    //
    // Returns the island of each awake body by slot, for sleep_islands: the lowest slot in it. The
    // other places hold nothing. The array lies in scratch, for the caller to give back, with 4
    // bytes per slot.
    const uint32 *wake_islands( world &w, mem::arena_ref scratch );

    // After the solver, dt being its step: puts the islands to sleep that have been slow for long
    // enough, and wakes the sleepers whose slow neighbours changed. Scratch, 13 bytes per slot
    // and 13 per contact, is given back.
    void sleep_islands(
      world &w, const uint32 *island, fp64 dt, const sleep_options &o, mem::arena_ref scratch
    );
  } // namespace physics
} // namespace styx

#include "sleep.inl"
