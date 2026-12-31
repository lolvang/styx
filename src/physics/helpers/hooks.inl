#pragma once

// The macros that a program may define before it includes styx to change what the solvers do or to
// hear of it, as those of geometric's hooks.inl. All files of a program must define them alike.
//
//   #define STYX_PHYSICS_ENERGY_CAP 0
//   #define STYX_HOOK_ENERGY_RISE( w, body, count, had, has, moved ) \
//     energy_rose( body, count, had, has, moved )

// Whether an AVBD step takes back what it gave bodies too much of (energy_helpers.inl): 1 or 0.
#if !defined( STYX_PHYSICS_ENERGY_CAP )
#define STYX_PHYSICS_ENERGY_CAP 1
#endif

// A step of either solver gave bodies that touch or are joined far more energy than they could
// have: `count` bodies, `body` the lowest slot among them in the world w. They could have `had`,
// their speeds hold `has`, and their moves over the step's time would hold `moved`, all J. Called
// before the cap takes any of it back, whether that is on or not, by the thread that called the
// step. Without the cap and the hook nothing is computed.
#if defined( STYX_HOOK_ENERGY_RISE )
#define STYX_PHYSICS_ENERGY_TOLD 1
#else
#define STYX_PHYSICS_ENERGY_TOLD 0
#define STYX_HOOK_ENERGY_RISE( w, body, count, had, has, moved )
#endif
