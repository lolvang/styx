#pragma once

#include "contacts.h"

namespace styx {
  namespace physics {
    // What hit what in the last step, for sounds, damage and things that break.
    //
    //   physics::step( w, nullptr, dt, o, scratch );
    //   physics::hit_options which;
    //   which.speed = 3; // m/s
    //   const col::slice<physics::hit> hits = physics::find_hits( w, which, scratch );
    struct hit_options {
      // A contact is a hit when it reached both of these: the speed at which its bodies closed,
      // m/s, and the impulse between them over the step, N s. With a speed of 0 those that rest or
      // are pressed together count too: a force F over a step of dt seconds gives F dt.
      fp64 speed   = 1;
      fp64 impulse = 0;
      // And it closed slower than this, m/s. So one search can ask for those of 1 to 5 m/s and
      // another for those of 5 and up, and no hit is in both.
      fp64 speed_below = unbounded;
    };

    struct hit {
      uint32  contact; // its place in w.contacts, which has more: friction, each point
      body_id a, b;    // a's slot is below b's
      vec3    point;   // in the world, where the bodies are now: the middle of what pushed
      vec3    normal;  // from B to A
      fp64    speed;   // m/s along the normal, as the step began, of the point that closed fastest
      fp64 impulse; // N s along the normal, of all points, a bounce too: A got it, B the opposite
      bool again;   // the rest of a blow that the last step's hits, by the same options, held
    };

    // The contacts that pushed in the last step within the options' limits, in the order of
    // w.contacts. Call it after step or a solver, before bodies are added, removed or moved.
    //
    // One blow is one hit, most often: a body that lands and stays is none in the next step. A
    // tumbling box gives one for each corner or side that comes down. A blow through a pile, such
    // as on the ground under the box that was hit, has an impulse but no speed.
    //
    // AVBD may stop a body over two steps: in the first it takes only what speed would lead into
    // the surface. Then the second step's hit has the speed and the impulse of both, and says so
    // in `again` if the first was listed too, which it is with what it had come to.
    //
    // The hits lie in the arena, for the caller to give back: 128 bytes each. It reads little of
    // the contacts that are too slow or too fast (col::scan_array), so several searches with limits
    // of their own cost about what their hits do.
    //
    // By then the bodies have pushed each other in full, so what a caller breaks for it has already
    // stopped what hit it.
    col::slice<hit> find_hits( const world &w, const hit_options &o, mem::arena_ref arena );
  } // namespace physics
} // namespace styx

#include "hits.inl"
