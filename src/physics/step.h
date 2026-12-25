#pragma once

#include "contacts.h"
#include "sleep.h"
#include "soft_step.h"

namespace styx {
  namespace physics {
    struct step_options {
      contact_options contacts;
      soft_options    soft;
      sleep_options   sleep;
    };

    // Moves the world by dt seconds, above 0. The solvers are tuned for 1/60. It is
    //
    //   find_contacts( w, find_pairs( w, o.contacts.reach, scratch ), o.contacts, scratch );
    //   const uint32 *island = wake_islands( w, scratch );
    //   soft_step( w, dt, o.soft, scratch );
    //   sleep_islands( w, island, dt, o.sleep, scratch );
    //
    // which can be called one by one instead, to do something of your own in between: change what
    // two bodies' contact does before it is solved, or find the pairs in another way.
    //
    // There are no callbacks. Afterwards w.contacts holds what touches, what each point gave
    // (contact_impulse::given) and what is new since the last step (contact_pair::from is
    // no_contact).
    //
    // For a force on a body, add force x inverse_mass x dt to its velocity before the step, and
    // wake it (wake, world.h). Scratch is given back.
    void step( world &w, fp64 dt, const step_options &o, mem::arena_ref scratch );
  } // namespace physics
} // namespace styx

#include "step.inl"
