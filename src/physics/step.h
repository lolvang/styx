#pragma once

#include "avbd.h"
#include "borders.h"
#include "contacts.h"
#include "seams.h"
#include "sleep.h"
#include "soft_step.h"

namespace styx {
  namespace physics {
    enum solver_kind : uint32 {
      solver_soft = 0, // the soft step (soft_step.h)
      solver_avbd = 1, // AVBD (avbd.h)
    };

    struct step_options {
      solver_kind     solver = solver_soft; // may change from one step to the next
      contact_options contacts;
      seam_options    seams; // for ground made of several bodies
      soft_options    soft;  // read only when it is the solver, as avbd
      avbd_options    avbd;
      sleep_options   sleep;
    };

    // Moves the world by dt seconds, above 0. The solvers are tuned for 1/60. AVBD keeps its memory
    // in `state`, made for this world (make_avbd_state); nullptr will do where only the soft step
    // is used. AVBD without one is reported through STYX_MEM_FAIL, then abort. It is
    //
    //   freeze_outside( w, scratch ); // only for a world with borders
    //   const fp64 ahead = o.contacts.look_ahead ? dt : 0;
    //   const col::slice<body_pair> pairs = find_pairs( w, o.contacts.reach, ahead, scratch );
    //   find_contacts( w, pairs, o.contacts, ahead, scratch );
    //   const uint32 *island = wake_islands( w, scratch );
    //   drop_covered_contacts( w, o.seams, scratch );
    //   soft_step( w, dt, o.soft, scratch ); // or avbd_step( w, *state, dt, o.avbd, scratch )
    //   sleep_islands( w, island, dt, o.sleep, scratch );
    //   update_boxes( w, scratch ); // for the searches in queries.h
    //
    // which can be called one by one instead, to do something of your own in between: change what
    // two bodies' contact does before it is solved, or find the pairs in another way.
    //
    // There are no callbacks. Afterwards find_hits (hits.h) lists what hit what and how hard, and
    // w.contacts holds all that touches, what each point gave (contact_blow::given) and what is
    // new since the last step (contact_key::from is no_contact).
    //
    // For a force on a body, add force x inverse_mass x dt to its velocity before the step, and
    // wake it (wake, world.h).
    //
    // Scratch is given back. It holds the pairs and one manifold, and then the solver's: 1.3 KB per
    // contact with the soft step or 5 KB with AVBD, and what else soft_step and avbd_step say.
    //
    // With `threads`, the calling thread's worker in a pool (thr::pool::outside, or what a job was
    // given), the pool's threads share the search for contacts and the soft step's solver, the rest
    // is done by the caller alone. The world moves the same to the bit, with any number of threads.
    void step(
      world &w, avbd_state *state, fp64 dt, const step_options &o, mem::arena_ref scratch,
      thr::worker *threads = nullptr
    );
  } // namespace physics
} // namespace styx

#include "step.inl"
