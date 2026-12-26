#pragma once

#include "world.h"

namespace styx {
  namespace physics {
    // What the soft step was tuned with. Few have a reason to change these.
    struct soft_tuning {
      // A contact is a spring, so bodies rest a little inside each other. Its frequency is this
      // share of the substeps' rate, and twice that against a static body: more substeps make
      // contacts stiffer. 1/8 held piles best of the shares tried.
      fp64 contact_rate = 0.125;
      // How much the springs are damped, 1 being critical, and half of it against a static body.
      // It doesn't change how deep bodies rest, only how fast they come out from deeper. Less
      // throws piles up that another solver left a little deeper; from 30 up they start to rock.
      fp64   contact_damping    = 20;
      fp64   push_out           = 3; // m/s, the most overlapping bodies are pushed apart with
      uint32 restitution_passes = 2; // over the contacts, for bounces that pass through a pile
      // The springs that hold a joint's anchors and a hinge's axes together, as the contacts': a
      // joint gives a little under a load. add_spring's joints have a frequency of their own.
      fp64 joint_rate    = 0.25;
      fp64 joint_damping = 2;
    };

    struct soft_options {
      uint32 substeps = 22; // 1 or more; the step's time grows with them
      // How many contacts are solved at once, 4 or 8. 8 needs the v4 level (AVX-512), and is 4 at
      // the others. It solves them in another order, so results differ a little between the two.
      uint32 lanes = 4;
      // Rolling resistance: how hard a contact holds against rolling, as a share of what it can
      // hold against twisting about its normal. 0 is off. A contact of one point, such as a ball's,
      // can hold neither.
      fp64        rolling               = 0;
      fp64        restitution_threshold = 1; // m/s, below which nothing bounces
      soft_tuning tuning;
    };

    // Moves the world's bodies by dt seconds, above 0, with the contacts that find_contacts found
    // where they are now (contacts.h). One search serves the whole step.
    //
    // It changes the bodies' poses and velocities, and the contacts' and joints' impulses, which
    // the next step starts from. Static and sleeping bodies stay where they are, and contacts and
    // joints between two such keep the impulses they had. Nothing wakes or falls asleep here
    // (sleep.h).
    //
    // This is Box3D's soft step (ATTRIBUTIONS.md): contacts and joints are damped springs, and the
    // step is cut into substeps that each solve every one of them once with its spring and once
    // without.
    //
    // The result depends only on the world and the options, not on addresses or on what scratch
    // held. Meanwhile scratch holds about 140 bytes per body, 1 KB per joint and 1.3 KB per contact
    // of four points, more where few contacts can be solved together. It is given back.
    void soft_step( world &w, fp64 dt, const soft_options &o, mem::arena_ref scratch );
  } // namespace physics
} // namespace styx

#include "soft_step.inl"
