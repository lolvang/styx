#pragma once

#include "../threads/pool.h"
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
      // m/s: in the step where a contact closes faster than this, each substep solves its normals
      // once more after its friction. Friction on a corner that leads also lifts it, which would
      // make bodies bounce off what they hit, however short the substeps.
      fp64 impact_speed = 0.5;
      // The springs that hold a joint's anchors and a hinge's axes together, as the contacts': a
      // joint gives a little under a load. add_spring's joints have a frequency of their own.
      fp64 joint_rate    = 0.25;
      fp64 joint_damping = 2;
    };

    struct soft_options {
      uint32 substeps = 22; // 1 or more; the step's time grows with them
      // How many contacts are solved at once, 4 or 8. 8 needs the v4 level (AVX-512), and is 4 at
      // the others. It solves them in another order, so results differ a little between the two.
      uint32      lanes = 4;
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
    // held. Meanwhile scratch holds about 170 bytes per body, 1 KB per joint and 1.3 KB per contact
    // of four points, more where few contacts can be solved together. It is given back.
    //
    // With `threads`, the calling thread's worker in a pool (thr::pool::outside, or what a job was
    // given), the pool's threads share the bodies, joints and contacts, no more of them than those are
    // worth. The result is the same to the bit.
    void soft_step(
      world &w, fp64 dt, const soft_options &o, mem::arena_ref scratch,
      thr::worker *threads = nullptr
    );
  } // namespace physics
} // namespace styx

#include "soft_step.inl"
