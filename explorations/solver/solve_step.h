#pragma once
#include "project.h"
#include "soft_step.h"
// The solvers' steps over the shared world (solver plan, step 5): soft_step (soft_step.h),
// avbd_step here, and solve_step, which runs the one a kind tag names. Each reads the bodies, the
// joints and the contacts, changes the bodies' poses and velocities, and leaves static and
// sleeping bodies alone. The caller finds the contacts before, once per step.

namespace solver {
  // One step of dt by AVBD: its memory brought to the latest contacts, overlaps projected apart
  // (project.h), then the solve. The manifolds stay as they were found.
  inline void avbd_step(
    world &w, avbd_state &state, fp64 dt, const avbd_options &o, mem::arena_ref scratch
  ) {
    const usize mark = scratch.pos();
    carry_memory( w, state, o, dt );
    bring_past( w, state, dt / o.steps );
    contact_points *points = scratch.push_array<contact_points>( w.contacts.count + 1 );
    for( uint32 i = 0; i < w.contacts.count; ++i ) {
      for( uint32 k = 0; k < w.contacts.items[i].m.count; ++k ) {
        points[i].p[k] = w.contacts.items[i].m.points[k];
      }
    }
    if( o.project.enabled ) {
      const fp64 held = o.project.hold ? held_overlap( o ) : 0;
      project_overlaps(
        w, points, state.contacts, o.project.keep + o.slop, held, o.project, dt, scratch
      );
    }
    for( uint32 i = 0; i < w.contacts.count; ++i ) {
      for( uint32 k = 0; k < w.contacts.items[i].m.count; ++k ) {
        state.contacts[i].distance[k] = points[i].p[k].distance;
      }
    }
    const bool joints =
      o.project.enabled && o.project.joint_passes > 0 && o.project.joint_share > 0;
    for( uint32 k = 0; k < o.steps; ++k ) {
      avbd_solve( w, points, dt / o.steps, o, joints, state, scratch );
    }
    scratch.pop( scratch.pos() - mark );
  }

  enum solver_kind : uint32 {
    solver_soft = 0, // the soft step
    solver_avbd = 1, // AVBD
  };

  inline const char *solver_name( solver_kind k ) { return k == solver_avbd ? "avbd" : "soft"; }

  struct solver_settings {
    solver_kind  kind = solver_soft;
    soft_options soft;
    avbd_options avbd;
  };

  // One step of dt by the solver that o.kind names. It may be another one than last step's: AVBD
  // notices that it was away.
  inline void solve_step(
    world &w, avbd_state &state, fp64 dt, const solver_settings &o, mem::arena_ref scratch
  ) {
    switch( o.kind ) {
      case solver_soft: {
        soft_step( w, dt, o.soft, scratch );
      } break;
      case solver_avbd: {
        avbd_step( w, state, dt, o.avbd, scratch );
      } break;
    }
  }
} // namespace solver
