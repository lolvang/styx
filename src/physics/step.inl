#pragma once

namespace styx {
  namespace physics {
    namespace helpers {
      inline void solve(
        world &w, avbd_state *state, fp64 dt, const step_options &o, mem::arena_ref scratch,
        thr::worker *threads
      ) {
        switch( o.solver ) {
          case solver_soft: {
            soft_step( w, dt, o.soft, scratch, threads );
          } break;
          case solver_avbd: {
            if( state == nullptr ) {
              mem::helpers::fail( "styx: physics::step: solver_avbd needs an avbd_state" );
            }
            avbd_step( w, *state, dt, o.avbd, scratch, threads );
          } break;
        }
      }
    } // namespace helpers

    inline void step(
      world &w, avbd_state *state, fp64 dt, const step_options &o, mem::arena_ref scratch,
      thr::worker *threads
    ) {
      for( uint32 i = 0; i < w.body_count && !o.sleep.enabled; ++i ) {
        if( w.bodies[i].asleep ) {
          helpers::wake_island( w, i );
        }
      }
      freeze_outside( w, scratch );
      const usize                 mark  = scratch.pos();
      const fp64                  ahead = o.contacts.look_ahead ? dt : 0;
      const col::slice<body_pair> pairs =
        find_pairs( w, o.contacts.reach, ahead, scratch, threads );
      find_contacts( w, pairs, o.contacts, ahead, scratch, threads );
      scratch.pop( scratch.pos() - mark );
      const uint32 *island = o.sleep.enabled ? wake_islands( w, scratch ) : nullptr;
      if( o.seams.enabled ) {
        drop_covered_contacts( w, o.seams, scratch );
      }
      helpers::solve( w, state, dt, o, scratch, threads );
      if( o.sleep.enabled ) {
        sleep_islands( w, island, dt, o.sleep, scratch );
      }
      scratch.pop( scratch.pos() - mark );
      update_boxes( w, scratch, threads );
    }
  } // namespace physics
} // namespace styx
