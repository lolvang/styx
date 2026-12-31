// Two boxes on a joint under AVBD, with a tuning that no solve can live with, for the programs here
// that choose what is done about the energy that a step gives (src/physics/helpers/hooks.inl). They
// define the macros and include this, which includes styx_physics.h.
#include "../../single_headers/styx_physics.h"

#include <cstdio>

// The furthest that a body went in one step, m. The boxes start at 1 m/s at most, 5 cm a step, but
// each step answers the joint's error with eleven times what would close it.
inline double furthest_jump() {
  using namespace styx;
  const usize           room = usize( 1 ) << 30;
  mem::growing_arena    arena( 1 << 16, 1 << 16, room ), scratch( 1 << 16, 1 << 16, room );
  mem::growing_arena    a( 1 << 16, 1 << 16, room ), b( 1 << 16, 1 << 16, room );
  mem::growing_arena    c( 1 << 16, 1 << 16, room ), d( 1 << 16, 1 << 16, room );
  mem::growing_arena    e( 1 << 16, 1 << 16, room ), f( 1 << 16, 1 << 16, room );
  physics::world        w = physics::make_world( 2, 1, arena, a, b, c );
  physics::avbd_state   s = physics::make_avbd_state( w, arena, d, e, f );
  physics::step_options o;
  o.solver                 = physics::solver_avbd;
  o.avbd.tuning.joint_left = -10;
  w.gravity                = vec3( 0, 0, 0 );
  physics::body_id ids[2];
  for( int k = 0; k < 2; ++k ) {
    const vec3 at( 2 * k - 1, 0, 0 );
    ids[k] = physics::add_body(
      w, geometric::make_box( at, quat::identity(), vec3( 0.5 ) ), 1000, scratch
    );
  }
  physics::add_ball( w, ids[0], ids[1], vec3( 0, 0, 0 ) );
  physics::find_body( w, ids[1] )->velocity = vec3( 0, 1, 0 );
  fp64 furthest                             = 0;
  for( int step = 0; step < 20; ++step ) {
    vec3 before[2];
    for( int k = 0; k < 2; ++k ) {
      before[k] = physics::find_body( w, ids[k] )->position;
    }
    physics::step( w, &s, 1.0 / 20, o, scratch );
    for( int k = 0; k < 2; ++k ) {
      const fp64 way_in_step = len( physics::find_body( w, ids[k] )->position - before[k] );
      furthest               = way_in_step > furthest ? way_in_step : furthest;
    }
  }
  return furthest;
}
