// Two long planks on a hinge, turning fast in the air, that hit a heavy box in long steps under
// AVBD, for the programs here that choose what is done about the energy that some such hits give
// (src/physics/helpers/hooks.inl). They define the macros and include this, which includes
// styx_physics.h.
#include "../../single_headers/styx_physics.h"

#include <cstdio>

// The furthest that a body went in one step, m, over 200 throws. The planks' middles come at up to
// 139 m/s, 6.9 m a step.
inline double furthest_jump() {
  using namespace styx;
  const usize        room = usize( 1 ) << 30;
  mem::growing_arena arena( 1 << 16, 1 << 16, room ), scratch( 1 << 16, 1 << 16, room );
  mem::growing_arena a( 1 << 16, 1 << 16, room ), b( 1 << 16, 1 << 16, room );
  mem::growing_arena c( 1 << 16, 1 << 16, room ), d( 1 << 16, 1 << 16, room );
  mem::growing_arena e( 1 << 16, 1 << 16, room ), f( 1 << 16, 1 << 16, room );
  split_mix::Rng64   rng( 5 );
  fp64               furthest = 0;
  for( int i = 0; i < 200; ++i ) {
    arena.reset();
    physics::world        w = physics::make_world( 3, 1, arena, a, b, c );
    physics::avbd_state   s = physics::make_avbd_state( w, arena, d, e, f );
    physics::step_options o;
    o.solver      = physics::solver_avbd;
    w.gravity     = vec3( 0, 0, 0 );
    const fp64 qx = rng.drand( -1, 1 ), qy = rng.drand( -1, 1 ), qz = rng.drand( -1, 1 );
    const fp64 x = rng.drand( -40, 40 ), y = rng.drand( -40, 40 ), z = rng.drand( -40, 40 );
    const fp64 along = rng.drand( -4, 4 );
    const quat q     = norm( quat( qx, qy, qz, 1 ) );
    const vec3 turn( x, y, z ), hit = rotate( vec3( along, 0, 0 ), q ), way = cross( turn, hit );
    if( len( way ) < 0.5 ) {
      continue;
    }
    physics::body_id ids[3];
    for( int k = 0; k < 2; ++k ) {
      const vec3 at = rotate( vec3( k == 0 ? 2 : -2, 0, 0 ), q );
      ids[k] =
        physics::add_body( w, geometric::make_box( at, q, vec3( 2, 0.05, 0.1 ) ), 500, scratch );
      physics::body &half   = *physics::find_body( w, ids[k] );
      half.group            = 1;
      half.angular_velocity = turn;
      half.velocity         = cross( turn, at );
    }
    physics::add_hinge( w, ids[0], ids[1], vec3( 0, 0, 0 ), rotate( vec3( 0, 0, 1 ), q ) );
    // the box is just ahead of the place that hits it
    ids[2] = physics::add_body(
      w, geometric::make_box( hit + way * ( 1 / len( way ) ), quat::identity(), vec3( 0.5 ) ), 2000,
      scratch
    );
    for( int step = 0; step < 6; ++step ) {
      vec3 before[3];
      for( int k = 0; k < 3; ++k ) {
        before[k] = physics::find_body( w, ids[k] )->position;
      }
      physics::step( w, &s, 1.0 / 20, o, scratch );
      for( int k = 0; k < 3; ++k ) {
        const fp64 way_in_step = len( physics::find_body( w, ids[k] )->position - before[k] );
        furthest               = way_in_step > furthest ? way_in_step : furthest;
      }
    }
  }
  return furthest;
}
