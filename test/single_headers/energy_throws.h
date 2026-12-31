// Light boxes thrown hard at a heavy one, under AVBD, for the programs here that choose what is
// done about the energy that such hits give (src/physics/helpers/hooks.inl). They define the
// macros and include this, which includes styx_physics.h.
#include "../../single_headers/styx_physics.h"

#include <cstdio>

// The furthest that the heavy box went in one step, m, over 100 throws.
inline double furthest_jump() {
  using namespace styx;
  const usize        room = usize( 1 ) << 30;
  mem::growing_arena arena( 1 << 16, 1 << 16, room ), scratch( 1 << 16, 1 << 16, room );
  mem::growing_arena a( 1 << 16, 1 << 16, room ), b( 1 << 16, 1 << 16, room );
  mem::growing_arena c( 1 << 16, 1 << 16, room ), d( 1 << 16, 1 << 16, room );
  mem::growing_arena e( 1 << 16, 1 << 16, room ), f( 1 << 16, 1 << 16, room );
  const quat         up       = quat::identity();
  fp64               furthest = 0;
  for( int i = 0; i < 100; ++i ) {
    arena.reset();
    physics::world        w = physics::make_world( 3, 1, arena, a, b, c );
    physics::avbd_state   s = physics::make_avbd_state( w, arena, d, e, f );
    physics::step_options o;
    o.solver = physics::solver_avbd;
    physics::add_body(
      w, geometric::make_box( vec3( 0, -1, 0 ), up, vec3( 20, 1, 20 ) ), 0, scratch
    );
    const physics::body_id heavy =
      physics::add_body( w, geometric::make_box( vec3( 0, 1, 0 ), up, vec3( 1 ) ), 2000, scratch );
    const vec3 to( 0.018 * i - 0.9, 0.2 + 0.016 * ( ( i * 37 ) % 100 ), 1 );
    const vec3 from( 0.04 * ( ( i * 61 ) % 100 ) - 2, 0.5 + 0.035 * ( ( i * 17 ) % 100 ), 3 );
    const quat turned = norm( quat( 0.1 * ( i % 7 ), 0.2 * ( i % 5 ) - 0.5, 0.3 * ( i % 3 ), 1 ) );
    const physics::body_id light =
      physics::add_body( w, geometric::make_box( from, turned, vec3( 0.097 ) ), 7800, scratch );
    physics::find_body( w, light )->velocity = norm( to - from ) * 70;
    for( int k = 0; k < 6; ++k ) {
      const vec3 before = physics::find_body( w, heavy )->position;
      physics::step( w, &s, 1.0 / 20, o, scratch );
      const fp64 way = len( physics::find_body( w, heavy )->position - before );
      furthest       = way > furthest ? way : furthest;
    }
  }
  return furthest;
}
