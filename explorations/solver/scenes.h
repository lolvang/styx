#pragma once
#include "soft_step.h"
// The scenes of the solver plan's step 2 (decision 0.8), each a function that fills a
// simulation: the world, its joints and the bodies the measures watch.

namespace solver {
  // A world being stepped: its contacts double-buffered (last frame's and this one's), its
  // joints, the manifold kind and the solver's options, and the time spent.
  struct sim {
    world         w;
    contact_set   c[2];
    uint32        current; // c[current] holds the latest contacts
    joint_set     j;
    manifold_kind kind;
    soft_options  options;
    fp64          dt;
    uint32        steps;
    fp64          contact_seconds, solver_seconds;
    match_counts  matches; // over the steps counted (count_matches)
    bool          count_matches;
    bool          frozen;    // keep the contacts found so far, re-evaluated (refresh_contacts)
    uint32        watch[64]; // the bodies the scene's measures read
    uint32        watch_count;
    fp64          expected; // a scene's expected value, where it has one
  };

  inline sim make_sim( uint32 bodies, uint32 contacts, manifold_kind kind, mem::arena_ref arena ) {
    sim s;
    s.w               = make_world( bodies, arena );
    s.c[0]            = make_contact_set( contacts, bodies, arena );
    s.c[1]            = make_contact_set( contacts, bodies, arena );
    s.current         = 0;
    s.j               = make_joint_set( bodies, arena );
    s.kind            = kind;
    s.dt              = 1.0 / 60;
    s.steps           = 0;
    s.contact_seconds = 0;
    s.solver_seconds  = 0;
    s.matches         = match_counts{ 0, 0 };
    s.count_matches   = false;
    s.frozen          = false;
    s.watch_count     = 0;
    s.expected        = 0;
    return s;
  }

  inline void step( sim &s, mem::arena_ref scratch ) {
    const int64  t0     = os::ticks();
    match_counts counts = { 0, 0 };
    if( s.frozen ) {
      refresh_contacts( s.w, s.c[s.current] );
    } else {
      contact_set &old   = s.c[s.current];
      contact_set &fresh = s.c[1 - s.current];
      counts             = find_contacts( s.w, old, fresh, s.kind, s.options.reach, scratch );
      s.current          = 1 - s.current;
    }
    const int64 t1 = os::ticks();
    soft_step( s.w, s.c[s.current], s.j, s.dt, s.options, scratch );
    const int64 t2 = os::ticks();
    s.contact_seconds += fp64( t1 - t0 ) * os::tick_seconds();
    s.solver_seconds += fp64( t2 - t1 ) * os::tick_seconds();
    if( s.count_matches ) {
      s.matches.points += counts.points;
      s.matches.matched += counts.matched;
    }
    ++s.steps;
  }

  inline uint32 add_ground( sim &s, mem::arena_ref scratch ) {
    return add_body(
      s.w, make_box( vec3( 0, -0.5, 0 ), quat::identity(), vec3( 50, 0.5, 50 ) ), 0, scratch
    );
  }

  // 10 boxes of 1 m stacked on the ground; watches the top one.
  inline void scene_stack( sim &s, mem::arena_ref scratch ) {
    add_ground( s, scratch );
    uint32 top = 0;
    for( int i = 0; i < 10; ++i ) {
      top = add_body(
        s.w, make_box( vec3( 0, 0.5 + i, 0 ), quat::identity(), vec3( 0.5, 0.5, 0.5 ) ), 1000,
        scratch
      );
    }
    s.watch[s.watch_count++] = top;
  }

  // A pyramid of `rows` rows of 1 m boxes; watches the top box, then the bottom row.
  inline void scene_pyramid( sim &s, int rows, mem::arena_ref scratch ) {
    add_ground( s, scratch );
    uint32 top          = 0, bottom[64];
    int    bottom_count = 0;
    for( int r = 0; r < rows; ++r ) {
      const int n = rows - r;
      for( int k = 0; k < n; ++k ) {
        const fp64   x = ( k - ( n - 1 ) * 0.5 ) * 1.0;
        const uint32 b = add_body(
          s.w, make_box( vec3( x, 0.5 + r, 0 ), quat::identity(), vec3( 0.5, 0.5, 0.5 ) ), 1000,
          scratch
        );
        if( r == 0 && bottom_count < 63 ) {
          bottom[bottom_count++] = b;
        }
        top = b;
      }
    }
    s.watch[s.watch_count++] = top;
    for( int i = 0; i < bottom_count; ++i ) {
      s.watch[s.watch_count++] = bottom[i];
    }
  }

  // A chain of `links` capsules of 1 m joined end to end by ball joints, hanging from a static
  // anchor and starting out level, so it swings; the last link `heavy` times the others' density.
  // Watches nothing: the measure is the joints' gaps.
  inline void scene_chain( sim &s, int links, fp64 heavy, mem::arena_ref scratch ) {
    const fp64   y           = 25;
    const uint32 anchor      = add_body( s.w, make_sphere( vec3( 0, y, 0 ), 0.05 ), 0, scratch );
    s.w.bodies[anchor].group = 1;
    const quat level         = quat::rotation_z( 3.14159265358979323846 / 2 );
    uint32     prev          = anchor;
    for( int i = 0; i < links; ++i ) {
      const fp64   density = i == links - 1 ? 1000 * heavy : 1000;
      const uint32 b =
        add_body( s.w, make_segment( vec3( 0.5 + i, y, 0 ), level, 0.4, 0.1 ), density, scratch );
      s.w.bodies[b].group = 1;
      add_joint( s.j, s.w, prev, b, vec3( i, y, 0 ) );
      prev = b;
    }
  }

  // A 1 m box on the ground under a box `heavy` times as dense; watches the light one, then the
  // heavy one.
  inline void scene_ratio( sim &s, fp64 heavy, mem::arena_ref scratch ) {
    add_ground( s, scratch );
    s.watch[s.watch_count++] = add_body(
      s.w, make_box( vec3( 0, 0.5, 0 ), quat::identity(), vec3( 0.5, 0.5, 0.5 ) ), 1000, scratch
    );
    s.watch[s.watch_count++] = add_body(
      s.w, make_box( vec3( 0, 1.5, 0 ), quat::identity(), vec3( 0.5, 0.5, 0.5 ) ), 1000 * heavy,
      scratch
    );
  }

  // A box resting on a slope of `degrees`, both with friction `mu`, from rest; watches the box.
  // expected: the slide distance over `seconds` by the friction law (0 when mu holds it).
  inline void scene_slope( sim &s, fp64 degrees, fp64 mu, fp64 seconds, mem::arena_ref scratch ) {
    const fp64   a    = degrees * 3.14159265358979323846 / 180;
    const quat   tilt = quat::rotation_z( a );
    const vec3   n    = rotate( vec3( 0, 1, 0 ), tilt );
    const uint32 slope =
      add_body( s.w, make_box( -n * 0.5, tilt, vec3( 20, 0.5, 5 ) ), 0, scratch );
    const uint32 box =
      add_body( s.w, make_box( n * 0.5, tilt, vec3( 0.5, 0.5, 0.5 ) ), 1000, scratch );
    s.w.bodies[slope].friction = mu;
    s.w.bodies[box].friction   = mu;
    s.watch[s.watch_count++]   = box;
    const fp64 g               = len( s.w.gravity );
    const fp64 acc             = g * ( std::sin( a ) - mu * std::cos( a ) );
    s.expected                 = acc > 0 ? 0.5 * acc * seconds * seconds : 0;
  }

  // A ball (`ball`) or a box of 1 m dropped from 2 m onto the ground, restitution `e`; watches
  // it. expected: the bounce's height, e^2 times the drop.
  inline void scene_bounce( sim &s, bool ball, fp64 e, mem::arena_ref scratch ) {
    const uint32 g  = add_ground( s, scratch );
    const shape  sh = ball ? make_sphere( vec3( 0, 2.5, 0 ), 0.5 ) :
                             make_box( vec3( 0, 2.5, 0 ), quat::identity(), vec3( 0.5, 0.5, 0.5 ) );
    const uint32 b  = add_body( s.w, sh, 1000, scratch );
    s.w.bodies[b].restitution = e;
    s.w.bodies[g].restitution = 0;
    s.watch[s.watch_count++]  = b;
    s.expected                = e * e * 2;
  }
} // namespace solver
