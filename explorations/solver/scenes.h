#pragma once
#include "contacts.h"
#include "library.h"
#include "sleep.h"
#include "solve_step.h"
// The scenes of the solver plan's step 2 (decision 0.8), each a function that fills a
// simulation: the world, its joints and the bodies the measures watch.

namespace solver {
  // size=X: every length of the hull scenes times this (hulls, their unevenness, the ground, gaps),
  // gravity and the solvers' settings as they are. Times grow by its root, as falls do.
  inline fp64 scene_size = 1;

  inline fp64 scene_time() { return scene_size > 1 ? std::sqrt( scene_size ) : 1; }

  // A world being stepped: its settings, AVBD's memory, and the time spent.
  struct sim {
    world           w;
    contact_options contacts;
    solver_settings solver;
    avbd_state      avbd_carried;
    fp64            dt;
    uint32          steps;
    fp64            contact_seconds, solver_seconds;
    match_counts    matches; // over the steps counted (count_matches)
    bool            count_matches;
    bool            frozen;       // keep the contacts found so far, re-evaluated (refresh_contacts)
    bool            project_soft; // an experiment: overlaps projected apart before the soft step
    uint32          watch[64];    // the bodies the scene's measures read
    uint32          watch_count;
    fp64            expected; // a scene's expected value, where it has one
    sleep_options   sleep;    // off unless a scene turns it on
    // "library": the contacts found by styx::physics too and compared (library.h)
    std::shared_ptr<library_mirror> mirror;
    bool                            mirror_done = false; // something fell asleep
  };

  inline sim make_sim( uint32 bodies, uint32 contacts, manifold_kind kind, mem::arena_ref arena ) {
    sim s;
    s.w               = make_world( bodies, contacts, arena );
    s.contacts.kind   = kind;
    s.avbd_carried    = make_avbd_state( s.w, arena );
    s.dt              = 1.0 / 60;
    s.steps           = 0;
    s.contact_seconds = 0;
    s.solver_seconds  = 0;
    s.matches         = match_counts{ 0, 0 };
    s.count_matches   = false;
    s.frozen          = false;
    s.project_soft    = false;
    s.watch_count     = 0;
    s.expected        = 0;
    return s;
  }

  // For an experiment: the contacts' overlaps projected apart before the soft step, whose soft
  // contacts hold their load through the overlap, so it breaks them. Moves the manifolds' points.
  inline void project_before_soft( sim &s, mem::arena_ref scratch ) {
    const usize     mark   = scratch.pos();
    contact_set    &cs     = s.w.contacts;
    contact_points *points = scratch.push_array<contact_points>( cs.count + 1 );
    for( uint32 i = 0; i < cs.count; ++i ) {
      for( uint32 k = 0; k < cs.items[i].m.count; ++k ) {
        points[i].p[k] = cs.items[i].m.points[k];
      }
    }
    const project_options &o = s.solver.avbd.project;
    project_overlaps( s.w, points, nullptr, o.keep + s.solver.soft.slop, 0, o, s.dt, scratch );
    for( uint32 i = 0; i < cs.count; ++i ) {
      for( uint32 k = 0; k < cs.items[i].m.count; ++k ) {
        cs.items[i].m.points[k] = points[i].p[k];
      }
    }
    scratch.pop( scratch.pos() - mark );
  }

  // One frame: the contacts, waking, the solver's step, sleep.
  inline void step( sim &s, mem::arena_ref scratch ) {
    const int64  t0     = os::ticks();
    match_counts counts = { 0, 0 };
    if( s.frozen ) {
      refresh_contacts( s.w );
    } else {
      // the library sets the contacts of sleeping bodies aside
      for( uint32 i = 0; i < s.w.count && s.mirror != nullptr; ++i ) {
        if( s.w.bodies[i].asleep ) {
          s.mirror_done = true;
          s.mirror      = nullptr;
        }
      }
      const bool compared = compare_library && !s.mirror_done && has_library_options( s.contacts );
      if( compared && s.mirror == nullptr ) {
        s.mirror = std::make_shared<library_mirror>( s.w );
      }
      // the two take turns at going first, so that neither always finds the other's memory warm
      if( compared && s.steps % 2 == 0 ) {
        s.mirror->search( s.w, s.w.contacts, s.contacts, scratch );
      }
      const int64 before = os::ticks();
      counts             = find_contacts( s.w, s.contacts, scratch );
      if( compared ) {
        library_ticks_here += os::ticks() - before;
        if( s.steps % 2 != 0 ) {
          s.mirror->search( s.w, s.w.last_contacts, s.contacts, scratch );
        }
        s.mirror->compare( s.w );
      }
    }
    const int64   t1      = os::ticks();
    const uint32 *island  = nullptr;
    const usize   mark    = scratch.pos();
    const bool    slept   = s.mirror != nullptr && s.sleep.enabled && !s.frozen;
    const uint32 *island2 = nullptr;
    if( slept ) {
      s.mirror->copy( s.w );
      island2 = physics::wake_islands( s.mirror->w, scratch );
    }
    if( s.sleep.enabled ) {
      island = wake_islands( s.w, scratch );
    }
    if( slept ) {
      s.mirror->compare_sleep( s.w );
    }
    if( s.project_soft && s.solver.kind == solver_soft ) {
      project_before_soft( s, scratch );
    }
    const bool solved =
      s.mirror != nullptr && !s.frozen &&
      ( s.solver.kind == solver_soft ? !s.project_soft && has_library_soft_step( s.solver.soft ) :
                                       has_library_avbd( s.solver.avbd ) );
    if( solved && s.steps % 2 == 0 ) {
      s.mirror->solve( s.w, s.solver, s.dt, scratch );
    }
    // the library's step comes second every other time, so it starts from a copy
    const usize kept_at = scratch.pos();
    world       before  = s.w;
    if( solved && s.steps % 2 != 0 ) {
      before.bodies = scratch.push_array<body>( s.w.count + 1 );
      std::memcpy( before.bodies, s.w.bodies, s.w.count * sizeof( body ) );
      before.joints.items = scratch.push_array<joint>( s.w.joints.count );
      std::memcpy( before.joints.items, s.w.joints.items, s.w.joints.count * sizeof( joint ) );
    }
    const int64 solve_start = os::ticks();
    solve_step( s.w, s.avbd_carried, s.dt, s.solver, scratch );
    if( solved ) {
      solver_ticks_here += os::ticks() - solve_start;
      if( s.steps % 2 != 0 ) {
        s.mirror->solve( before, s.solver, s.dt, scratch );
      }
      s.mirror->compare_solved( s.w );
    }
    scratch.pop( scratch.pos() - kept_at );
    if( slept ) {
      s.mirror->copy( s.w );
      physics::sleep_options to;
      to.speed        = s.sleep.speed;
      to.time         = s.sleep.time;
      to.gentle_speed = 0; // islands sleep whole here
      physics::sleep_islands( s.mirror->w, island2, s.dt, to, scratch );
    }
    if( s.sleep.enabled ) {
      sleep_islands( s.w, island, s.dt, s.sleep, scratch );
    }
    if( slept ) {
      s.mirror->compare_sleep( s.w );
    }
    scratch.pop( scratch.pos() - mark );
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
      s.w,
      make_box(
        vec3( 0, -0.5 * scene_size, 0 ), quat::identity(), vec3( 50, 0.5, 50 ) * scene_size
      ),
      0, scratch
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
  // anchor and starting out level, so it swings; the last link `heavy` times the others' density;
  // with `hertz` above 0 the joints are springs of that frequency, critically damped.
  // Watches nothing: the measure is the joints' gaps.
  inline void scene_chain( sim &s, int links, fp64 heavy, mem::arena_ref scratch, fp64 hertz = 0 ) {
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
      if( hertz > 0 ) {
        add_spring( s.w, prev, b, vec3( i, y, 0 ), hertz, 1 );
      } else {
        add_joint( s.w, prev, b, vec3( i, y, 0 ) );
      }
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

  // A box of 1 m resting on the ground at x = -40, sent along x at `speed` m/s with friction `mu`;
  // watches it. expected: Coulomb's stopping distance, speed^2 / ( 2 mu g ).
  inline void scene_slide( sim &s, fp64 speed, fp64 mu, mem::arena_ref scratch ) {
    const uint32 g = add_ground( s, scratch );
    const uint32 b = add_body(
      s.w, make_box( vec3( -40, 0.5, 0 ), quat::identity(), vec3( 0.5, 0.5, 0.5 ) ), 1000, scratch
    );
    s.w.bodies[g].friction   = mu;
    s.w.bodies[b].friction   = mu;
    s.w.bodies[b].velocity   = vec3( speed, 0, 0 );
    s.watch[s.watch_count++] = b;
    s.expected               = speed * speed / ( 2 * mu * len( s.w.gravity ) );
  }

  // A 1 m box resting on the ground, spun about the vertical at `spin` rad/s with friction mu;
  // watches it. expected: the angle it turns before it stops, for friction at the face's four
  // corners (each at sqrt(2)/2 m from the centre): w^2 / ( 2 a ), a = 3 sqrt(2) mu g.
  inline void scene_whirl( sim &s, fp64 spin, fp64 mu, mem::arena_ref scratch ) {
    const uint32 g = add_ground( s, scratch );
    const uint32 b = add_body(
      s.w, make_box( vec3( 0, 0.5, 0 ), quat::identity(), vec3( 0.5, 0.5, 0.5 ) ), 1000, scratch
    );
    s.w.bodies[g].friction         = mu;
    s.w.bodies[b].friction         = mu;
    s.w.bodies[b].angular_velocity = vec3( 0, spin, 0 );
    s.watch[s.watch_count++]       = b;
    s.expected = spin * spin / ( 2 * 3 * std::sqrt( 2.0 ) * mu * len( s.w.gravity ) );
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

  // ---- Hulls: the shapes the cap manifold was built for ----

  // The hull kinds of explorations/manifold_cap, scaled to about 1 m: points on a sphere, on an
  // ellipsoid lying flat, a cloud in a cube, a box sampled on its faces with its corners off by up
  // to 1e-4 (so no point is a corner), and a 32-gon prism standing up. After them, apart from the
  // scenes that take every kind in turn: the sampled box with its points off by up to 1 mm (26
  // corners on average) and 4 mm (47), so a side is several faces nearly in a plane.
  enum hull_kind : uint32 {
    hull_sphere,
    hull_ellipsoid,
    hull_cloud,
    hull_noisy_box,
    hull_prism,
    hull_kind_count,
    hull_rough_box_1 = hull_kind_count,
    hull_rough_box_4
  };

  inline const char *hull_kind_name( hull_kind k ) {
    switch( k ) {
      case hull_sphere: {
        return "sphere 256";
      } break;
      case hull_ellipsoid: {
        return "ellipsoid 128";
      } break;
      case hull_cloud: {
        return "cube cloud";
      } break;
      case hull_noisy_box: {
        return "noisy box";
      } break;
      case hull_rough_box_1: {
        return "box, 1 mm rough";
      } break;
      case hull_rough_box_4: {
        return "box, 4 mm rough";
      } break;
      default: {
        return "prism 32";
      } break;
    }
  }

  inline vec3 random_unit( xor_shift::Rng32 &rng ) {
    for( ;; ) {
      const vec3 p( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
      if( dot( p, p ) <= 1 && dot( p, p ) > 1e-6 ) {
        return norm( p );
      }
    }
  }

  // The points of a hull of the kind; out holds at least 512.
  inline uint32 hull_points( hull_kind k, xor_shift::Rng32 &rng, vec3 *out ) {
    uint32 n = 0;
    switch( k ) {
      case hull_sphere: {
        for( ; n < 256; ++n ) {
          out[n] = random_unit( rng ) * 0.5;
        }
      } break;
      case hull_ellipsoid: {
        for( ; n < 128; ++n ) {
          const vec3 p = random_unit( rng );
          out[n]       = vec3( 0.5 * p.x, 0.15 * p.y, 0.3 * p.z );
        }
      } break;
      case hull_cloud: {
        for( ; n < 300; ++n ) {
          out[n] = vec3( rng.drand( -0.5, 0.5 ), rng.drand( -0.5, 0.5 ), rng.drand( -0.5, 0.5 ) );
        }
      } break;
      case hull_rough_box_1:
      case hull_rough_box_4:
      case hull_noisy_box: {
        const fp64 off = k == hull_noisy_box ? 1e-4 : k == hull_rough_box_1 ? 1e-3 : 4e-3;
        const vec3 half( 0.5, 0.2, 0.3 );
        for( int i = 0; i < 8; ++i ) {
          const vec3 c(
            i & 1 ? half.x : -half.x, i & 2 ? half.y : -half.y, i & 4 ? half.z : -half.z
          );
          out[n++] =
            c + vec3( rng.drand( -off, off ), rng.drand( -off, off ), rng.drand( -off, off ) );
        }
        for( int i = 0; i < 400; ++i ) {
          vec3 p(
            rng.drand( -half.x, half.x ), rng.drand( -half.y, half.y ), rng.drand( -half.z, half.z )
          );
          const int  ax = i % 3;
          const fp64 sg = ( i / 3 ) % 2 ? 1 : -1;
          const fp64 j  = rng.drand( -off, off );
          if( ax == 0 ) {
            p.x = sg * half.x + j;
          } else if( ax == 1 ) {
            p.y = sg * half.y + j;
          } else {
            p.z = sg * half.z + j;
          }
          out[n++] = p;
        }
      } break;
      default: {
        for( uint32 j = 0; j < 32; ++j ) {
          const fp64 a = 6.283185307179586 * j / 32;
          out[n++]     = vec3( 0.4 * std::cos( a ), -0.25, 0.4 * std::sin( a ) );
          out[n++]     = vec3( 0.4 * std::cos( a ), 0.25, 0.4 * std::sin( a ) );
        }
      } break;
    }
    return n;
  }

  // A hull of the kind, its centre of mass at the origin, built in arena; seed picks the points,
  // size what they are multiplied by.
  inline const hull_data *make_kind_hull(
    hull_kind k, uint32 seed, mem::arena_ref arena, mem::arena_ref scratch, fp64 size = scene_size
  ) {
    xor_shift::Rng32 rng( 0x9E3779B9u ^ ( seed * 2654435761u + uint32( k ) * 40503u ) );
    vec3             pts[512];
    const uint32     n = hull_points( k, rng, pts );
    for( uint32 i = 0; i < n; ++i ) {
      pts[i] = pts[i] * size;
    }
    return make_hull_data( pts, n, arena, scratch ).hull;
  }

  // The rotation by angle about the axis.
  inline quat turn( const vec3 &axis, fp64 angle ) {
    return quat( axis / len( axis ) * std::sin( angle / 2 ), std::cos( angle / 2 ) );
  }

  // The rotation that rests a hull on its stable face, the one whose plane is closest to the
  // centre of mass (the hull's origin), turned by yaw about the vertical after.
  inline quat resting_turn( const hull_data *h, fp64 yaw ) {
    uint32 best = 0;
    fp64   low  = 1e300;
    for( uint32 f = 0; f < h->face_count; ++f ) {
      const uint32 v = h->face_edges[2 * f];
      const fp64   d = dot( h->normals[f], vec3( h->x[v], h->y[v], h->z[v] ) );
      if( d < low ) {
        low  = d;
        best = f;
      }
    }
    const vec3 from = h->normals[best], to( 0, -1, 0 );
    const vec3 axis = cross( from, to );
    quat       down = quat::identity();
    if( len( axis ) > 1e-12 ) {
      down = turn( norm( axis ), std::atan2( len( axis ), dot( from, to ) ) );
    } else if( dot( from, to ) < 0 ) {
      down = turn( vec3( 1, 0, 0 ), 3.14159265358979323846 );
    }
    return quat::rotation_y( yaw ) * down;
  }

  // The lowest and highest y of a hull's vertices at a rotation.
  struct hull_span {
    fp64 low, high;
  };
  inline hull_span span_of( const hull_data *h, const quat &q ) {
    hull_span r = { 1e300, -1e300 };
    for( uint32 v = 0; v < h->vertex_count; ++v ) {
      const fp64 y = rotate( vec3( h->x[v], h->y[v], h->z[v] ), q ).y;
      r.low        = std::fmin( r.low, y );
      r.high       = std::fmax( r.high, y );
    }
    return r;
  }

  // `count` hulls of the kind stacked on the ground, each a new set of points resting on its
  // stable face, turned about the vertical by a few degrees from the one below; watches them
  // all, the top one first. Another `seed` gives other points.
  inline void scene_hull_stack(
    sim &s, hull_kind k, int count, mem::arena_ref arena, mem::arena_ref scratch, uint32 seed = 0
  ) {
    add_ground( s, scratch );
    fp64   base = 0;
    uint32 ids[64];
    for( int i = 0; i < count; ++i ) {
      const hull_data *h  = make_kind_hull( k, seed * 1000 + uint32( i ), arena, scratch );
      const quat       q  = resting_turn( h, 0.1 * i );
      const hull_span  sp = span_of( h, q );
      ids[i] = add_body( s.w, make_hull( vec3( 0, base - sp.low, 0 ), q, h ), 1000, scratch );
      base += sp.high - sp.low;
    }
    s.watch[s.watch_count++] = ids[count - 1];
    for( int i = 0; i < count - 1; ++i ) {
      s.watch[s.watch_count++] = ids[i];
    }
  }

  // `count` hulls of the kind side by side on the ground, each a new set of points on its stable
  // face at a random turn about the vertical, dropped from 1 cm; watches them all.
  // Another `seed` gives other points and turns.
  inline void scene_hull_row(
    sim &s, hull_kind k, int count, mem::arena_ref arena, mem::arena_ref scratch, uint32 seed = 0
  ) {
    add_ground( s, scratch );
    xor_shift::Rng32 rng( 12345u + uint32( k ) + seed * 1000 );
    for( int i = 0; i < count; ++i ) {
      const hull_data *h  = make_kind_hull( k, seed * 1000 + uint32( 100 + i ), arena, scratch );
      const quat       q  = resting_turn( h, rng.drand( 0, 6.283185307179586 ) );
      const hull_span  sp = span_of( h, q );
      s.watch[s.watch_count++] = add_body(
        s.w,
        make_hull(
          vec3( 1.5 * ( i - 0.5 * ( count - 1 ) ) * scene_size, 0.01 * scene_size - sp.low, 0 ), q,
          h
        ),
        1000, scratch
      );
    }
  }

  // What a tall stack is made of.
  enum tall_kind : uint32 {
    tall_exact,   // 1 m boxes exactly on top of each other
    tall_placed,  // the same, each up to 1 cm and 0.05 radians off
    tall_noisy,   // noisy box hulls, 1 x 0.4 x 0.6 m, each as far off
    tall_rough_1, // the same with sides uneven by 1 mm
    tall_rough_4, // and by 4 mm
  };

  // The hulls of a stack of hulls: tall_noisy and on.
  inline hull_kind tall_hull( tall_kind t ) {
    return t == tall_rough_1 ? hull_rough_box_1 :
           t == tall_rough_4 ? hull_rough_box_4 :
                               hull_noisy_box;
  }

  // `count` boxes on top of each other; body i + 1 is the i-th from the ground.
  inline void scene_tall(
    sim &s, tall_kind kind, uint32 count, mem::arena_ref arena, mem::arena_ref scratch, uint32 seed
  ) {
    add_ground( s, scratch );
    xor_shift::Rng32 rng( 98765u + seed * 1000 );
    fp64             base = 0;
    for( uint32 i = 0; i < count; ++i ) {
      vec3 at( 0, 0, 0 );
      fp64 yaw = 0;
      if( kind != tall_exact ) {
        at  = vec3( rng.drand( -0.01, 0.01 ), 0, rng.drand( -0.01, 0.01 ) ) * scene_size;
        yaw = rng.drand( -0.05, 0.05 );
      }
      if( kind >= tall_noisy ) {
        const hull_data *h  = make_kind_hull( tall_hull( kind ), seed * 1000 + i, arena, scratch );
        const quat       q  = resting_turn( h, yaw );
        const hull_span  sp = span_of( h, q );
        at.y                = base - sp.low;
        base += sp.high - sp.low;
        add_body( s.w, make_hull( at, q, h ), 1000, scratch );
      } else {
        at.y = ( 0.5 + i ) * scene_size;
        add_body(
          s.w, make_box( at, quat::rotation_y( yaw ), vec3( 0.5, 0.5, 0.5 ) * scene_size ), 1000,
          scratch
        );
      }
    }
  }

  // 48 hulls of every kind in turn, each a new set of points at a random turn, dropped in three
  // layers into a pit with walls, so they come to rest against each other in any way they fall.
  // With `rough` they are the rough boxes, of 1 and 4 mm in turn.
  inline void scene_hull_pit(
    sim &s, mem::arena_ref arena, mem::arena_ref scratch, uint32 seed = 0, bool rough = false
  ) {
    add_ground( s, scratch );
    const fp64 half = 2.6;
    for( int i = 0; i < 4; ++i ) {
      const fp64 side = i & 1 ? half + 0.5 : -half - 0.5;
      const vec3 at   = i < 2 ? vec3( side, 2.5, 0 ) : vec3( 0, 2.5, side );
      const vec3 size = i < 2 ? vec3( 0.5, 2.5, half + 1 ) : vec3( half + 1, 2.5, 0.5 );
      add_body( s.w, make_box( at * scene_size, quat::identity(), size * scene_size ), 0, scratch );
    }
    xor_shift::Rng32 rng( 54321u + seed * 1000 );
    for( uint32 i = 0; i < 48; ++i ) {
      const hull_kind k =
        rough ? hull_kind( hull_rough_box_1 + i % 2 ) : hull_kind( i % hull_kind_count );
      const hull_data *h    = make_kind_hull( k, seed * 1000 + 200 + i, arena, scratch );
      const vec3       axis = random_unit( rng );
      const vec3 at( -1.8 + 1.2 * ( i % 4 ), 1 + 1.2 * ( i / 16 ), -1.8 + 1.2 * ( ( i / 4 ) % 4 ) );
      add_body(
        s.w, make_hull( at * scene_size, turn( axis, rng.drand( 0, 6.283185307179586 ) ), h ), 1000,
        scratch
      );
    }
  }

  // A 4 mm rough box of scene_size resting on the ground, or with `under` on 6 hulls of 1 m, and
  // 20 hulls of 1 m of every kind dropped on its middle from 0.5 m; watches the small ones on it.
  // The large box's unevenness grows with it: 4 mm times scene_size.
  inline void scene_size_mix(
    sim &s, mem::arena_ref arena, mem::arena_ref scratch, uint32 seed = 0, bool under = false
  ) {
    add_ground( s, scratch );
    xor_shift::Rng32 rng( 24680u + seed * 1000 );
    fp64             base = 0;
    if( under ) {
      for( uint32 i = 0; i < 6; ++i ) {
        const hull_data *h =
          make_kind_hull( hull_noisy_box, seed * 1000 + 300 + i, arena, scratch, 1 );
        const quat      q  = resting_turn( h, rng.drand( 0, 6.283185307179586 ) );
        const hull_span sp = span_of( h, q );
        const vec3      at( ( fp64( i % 3 ) - 1 ) * 0.35, 0, ( fp64( i / 3 ) - 0.5 ) * 0.4 );
        add_body(
          s.w, make_hull( vec3( at.x * scene_size, -sp.low, at.z * scene_size ), q, h ), 1000,
          scratch
        );
        base = std::fmax( base, sp.high - sp.low );
      }
    }
    const hull_data *big = make_kind_hull( hull_rough_box_4, seed * 1000 + 299, arena, scratch );
    const quat       lie = resting_turn( big, 0.3 );
    const hull_span  sp  = span_of( big, lie );
    add_body( s.w, make_hull( vec3( 0, base - sp.low, 0 ), lie, big ), 1000, scratch );
    for( uint32 i = 0; i < 20; ++i ) {
      const hull_data *h = make_kind_hull(
        hull_kind( i % hull_kind_count ), seed * 1000 + 310 + i, arena, scratch, 1
      );
      const vec3 at(
        ( fp64( i % 5 ) - 2 ) * 1.3, base + sp.high - sp.low + 1, ( fp64( i / 5 ) - 1.5 ) * 1.3
      );
      s.watch[s.watch_count++] = add_body(
        s.w, make_hull( at, turn( random_unit( rng ), rng.drand( 0, 6.283185307179586 ) ), h ),
        1000, scratch
      );
    }
  }

  // ---- Rolling balls ----

  // A ball of radius 0.5 m: a sphere (a point with a radius), or with `ellipsoid` a round
  // ellipsoid, which takes the general convex path and so the cap manifold's patch.
  inline shape make_ball( const vec3 &position, bool ellipsoid ) {
    return ellipsoid ? make_ellipsoid( position, quat::identity(), vec3( 0.5, 0.5, 0.5 ), 0 ) :
                       make_sphere( position, 0.5 );
  }

  // The ball resting on a slope of `degrees` with friction mu, from rest; watches it. expected:
  // the distance it rolls in `seconds` without slipping, a = g sin / ( 1 + I / ( m r^2 ) ) from its
  // own inertia.
  inline void scene_roll_slope(
    sim &s, bool ellipsoid, fp64 degrees, fp64 mu, fp64 seconds, mem::arena_ref scratch
  ) {
    const fp64   a    = degrees * 3.14159265358979323846 / 180;
    const quat   tilt = quat::rotation_z( a );
    const vec3   n    = rotate( vec3( 0, 1, 0 ), tilt );
    const uint32 slope =
      add_body( s.w, make_box( -n * 0.5, tilt, vec3( 20, 0.5, 5 ) ), 0, scratch );
    const fp64   r             = 0.5;
    const uint32 ball          = add_body( s.w, make_ball( n * r, ellipsoid ), 1000, scratch );
    s.w.bodies[slope].friction = mu;
    s.w.bodies[ball].friction  = mu;
    s.watch[s.watch_count++]   = ball;
    const body &b              = s.w.bodies[ball];
    const fp64  m              = 1 / b.inverse_mass;
    const fp64  acc =
      len( s.w.gravity ) * std::sin( a ) / ( 1 + b.inertia_local( 2, 2 ) / ( m * r * r ) );
    s.expected = 0.5 * acc * seconds * seconds;
  }

  // The same ball rolling along the ground at `speed` m/s from x = -20, spinning to match;
  // watches it. expected: its radius, for the slip.
  inline void scene_roll_flat( sim &s, bool ellipsoid, fp64 speed, mem::arena_ref scratch ) {
    add_ground( s, scratch );
    const fp64   r    = 0.5;
    const uint32 ball = add_body( s.w, make_ball( vec3( -20, r, 0 ), ellipsoid ), 1000, scratch );
    s.w.bodies[ball].velocity         = vec3( speed, 0, 0 );
    s.w.bodies[ball].angular_velocity = vec3( 0, 0, -speed / r );
    s.watch[s.watch_count++]          = ball;
    s.expected                        = r;
  }

  // ---- Hinges ----

  // A bar of 1 m (0.2 m thick) hinged at one end to a static post about z, released level, so
  // it swings down into a limit stop at -`limit` degrees (down is -90), or with `limit` 0 swings
  // freely; watches it.
  inline void scene_pendulum( sim &s, fp64 limit, mem::arena_ref scratch ) {
    const fp64   pi   = 3.14159265358979323846;
    const uint32 post = add_body( s.w, make_sphere( vec3( 0, 5, 0 ), 0.05 ), 0, scratch );
    const uint32 bar  = add_body(
      s.w, make_box( vec3( 0.5, 5, 0 ), quat::identity(), vec3( 0.5, 0.1, 0.1 ) ), 1000, scratch
    );
    s.w.bodies[post].group = 1;
    s.w.bodies[bar].group  = 1;
    add_hinge( s.w, post, bar, vec3( 0, 5, 0 ), vec3( 0, 0, 1 ), limit > 0, -limit * pi / 180, pi );
    s.watch[s.watch_count++] = bar;
  }

  // A door of `panels` panels, each 1 m wide, 2 m tall and 0.1 m thick, in a row along x, hinged
  // to each other and the first to a static post about vertical axes, each hinge held within
  // +-`limit` degrees; the last panel pushed sideways at `push` m/s. Gravity loads the hinges
  // across their axes. Watches the last panel.
  inline void scene_door( sim &s, int panels, fp64 limit, fp64 push, mem::arena_ref scratch ) {
    const fp64   pi        = 3.14159265358979323846;
    const fp64   l         = limit * pi / 180;
    const uint32 post      = add_body( s.w, make_sphere( vec3( 0, 2, 0 ), 0.05 ), 0, scratch );
    s.w.bodies[post].group = 1;
    uint32 prev            = post;
    for( int i = 0; i < panels; ++i ) {
      const uint32 b = add_body(
        s.w, make_box( vec3( 0.5 + i, 2, 0 ), quat::identity(), vec3( 0.5, 1, 0.05 ) ), 1000,
        scratch
      );
      s.w.bodies[b].group = 1;
      add_hinge( s.w, prev, b, vec3( i, 2, 0 ), vec3( 0, 1, 0 ), true, -l, l );
      prev = b;
    }
    s.w.bodies[prev].velocity = vec3( 0, 0, push );
    s.watch[s.watch_count++]  = prev;
  }

  // ---- Springs ----

  // A ball of radius 0.25 m hung from a static anchor at its centre by a spring of `hertz` and
  // damping ratio `zeta`, released at rest there, so it drops and rings about g / w^2 below.
  // Watches the ball.
  inline void scene_spring( sim &s, fp64 hertz, fp64 zeta, mem::arena_ref scratch ) {
    const uint32 anchor = add_body( s.w, make_sphere( vec3( 0, 10, 0 ), 0.05 ), 0, scratch );
    const uint32 ball   = add_body( s.w, make_sphere( vec3( 0, 10, 0 ), 0.25 ), 1000, scratch );
    s.w.bodies[anchor].group = 1;
    s.w.bodies[ball].group   = 1;
    add_spring( s.w, anchor, ball, vec3( 0, 10, 0 ), hertz, zeta );
    s.watch[s.watch_count++] = ball;
  }

  // ---- Sleep ----

  // Four piles of five boxes of 1 m, 4 m apart, and a box held asleep 1 m above the first pile
  // (woken by the run to drop on it); sleep on. Watches each pile's boxes, bottom up, then the
  // dropped box.
  inline void scene_piles( sim &s, mem::arena_ref scratch ) {
    add_ground( s, scratch );
    s.sleep.enabled = true;
    for( int p = 0; p < 4; ++p ) {
      for( int k = 0; k < 5; ++k ) {
        const uint32 b = add_body(
          s.w, make_box( vec3( -6 + 4 * p, 0.5 + k, 0 ), quat::identity(), vec3( 0.5, 0.5, 0.5 ) ),
          1000, scratch
        );
        s.watch[s.watch_count++] = b;
      }
    }
    const uint32 drop = add_body(
      s.w, make_box( vec3( -6, 6.5, 0 ), quat::identity(), vec3( 0.5, 0.5, 0.5 ) ), 1000, scratch
    );
    sleep_body( s.w.bodies[drop] );
    s.watch[s.watch_count++] = drop;
  }
} // namespace solver
