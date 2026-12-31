// The demo scenes at a larger scale: included by simulation.cpp after threaded.h.
//
// physics-scenes: scenes like those in explorations/scenes, with thousands of bodies instead of
// hundreds, for the time that the search for pairs takes in a world more like a game's than the
// storm is. Whole steps are taken with the soft step, and with sleep but in the rubble.
//   houses: 16 brick houses, each with a ball on a chain that swings into it
//   dominoes: 16 pairs of rows in spirals, 300 dominoes in each pair
//   hills: 40 trucks with crates drive over 8,800 static hulls
//   landslide: 4,000 rocks behind a gate on a slope with posts, and crates below
//   stairs: 200 figures of 11 bodies thrown down a flight of stairs
//   mixers: 16 crosses that spin, a column of 240 blocks and rocks falling on each
//   rubble: a disc of 4,000 rocks that is drawn together
//   pyramid: 4,900 boxes in a square pyramid, put down with gaps between them. They settle, fall
//     asleep, and are blown up from inside after 8 s; each of the three has rows of its own
//
// Rows, in ns per body and step, static ones too: the search for pairs with the boxes it needs, its
// longest step, the search for contacts, sleep and seams (islands, falling asleep and
// drop_covered_contacts), and the solver. Each step's time is the shortest of the runs, as all runs
// take the same steps. "alone" is without a pool. A note says when the bodies ended elsewhere than
// that, when one is nowhere, or when the pyramid never fell asleep.
#pragma once

static const fp64 SCENES_PI = 3.14159265358979323846;

struct ScenesWorld : PhysicsWorld {
  const geometric::hull_data *rock[12]; // shared by all rocks
  physics::body_id            gate;     // removed at the scene's event, where it has one
  bool                        gated;
  bool                        charged; // blown up at the event
  fp64                        pull;    // 1/s^2: towards the middle, for each metre from it
  uint32                      group;

  explicit ScenesWorld( CrowdArenas &a )
  : PhysicsWorld( 16000, 4000, a.memory, a.scratch, a.contacts_a, a.contacts_b, a.resting ), gate{},
    gated( false ), charged( false ), pull( 0 ), group( 0 ) {
    for( const geometric::hull_data *&r : rock ) {
      vec3 points[14];
      for( vec3 &p : points ) {
        do {
          p.x = rng.drand( -1, 1 );
          p.y = rng.drand( -1, 1 );
          p.z = rng.drand( -1, 1 );
        } while( len( p ) < 0.1 || len( p ) > 1 );
        p = p * ( rng.drand( 0.42, 0.55 ) / len( p ) );
      }
      r = geometric::make_hull_data( points, 14, arena, scratch ).hull;
    }
  }

  physics::body_id box( const vec3 &p, const quat &q, const vec3 &half, fp64 density ) {
    return add( geometric::make_box( p, q, half ), density );
  }
  physics::body_id box( const vec3 &p, const vec3 &half, fp64 density ) {
    return box( p, quat::identity(), half, density );
  }
  physics::body_id stone( const vec3 &p, const quat &q, uint32 kind, fp64 density ) {
    return add( geometric::make_hull( p, q, rock[kind % 12] ), density );
  }
  void floor( fp64 half ) { box( vec3( 0, -1, 0 ), vec3( half, 1, half ), 0 ); }
  // A motor on a hinge about `axis`, with the torque that brings b alone to `speed` in a while.
  physics::joint &motor(
    physics::body_id a, physics::body_id b, const vec3 &p, const vec3 &axis, fp64 speed, fp64 most
  ) {
    physics::joint &j = *physics::find_joint( w, physics::add_hinge( w, a, b, p, axis ) );
    j.motor_speed     = speed;
    j.friction        = most * dot( j.axis_b, w.bodies[j.b].inertia_local * j.axis_b );
    return j;
  }
  void bend(
    physics::body_id a, physics::body_id b, const vec3 &p, const vec3 &axis, fp64 lower, fp64 upper
  ) {
    physics::joint &j = *physics::find_joint( w, physics::add_hinge( w, a, b, p, axis ) );
    j.limit           = true;
    j.lower           = lower;
    j.upper           = upper;
    j.friction        = 3;
  }
  void socket(
    physics::body_id a, physics::body_id b, const vec3 &p, const vec3 &axis, fp64 tilt
  ) {
    physics::joint &j = *physics::find_joint( w, physics::add_ball( w, a, b, p, axis, axis ) );
    j.limit = j.tilt_limit = true;
    j.lower                = -1;
    j.upper                = 1;
    j.most_tilt            = tilt;
    j.friction             = 5;
  }
};

static void build_houses( ScenesWorld &s ) {
  s.floor( 100 );
  for( uint32 n = 0; n < 16; ++n ) {
    const vec3 at( 30.0 * ( n % 4 ) - 45, 0, 20.0 * ( n / 4 ) - 30 );
    for( uint32 c = 0; c < 16; ++c ) { // courses of bricks, a floor of planks on each eight
      const fp64   y     = 0.25 + 0.5 * c + 0.2 * ( c / 8 );
      const uint32 odd   = c % 2;
      const fp64   sides = odd == 1 ? 2.0 : 1.5;
      for( int32 wall = -1; wall <= 1; wall += 2 ) {
        for( uint32 i = 0; i < 6 - odd; ++i ) {
          const vec3 p( i - ( odd == 1 ? 2.0 : 2.5 ), y, 2.25 * wall );
          s.box( at + p, vec3( 0.5, 0.25, 0.25 ), 1800 );
        }
        for( uint32 i = 0; i < 4 + odd; ++i ) {
          s.box( at + vec3( 2.75 * wall, y, i - sides ), vec3( 0.25, 0.25, 0.5 ), 1800 );
        }
      }
      for( uint32 i = 0; i < ( c % 8 == 7 ? 6u : 0u ); ++i ) {
        s.box( at + vec3( i - 2.5, y + 0.35, 0 ), vec3( 0.49, 0.1, 2.5 ), 600 );
      }
    }
    const vec3       hook = at + vec3( -4.2, 13, 0.4 ), down( -1, 0, 0 );
    physics::body_id last = s.hook( hook );
    s.at( last ).group    = ++s.group;
    for( uint32 i = 0; i <= 8; ++i ) {
      const physics::body_id next =
        i == 8 ? s.add( geometric::make_sphere( hook + down * 8.9, 0.9 ), 8000 ) :
                 s.add(
                   geometric::make_segment(
                     hook + down * ( i + 0.5 ), quat::rotation_z( SCENES_PI / 2 ), 0.4, 0.1
                   ),
                   7800
                 );
      s.at( next ).group = s.group;
      physics::add_ball( s.w, last, next, hook + down * fp64( i ) );
      last = next;
    }
  }
}

static void build_dominoes( ScenesWorld &s ) {
  s.floor( 100 );
  s.w.bodies[0].friction = 0.2;
  for( uint32 arm = 0; arm < 32; ++arm ) {
    const vec3 middle( 26.0 * ( arm / 2 % 4 ) - 39, 0.5, 26.0 * ( arm / 8 ) - 39 );
    fp64       angle = 2.2;
    for( uint32 i = 0; i < 150; ++i ) {
      const fp64     r = 1.5 * angle / SCENES_PI, turn = angle + ( arm % 2 ) * SCENES_PI;
      const vec3     out( std::cos( turn ), 0, std::sin( turn ) );
      const vec3     ahead = norm( vec3( -out.z, 0, out.x ) + out * ( 1.5 / SCENES_PI / r ) );
      const quat     q     = quat::rotation_y( std::atan2( -ahead.z, ahead.x ) );
      physics::body &b     = s.at( s.box( middle + out * r, q, vec3( 0.08, 0.5, 0.25 ), 700 ) );
      b.friction           = 0.2;
      b.velocity           = ahead * ( i == 0 ? 1.0 : 0.0 ); // tips over
      b.angular_velocity   = cross( vec3( 0, 1, 0 ), b.velocity ) * 2;
      angle += 0.55 / r;
    }
  }
}

static fp64 hill_at( fp64 x, fp64 z ) {
  const fp64 in = x < 4 ? 0 : x < 14 ? ( x - 4 ) / 10 : 1; // level where the trucks start
  return in * ( 0.75 * std::sin( 0.55 * x + 0.25 * z ) + 0.3 * std::sin( 1.1 * z + 0.3 * x ) +
                0.25 * std::sin( 1.5 * x - 0.6 * z ) );
}
static void build_hills( ScenesWorld &s ) {
  s.box( vec3( 31, -3.5, 0 ), vec3( 90, 0.5, 130 ), 0 ); // for what falls off the edge
  for( uint32 i = 0; i < 8800; ++i ) {
    const fp64 x = i / 2 % 44 * 2.0 - 8, z = i / 88 * 2.0 - 100;
    const vec2 corner[4] =
      { vec2( x, z ), vec2( x + 2, z ), vec2( x + 2, z + 2 ), vec2( x, z + 2 ) };
    vec3 points[6];
    for( uint32 j = 0; j < 3; ++j ) {
      const vec2 c      = corner[j == 0 ? 0 : j + i % 2];
      points[2 * j]     = vec3( c.x, hill_at( c.x, c.y ), c.y );
      points[2 * j + 1] = vec3( c.x, -3, c.y );
    }
    const geometric::hull_data_placed h =
      geometric::make_hull_data( points, 6, s.arena, s.scratch );
    s.add( geometric::make_hull( h.centroid, quat::identity(), h.hull ), 0 );
  }
  for( uint32 n = 0; n < 40; ++n ) {
    const vec3             c( n % 3 * -1.5, 1, 4.8 * n - 94 );
    const physics::body_id chassis = s.box( c, vec3( 2.2, 0.15, 0.8 ), 1200 );
    s.at( chassis ).group          = ++s.group;
    for( uint32 i = 0; i < 4; ++i ) { // on springs, each with a motor
      const vec3             hub = c + vec3( i < 2 ? 1.5 : -1.5, -0.48, i % 2 == 0 ? 1.0 : -1.0 );
      const physics::body_id wheel =
        s.add( geometric::make_cylinder( hub, quat::rotation_x( SCENES_PI / 2 ), 0.15, 0.5 ), 500 );
      s.at( wheel ).group    = s.group;
      s.at( wheel ).friction = 1.2;
      physics::joint &j      = s.motor( chassis, wheel, hub, vec3( 0, 0, 1 ), -10, 100 );
      j.hertz                = 5;
      j.damping_ratio        = 1;
    }
    for( uint32 i = 0; i < 8; ++i ) {
      s.box( c + vec3( 0.7 * ( i % 4 ) - 1, 0.44, i / 4 * 0.7 - 0.35 ), vec3( 0.28 ), 300 );
    }
  }
}

static void build_landslide( ScenesWorld &s ) {
  s.floor( 150 );
  const quat tilt = quat::rotation_z( -SCENES_PI / 5 );
  const vec3 middle( 0, 12, 0 );
  s.box( middle, tilt, vec3( 18, 0.5, 48 ), 0 );
  for( int32 side = -1; side <= 1; side += 2 ) {
    s.box( middle + rotate( vec3( 0, 2, 48.3 * side ), tilt ), tilt, vec3( 18, 2.5, 0.3 ), 0 );
  }
  s.box( middle + rotate( vec3( -17.7, 2.5, 0 ), tilt ), tilt, vec3( 0.3, 2, 48 ), 0 );
  for( uint32 i = 0; i < 72; ++i ) {
    const vec3 p( 3.0 * ( i / 24 ), 1.5, ( i % 24 ) * 4.0 - 47 + 2 * ( i / 24 % 2 ) );
    s.add( geometric::make_cylinder( middle + rotate( p, tilt ), tilt, 1, 0.25 ), 0 );
  }
  s.gate  = s.box( middle + rotate( vec3( -5, 3, 0 ), tilt ), tilt, vec3( 0.2, 2.5, 48 ), 0 );
  s.gated = true;
  for( uint32 i = 0; i < 4000; ++i ) {
    const vec3 p( -16.5 + 1.02 * ( i % 11 ), 1.1 + 1.05 * ( i / 1001 ), i / 11 % 91 * 1.04 - 46.8 );
    const vec3 at = middle + rotate( p, tilt );
    if( i % 7 == 6 ) {
      s.add( geometric::make_sphere( at, 0.42 ), 2500 );
    } else {
      s.stone( at, tilt, i, 2500 );
    }
  }
  for( uint32 i = 0; i < 384; ++i ) {
    s.box( vec3( 22, 0.5 + i / 96, i % 96 * 1.02 - 48.5 ), vec3( 0.5 ), 300 );
  }
}

// 11 capsules, the pelvis at p.
static void add_figure( ScenesWorld &s, const vec3 &p, const vec3 &velocity ) {
  const quat             up = quat::identity(), lying = quat::rotation_x( SCENES_PI / 2 );
  const vec3             y( 0, 1, 0 ), across( 0, 0, 1 );
  const uint32           first  = s.w.body_count;
  const physics::body_id pelvis = s.add( geometric::make_segment( p, lying, 0.09, 0.12 ) );
  const physics::body_id chest  = s.add( geometric::make_segment( p + y * 0.38, up, 0.14, 0.15 ) );
  const physics::body_id head   = s.add( geometric::make_sphere( p + y * 0.85, 0.13 ) );
  s.socket( pelvis, chest, p + y * 0.14, y, 0.7 );
  s.socket( chest, head, p + y * 0.7, y, 0.9 );
  for( int32 side = -1; side <= 1; side += 2 ) {
    const vec3             shoulder = p + y * 0.55 + across * ( 0.22 * side );
    const vec3             hip      = p - y * 0.08 + across * ( 0.11 * side );
    const physics::body_id upper =
      s.add( geometric::make_segment( shoulder - y * 0.14, up, 0.11, 0.05 ) );
    const physics::body_id lower =
      s.add( geometric::make_segment( shoulder - y * 0.42, up, 0.1, 0.045 ) );
    const physics::body_id thigh =
      s.add( geometric::make_segment( hip - y * 0.2, up, 0.14, 0.075 ) );
    const physics::body_id shin = s.add( geometric::make_segment( hip - y * 0.6, up, 0.16, 0.06 ) );
    s.socket( chest, upper, shoulder, -y, 1.7 );
    s.bend( upper, lower, shoulder - y * 0.28, across, 0, 2.4 );
    s.socket( pelvis, thigh, hip, -y, 1.1 );
    s.bend( thigh, shin, hip - y * 0.4, across, -2.4, 0 );
  }
  ++s.group;
  for( uint32 i = first; i < s.w.body_count; ++i ) {
    s.w.bodies[i].group    = s.group;
    s.w.bodies[i].velocity = velocity;
  }
}
static void build_stairs( ScenesWorld &s ) {
  s.floor( 100 );
  s.box( vec3( -4, 3.2, 0 ), vec3( 4, 3.2, 50 ), 0 );
  for( uint32 i = 1; i < 16; ++i ) {
    const fp64 half = ( 16 - i ) * 0.2;
    s.box( vec3( 0.6 * i - 0.3, half, 0 ), vec3( 0.3, half, 50 ), 0 );
  }
  for( uint32 i = 0; i < 200; ++i ) {
    const uint32 row  = i / 50;
    const fp64   push = 4 + row;
    const vec3   p( -0.8 - 1.4 * row, 7.4, 1.9 * ( i % 50 ) - 46.5 + 0.3 * ( row % 2 ) );
    const fp64   x = s.rng.drand( push, push + 2 ), up = s.rng.drand( 0, 2 );
    add_figure( s, p, vec3( x, up, s.rng.drand( -0.3, 0.3 ) ) );
  }
}

static void build_mixers( ScenesWorld &s ) {
  s.floor( 100 );
  for( uint32 n = 0; n < 16; ++n ) {
    const vec3             at( 24.0 * ( n % 4 ) - 36, 0, 24.0 * ( n / 4 ) - 36 );
    const vec3             hub  = at + vec3( 0, 0.45, 0 ), y( 0, 1, 0 );
    const physics::body_id post = s.hook( hub );
    geometric::shape       bars[3]; // the one across in two, as what overlaps would weigh twice
    bars[0] = geometric::make_box( hub, quat::identity(), vec3( 2.6, 0.35, 0.2 ) );
    for( uint32 i = 0; i < 2; ++i ) {
      const vec3 beside = hub + vec3( 0, 0, i == 0 ? 1.4 : -1.4 );
      bars[1 + i]       = geometric::make_box( beside, quat::identity(), vec3( 0.2, 0.35, 1.2 ) );
    }
    const physics::body_id cross =
      s.add( geometric::make_combined( bars, 3, s.arena, s.scratch ), 1500 );
    s.at( post ).group = s.at( cross ).group = ++s.group;
    s.motor( post, cross, hub, y, 3, 30 );
    for( uint32 i = 0; i < 240; ++i ) {
      const vec3 p =
        at + vec3( 0.8 * ( i % 4 ) - 1.2, 1.8 + 0.8 * ( i / 16 ), 0.8 * ( i / 4 % 4 ) - 1.2 );
      if( i % 3 == 2 ) {
        s.stone( p, quat::identity(), i, 800 );
      } else {
        s.box( p, i % 3 == 0 ? vec3( 0.25, 0.3, 0.2 ) : vec3( 0.32, 0.12, 0.32 ), 800 );
      }
    }
  }
}

static void build_rubble( ScenesWorld &s ) {
  s.w.gravity     = vec3( 0, 0, 0 );
  const fp64 wide = 60, high = 15;
  while( s.w.body_count < 4000 ) {
    const fp64 x = s.rng.drand( -wide, wide ), y = s.rng.drand( -high, high );
    const vec3 p( x, y, s.rng.drand( -wide, wide ) );
    bool       fits = ( p.x * p.x + p.z * p.z ) / ( wide * wide ) + y * y / ( high * high ) < 1;
    for( uint32 i = 0; i < s.w.body_count && fits; ++i ) {
      fits = len( s.w.bodies[i].position - p ) > 1.3;
    }
    if( fits ) {
      const uint32 i = s.w.body_count;
      s.stone( p, quat::identity(), i, 2500 );
      s.w.bodies[i].velocity = vec3( p.z, 0, -p.x ) * 0.06 + vec3( 0, s.rng.drand( -0.4, 0.4 ), 0 );
    }
  }
  s.pull = 0.02;
}

static void build_great_pyramid( ScenesWorld &s ) {
  s.floor( 300 );
  for( uint32 row = 0; row < 24; ++row ) {
    const uint32 wide = 24 - row;
    for( uint32 i = 0; i < wide * wide; ++i ) {
      const fp64 half = ( wide - 1 ) * 0.5, x = i % wide - half, z = i / wide - half;
      const vec3 off( s.rng.drand( -0.02, 0.02 ), 0, s.rng.drand( -0.02, 0.02 ) );
      const quat turn = quat::rotation_y( s.rng.drand( -0.03, 0.03 ) );
      s.box( vec3( 1.1 * x, 0.51 + 1.02 * row, 1.1 * z ) + off, turn, vec3( 0.5 ), 1000 );
    }
  }
  s.charged = true;
}
// A blast low in the middle: away from it, at up to 60 m/s.
static void blow_up( ScenesWorld &s ) {
  for( uint32 i = 1; i < s.w.body_count; ++i ) {
    const vec3 d = s.w.bodies[i].position - vec3( 0.3, 2, 0.2 );
    physics::wake( s.w, physics::id_of_body( s.w, i ) );
    s.w.bodies[i].velocity += d * ( 60 / ( len( d ) * ( 1 + dot( d, d ) / 25 ) ) );
  }
}

struct BenchScene {
  const char *name;
  uint32      steps;
  void ( *build )( ScenesWorld & );
  uint32 event;  // the step before which the gate goes or the blast comes
  bool   asleep; // all falls asleep before that: rows for the steps until then, asleep and after
};
static const BenchScene BENCH_SCENES[] = {
  { "houses", 360, build_houses, 0, false }, { "dominoes", 900, build_dominoes, 0, false },
  { "hills", 600, build_hills, 0, false },   { "landslide", 480, build_landslide, 60, false },
  { "stairs", 480, build_stairs, 0, false }, { "mixers", 420, build_mixers, 0, false },
  { "rubble", 900, build_rubble, 0, false }, { "pyramid", 680, build_great_pyramid, 500, true },
};

enum scene_part : uint32 { scene_pairs, scene_contacts, scene_sleep, scene_solver, scene_parts };
struct SceneStep {
  fp64 spent[scene_parts]; // s
};

// Runs a scene once, and brings `best`, the shortest time of each part of each step, up to date.
// Returns the middle of all bodies at the end, and the first step before the event with all asleep.
struct SceneEnd {
  vec3   middle;
  uint32 slept;
};
static SceneEnd time_scene(
  CrowdArenas &arenas, const BenchScene &scene, thr::worker *me, SceneStep *best, uint32 &bodies
) {
  arenas.reset();
  ScenesWorld s( arenas );
  scene.build( s );
  bodies = s.w.body_count;
  physics::step_options o;
  o.sleep.enabled        = s.pull == 0;
  mem::arena_ref scratch = s.scratch;
  SceneEnd       end{ vec3( 0, 0, 0 ), 0 };
  timer::Timer   t;
  for( uint32 i = 0; i < scene.steps; ++i ) {
    for( uint32 b = 0; scene.asleep && i < scene.event && b < s.w.body_count; ++b ) {
      const physics::body &now = s.w.bodies[b];
      if( !now.asleep && !physics::is_static( now ) ) {
        end.slept = i + 1;
      }
    }
    if( i == scene.event && s.gated ) {
      physics::remove_body( s.w, s.gate );
    }
    if( i == scene.event && s.charged ) {
      blow_up( s );
    }
    for( uint32 b = 0; b < ( s.pull > 0 ? s.w.body_count : 0 ); ++b ) {
      s.w.bodies[b].velocity -= s.w.bodies[b].position * ( s.pull / 60 );
    }
    const usize mark = scratch.pos();
    t.tick();
    const col::slice<physics::body_pair> found =
      physics::find_pairs( s.w, o.contacts.reach, 1.0 / 60, scratch, me );
    SceneStep now;
    now.spent[scene_pairs] = t.tick();
    physics::find_contacts( s.w, found, o.contacts, 1.0 / 60, scratch, me );
    now.spent[scene_contacts] = t.tick();
    const uint32 *island      = o.sleep.enabled ? physics::wake_islands( s.w, scratch ) : nullptr;
    physics::drop_covered_contacts( s.w, o.seams, scratch );
    now.spent[scene_sleep] = t.tick();
    physics::soft_step( s.w, 1.0 / 60, o.soft, scratch, me );
    now.spent[scene_solver] = t.tick();
    if( island != nullptr ) {
      physics::sleep_islands( s.w, island, 1.0 / 60, o.sleep, scratch );
    }
    now.spent[scene_sleep] += t.tick();
    physics::update_boxes( s.w, scratch, me );
    now.spent[scene_pairs] += t.tick();
    for( uint32 p = 0; p < scene_parts; ++p ) {
      best[i].spent[p] = now.spent[p] < best[i].spent[p] ? now.spent[p] : best[i].spent[p];
    }
    scratch.pop( scratch.pos() - mark );
  }
  for( uint32 i = 0; i < s.w.body_count; ++i ) {
    end.middle += s.w.bodies[i].position;
  }
  return end;
}

static void physics_scenes( BenchBlock &, Runner &r ) {
  const uint32       on[] = { 0, 8 }; // threads
  CrowdArenas        arenas;
  mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 24 );
  for( const BenchScene &scene : BENCH_SCENES ) {
    vec3 alone( 0, 0, 0 );
    for( uint32 threads : on ) {
      if( threads > os::cpu_count() ) {
        continue;
      }
      memory.reset();
      thr::pool_options o;
      o.threads = threads == 0 ? 1 : threads;
      thr::pool pool( memory, o );
      thr::keep_awake( pool, true );
      SceneStep *best = memory.push_array<SceneStep>( scene.steps );
      for( uint32 i = 0; i < scene.steps; ++i ) {
        best[i] = SceneStep{ { 1e300, 1e300, 1e300, 1e300 } };
      }
      SceneEnd end{ vec3( 0, 0, 0 ), 0 };
      uint32   bodies = 0;
      for( int n = 0; n < r.runs; ++n ) {
        timer::Timer t;
        t.tick();
        end = time_scene( arenas, scene, threads == 0 ? nullptr : &pool.outside, best, bodies );
        const double ms = 1000 * t.tick();
        r.shortest      = ms < r.shortest ? ms : r.shortest;
        r.longest       = ms > r.longest ? ms : r.longest;
      }
      char with[16], row[80];
      if( threads == 0 ) {
        std::snprintf( with, sizeof( with ), "alone" );
        alone = end.middle;
      } else {
        std::snprintf( with, sizeof( with ), "%u threads", threads );
      }
      const uint32 ends[]   = { 0, end.slept, scene.event, scene.steps };
      const char  *phases[] = { " settling", " asleep", " blown up" };
      for( uint32 phase = 0; phase < ( scene.asleep ? 3u : 1u ); ++phase ) {
        const char  *what = scene.asleep ? phases[phase] : "";
        const uint32 from = ends[phase];
        const uint32 to   = scene.asleep ? ends[phase + 1] : scene.steps;
        if( from == to ) {
          continue;
        }
        fp64 sum[scene_parts] = {}, longest = 0;
        for( uint32 i = from; i < to; ++i ) {
          for( uint32 p = 0; p < scene_parts; ++p ) {
            sum[p] += best[i].spent[p];
          }
          longest = std::fmax( longest, best[i].spent[scene_pairs] );
        }
        const char *parts[] = { "pairs and boxes", "contacts", "sleep and seams", "soft step" };
        const fp64  unit    = 1e9 / bodies;
        for( uint32 p = 0; p < scene_parts; ++p ) {
          std::snprintf( row, sizeof( row ), "%s%s: %s, %s", scene.name, what, parts[p], with );
          r.print( row, "vec3", sum[p] * unit / ( to - from ) );
        }
        std::snprintf(
          row, sizeof( row ), "%s%s: pairs, longest step, %s", scene.name, what, with
        );
        r.print( row, "vec3", longest * unit );
      }
      if( !( len( end.middle ) < 1000.0 * bodies ) ) {
        std::printf( "note\t%s %s: %s: a body is nowhere\n", r.precision, r.sim, scene.name );
      }
      if( scene.asleep && end.slept == scene.event ) {
        std::printf( "note\t%s %s: %s: never asleep\n", r.precision, r.sim, scene.name );
      }
      if( std::memcmp( &alone, &end.middle, sizeof( vec3 ) ) != 0 ) {
        std::printf( "note\t%s %s: %s: the bodies ended elsewhere\n", r.precision, r.sim, row );
      }
      checksum( &end.middle, sizeof( end.middle ) );
    }
  }
}
