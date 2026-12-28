// The physics simulations: included by simulation.cpp after its runner. A styx::physics world is
// stepped 240 times at 60 Hz with each solver, and the parts of a step are timed apart.
//
// physics-pyramid: 210 boxes of 1 m in a pyramid of 20 rows, at rest.
// physics-pit: 216 boxes, balls and hulls dropped into a pit of 7 x 7 m.
// physics-chain: 10 chains of 20 capsules on ball joints, swinging from level. No contacts.
// physics-mixed: 384 bodies of every kind: boxes and hulls alone, balls rolling, boxes sliding,
// spinning and bouncing, bars and a door on hinges, springs, chains, a pyramid, stacks and a heap.
//
// Rows, in ns per moving body and step:
//  - pairs: find_pairs, which compares every body with every other;
//  - contacts: find_contacts, the manifolds and what they continue, and drop_covered_contacts;
//  - solver, 4 lanes and 8 lanes: soft_step or avbd_step. 8 lanes are 4 below the v4 level.
// Nothing sleeps, so every step has all its work. The two solvers move the bodies a little
// differently, so each has contacts of its own. Physics is in double only: float has no rows.
//
// A note says when a world went wrong: a body that is nowhere or below the ground, or a joint
// pulled apart.
#pragma once

static const uint32 WORLD_STEPS = 240; // steps per run

struct PhysicsWorld {
  mem::arena_ref   arena, scratch;
  physics::world   w;
  split_mix::Rng64 rng;

  PhysicsWorld(
    uint32 bodies, uint32 joints, mem::arena_ref memory, mem::arena_ref temporary,
    mem::arena_ref contacts_a, mem::arena_ref contacts_b, mem::arena_ref resting,
    const physics::broad_phase_options &broad = physics::broad_phase_options()
  )
  : arena( memory ), scratch( temporary ),
    w( physics::make_world( bodies, joints, memory, contacts_a, contacts_b, resting, broad ) ),
    rng( 12345 ) {}

  physics::body_id add( const geometric::shape &s, fp64 density = 1000 ) {
    return physics::add_body( w, s, density, scratch );
  }
  physics::body &at( physics::body_id id ) { return *physics::find_body( w, id ); }

  void add_ground() {
    add( geometric::make_box( vec3( 0, -1, 0 ), quat::identity(), vec3( 100, 1, 100 ) ), 0 );
  }
  physics::body_id cube( const vec3 &p, fp64 density = 1000 ) {
    return add( geometric::make_box( p, quat::identity(), vec3( 0.5 ) ), density );
  }
  physics::body_id ball( const vec3 &p, fp64 radius = 0.5 ) {
    return add( geometric::make_sphere( p, radius ) );
  }
  physics::body_id hook( const vec3 &p ) { return add( geometric::make_sphere( p, 0.05 ), 0 ); }
  // A hull of 16 random points about 0.5 m from its middle.
  physics::body_id hull( const vec3 &p ) {
    vec3 points[16];
    for( vec3 &q : points ) {
      do {
        q.x = rng.drand( -1, 1 );
        q.y = rng.drand( -1, 1 );
        q.z = rng.drand( -1, 1 );
      } while( len( q ) < 0.1 || len( q ) > 1 );
      q = q * ( 0.5 / len( q ) );
    }
    const geometric::hull_data *h = geometric::make_hull_data( points, 16, arena, scratch ).hull;
    return add( geometric::make_hull( p, quat::identity(), h ) );
  }

  // Capsules of 1 m along `along` from a still hook, on ball joints or hinges about z, or on
  // springs of `hertz`. They don't collide with each other when group is not 0.
  void chain(
    const vec3 &from, const vec3 &along, uint32 links, uint32 group, bool hinges = false,
    fp64 hertz = 0
  ) {
    const fp64       angle = std::atan2( -along.x, along.y ); // the capsule's own axis is y
    physics::body_id last  = hook( from );
    at( last ).group       = group;
    for( uint32 i = 0; i < links; ++i ) {
      const vec3             p = from + along * fp64( i );
      const physics::body_id next =
        add( geometric::make_segment( p + along * 0.5, quat::rotation_z( angle ), 0.4, 0.1 ) );
      at( next ).group = group;
      if( hinges ) {
        physics::add_hinge( w, last, next, p, vec3( 0, 0, 1 ) );
      } else if( hertz > 0 ) {
        physics::add_spring( w, last, next, p, hertz, 1 );
      } else {
        physics::add_ball( w, last, next, p );
      }
      last = next;
    }
  }
  void pyramid( uint32 rows ) {
    for( uint32 r = 0; r < rows; ++r ) {
      for( uint32 k = 0; k < rows - r; ++k ) {
        cube( vec3( k - ( rows - 1.0 - r ) * 0.5, r + 0.5, 0 ) );
      }
    }
  }
  // Boxes, balls and hulls in turn, in layers of n x n, 1.1 m apart.
  void heap( const vec3 &corner, uint32 n, uint32 count ) {
    for( uint32 i = 0; i < count; ++i ) {
      const vec3 off( rng.drand( -0.02, 0.02 ), 0, rng.drand( -0.02, 0.02 ) );
      const vec3 p =
        corner + off + vec3( 1.1 * ( i % n ), 0.6 + 1.2 * ( i / ( n * n ) ), 1.1 * ( i / n % n ) );
      switch( i % 5 ) {
        case 0:
        case 1: {
          cube( p );
        } break;
        case 2: {
          ball( p );
        } break;
        default: {
          hull( p );
        } break;
      }
    }
  }
};

static void build_pyramid( PhysicsWorld &p ) {
  p.add_ground();
  p.pyramid( 20 );
}
static void build_pit( PhysicsWorld &p ) {
  p.add_ground();
  for( int i = 0; i < 4; ++i ) {
    const fp64 side = i % 2 == 0 ? 4 : -4;
    const vec3 half = i < 2 ? vec3( 0.5, 6, 4.5 ) : vec3( 4.5, 6, 0.5 );
    const vec3 at   = i < 2 ? vec3( side, 6, 0 ) : vec3( 0, 6, side );
    p.add( geometric::make_box( at, quat::identity(), half ), 0 );
  }
  p.heap( vec3( -2.75, 0, -2.75 ), 6, 216 );
}
static void build_chain( PhysicsWorld &p ) {
  for( uint32 i = 0; i < 10; ++i ) {
    p.chain( vec3( 0, 0, 3.0 * i ), vec3( 1, 0, 0 ), 20, i + 1 );
  }
}
static void build_mixed( PhysicsWorld &p ) {
  const fp64 pi = 3.14159265358979323846;
  p.add_ground();
  for( int i = 0; i < 100; ++i ) {
    p.cube( vec3( -45 + 2 * ( i % 10 ), 0.5, -45 + 2 * ( i / 10 ) ) );
  }
  for( int i = 0; i < 20; ++i ) {
    p.hull( vec3( -20 + 1.8 * ( i % 10 ), 0.5, -45 + 2 * ( i / 10 ) ) );
  }
  for( int i = 0; i < 8; ++i ) {
    physics::body &b   = p.at( p.ball( vec3( -45, 0.5, 30 + 2 * i ) ) );
    b.velocity         = vec3( 2 + 0.25 * i, 0, 0 );
    b.angular_velocity = vec3( 0, 0, -2 * b.velocity.x );
  }
  for( int i = 0; i < 4; ++i ) {
    physics::body &slides  = p.at( p.cube( vec3( -45, 0.5, 20 + 2 * i ) ) );
    slides.velocity        = vec3( 10, 0, 0 );
    physics::body &spins   = p.at( p.cube( vec3( -45 + 2 * i, 0.5, 16 ) ) );
    spins.angular_velocity = vec3( 0, 10, 0 );
    slides.friction = spins.friction = 0.15;
  }
  const quat tilt = quat::rotation_z( pi / 6 );
  const vec3 slope( 30, 4, -40 ), up = rotate( vec3( 0, 1, 0 ), tilt );
  p.add( geometric::make_box( slope - up * 0.5, tilt, vec3( 6, 0.5, 5 ) ), 0 );
  for( int i = 0; i < 4; ++i ) {
    const vec3 at = slope + up * 0.5 + vec3( 0, 0, 2 * i - 3 );
    p.at( p.add( geometric::make_box( at, tilt, vec3( 0.5 ) ) ) ).friction = i % 2 == 0 ? 0.7 : 0.4;
  }
  for( int i = 0; i < 8; ++i ) {
    const vec3 at( -20 + 2 * i, 2.5, -38 );
    p.at( i % 2 == 0 ? p.ball( at ) : p.cube( at ) ).restitution = 0.5;
  }
  p.chain( vec3( -30, 14, -10 ), vec3( 1, 0, 0 ), 10, 1 );
  for( int i = 0; i < 4; ++i ) { // bars on hinges, two of them with stops
    const vec3             at( -10 + 3 * i, 5, -30 );
    const physics::body_id post = p.hook( at );
    const physics::body_id bar  = p.add(
      geometric::make_box( at + vec3( 0.5, 0, 0 ), quat::identity(), vec3( 0.5, 0.1, 0.1 ) )
    );
    physics::joint &j =
      *physics::find_joint( p.w, physics::add_hinge( p.w, post, bar, at, vec3( 0, 0, 1 ) ) );
    j.limit = i >= 2;
    j.lower = -pi / 3;
    j.upper = pi;
  }
  const vec3       frame( 5, 3, -26 ); // a door of four panels, each hinge with stops
  physics::body_id last = p.hook( frame );
  p.at( last ).group    = 2;
  for( int i = 0; i < 4; ++i ) {
    const physics::body_id panel = p.add(
      geometric::make_box( frame + vec3( 0.5 + i, 0, 0 ), quat::identity(), vec3( 0.5, 1, 0.05 ) )
    );
    p.at( panel ).group = 2;
    physics::joint &j   = *physics::find_joint(
      p.w, physics::add_hinge( p.w, last, panel, frame + vec3( i, 0, 0 ), vec3( 0, 1, 0 ) )
    );
    j.limit = true;
    j.lower = -pi / 4;
    j.upper = pi / 4;
    last    = panel;
  }
  p.at( last ).velocity = vec3( 0, 0, 3 );
  for( int i = 0; i < 4; ++i ) {
    const vec3             at( 12 + 2 * i, 10, -32 );
    const physics::body_id post = p.hook( at );
    physics::add_spring( p.w, post, p.ball( at, 0.25 ), at, i < 2 ? 1 : 5, i % 2 == 0 ? 0.1 : 0.5 );
  }
  p.chain( vec3( 14, 14, -20 ), vec3( 1, 0, 0 ), 8, 3, false, 30 );
  p.pyramid( 12 );
  for( int i = 0; i < 30; ++i ) {
    p.cube( vec3( 15 + 3 * ( i / 10 ), 0.5 + i % 10, 0 ) );
  }
  p.cube( vec3( 28, 0.5, 0 ) );
  p.cube( vec3( 28, 1.5, 0 ), 100000 );
  for( int i = 0; i < 5; ++i ) {
    p.cube( vec3( 30, 0.5 + i, 10 ) );
  }
  p.chain( vec3( 31, 7, 10 ), vec3( 1, 0, 0 ), 5, 4 );           // swings into the stack of 5
  p.chain( vec3( 15, 1, 30 ), vec3( 0.0998, 0.995, 0 ), 12, 0 ); // falls into a pile
  p.chain( vec3( 32, 6, -10 ), vec3( 1, 0, 0 ), 10, 5, true );   // swings into the ground
  p.heap( vec3( -22, 0, 4 ), 4, 64 );
}

// What went wrong with the world, or nullptr.
static const char *world_fault( const physics::world &w ) {
  for( uint32 i = 0; i < w.body_count; ++i ) {
    const physics::body &b = w.bodies[i];
    // written so that a body gone to NaN is caught too; the chains alone have no ground
    if( !( len( b.position ) < 1000 ) || ( w.contacts.count > 0 && b.position.y < -1 ) ) {
      return "a body fell through or flew away";
    }
  }
  for( uint32 i = 0; i < w.joint_count; ++i ) {
    const physics::joint &j = w.joints[i];
    const physics::body  &a = w.bodies[j.a], &b = w.bodies[j.b];
    const vec3            gap =
      a.position + rotate( j.local_a, a.rotation ) - b.position - rotate( j.local_b, b.rotation );
    if( j.hertz == 0 && !( len( gap ) < 0.1 ) ) {
      return "a joint was pulled apart";
    }
  }
  return nullptr;
}

static void time_world( Runner &r, void ( *build )( PhysicsWorld & ) ) {
  const usize        room = usize( 1 ) << 30;
  mem::growing_arena memory( 1 << 20, 1 << 20, room ), scratch( 1 << 20, 1 << 20, room );
  mem::growing_arena contacts_a( 1 << 20, 1 << 20, room ), contacts_b( 1 << 20, 1 << 20, room );
  mem::growing_arena resting( 1 << 20, 1 << 20, room ), avbd_resting( 1 << 20, 1 << 20, room );
  mem::growing_arena avbd_a( 1 << 20, 1 << 20, room ), avbd_b( 1 << 20, 1 << 20, room );
  const char        *names[2] = { "soft step", "AVBD" };
  for( uint32 k = 0; k < 4; ++k ) {
    const bool   avbd    = k >= 2;
    const uint32 lanes   = k % 2 == 0 ? 4 : 8;
    fp64         best[3] = { 1e300, 1e300, 1e300 }; // s per run: pairs, contacts, solver
    uint32       moving  = 0;
    const char  *fault   = nullptr;
    for( int n = 0; n < r.runs; ++n ) {
      memory.reset();
      contacts_a.reset();
      contacts_b.reset();
      resting.reset();
      avbd_resting.reset();
      avbd_a.reset();
      avbd_b.reset();
      PhysicsWorld p( 512, 512, memory, scratch, contacts_a, contacts_b, resting );
      build( p );
      physics::avbd_state state =
        physics::make_avbd_state( p.w, memory, avbd_a, avbd_b, avbd_resting );
      physics::step_options o;
      o.soft.lanes = o.avbd.lanes = lanes;
      moving                      = 0;
      for( uint32 i = 0; i < p.w.body_count; ++i ) {
        moving += physics::is_static( p.w.bodies[i] ) ? 0 : 1;
      }
      fp64         spent[3] = { 0, 0, 0 };
      timer::Timer t;
      for( uint32 i = 0; i < WORLD_STEPS; ++i ) {
        const usize mark = scratch.pos();
        t.tick();
        const col::slice<physics::body_pair> pairs =
          physics::find_pairs( p.w, o.contacts.reach, 1.0 / 60, scratch );
        spent[0] += t.tick();
        physics::find_contacts( p.w, pairs, o.contacts, 1.0 / 60, scratch );
        physics::drop_covered_contacts( p.w, o.seams, scratch );
        spent[1] += t.tick();
        if( avbd ) {
          physics::avbd_step( p.w, state, 1.0 / 60, o.avbd, scratch );
        } else {
          physics::soft_step( p.w, 1.0 / 60, o.soft, scratch );
        }
        spent[2] += t.tick();
        scratch.pop( scratch.pos() - mark );
      }
      for( int i = 0; i < 3; ++i ) {
        best[i] = spent[i] < best[i] ? spent[i] : best[i];
      }
      const double ms = 1000 * ( spent[0] + spent[1] + spent[2] );
      r.shortest      = ms < r.shortest ? ms : r.shortest;
      r.longest       = ms > r.longest ? ms : r.longest;
      fault           = world_fault( p.w );
      checksum( &p.w.bodies[p.w.body_count - 1].position, sizeof( vec3 ) );
    }
    const fp64 unit = 1e9 / ( fp64( moving ) * WORLD_STEPS );
    char       row[64];
    if( lanes == 4 ) {
      std::snprintf( row, sizeof( row ), "%s: pairs", names[avbd] );
      r.print( row, "vec3", best[0] * unit );
      std::snprintf( row, sizeof( row ), "%s: contacts", names[avbd] );
      r.print( row, "vec3", best[1] * unit );
    }
    std::snprintf( row, sizeof( row ), "%s: solver, %u lanes", names[avbd], lanes );
    r.print( row, "vec3", best[2] * unit );
    if( fault != nullptr ) {
      std::printf( "note\t%s %s: %s: %s\n", r.precision, r.sim, row, fault );
    }
  }
}

static void physics_pyramid( BenchBlock &, Runner &r ) { time_world( r, build_pyramid ); }
static void physics_pit( BenchBlock &, Runner &r ) { time_world( r, build_pit ); }
static void physics_chain( BenchBlock &, Runner &r ) { time_world( r, build_chain ); }
static void physics_mixed( BenchBlock &, Runner &r ) { time_world( r, build_mixed ); }
static void no_float( BenchBlock &, Runner & ) {}
