// The physics simulations of many bodies: included by simulation.cpp after worlds.h.
//
// physics-worlds: worlds of 1,000 to 100,000 bodies, for how the search for pairs grows. Whole
// steps are taken, and only the search is timed: find_pairs and update_boxes.
//   stacks: stacks of 4 boxes at rest, each on ground of its own 20 m wide, awake
//   asleep: the same, asleep
//   flying: balls at 2 m/s in all directions, 2 m apart to begin with
// Up to 10,000 bodies also "all with all": in a world without a broad phase.
//
// physics-storm: 8,000 fast bodies in a whirl over a town of 2,000 static boxes, 100 of them
// replaced by new ones each step. Rows: the replacing, and the three parts of a step.
//
// Rows, in ns per body and step, static ones too.

static const uint32 WORLD_KINDS = 3;

struct CrowdArenas {
  mem::growing_arena memory, scratch, contacts_a, contacts_b, resting;

  CrowdArenas()
  : memory( 1 << 20, 1 << 20, usize( 1 ) << 32 ), scratch( 1 << 20, 1 << 20, usize( 1 ) << 32 ),
    contacts_a( 1 << 20, 1 << 20, usize( 1 ) << 32 ),
    contacts_b( 1 << 20, 1 << 20, usize( 1 ) << 32 ),
    resting( 1 << 20, 1 << 20, usize( 1 ) << 32 ) {}
  void reset() {
    memory.reset();
    contacts_a.reset();
    contacts_b.reset();
    resting.reset();
  }
};

static void build_stacks( PhysicsWorld &p, uint32 bodies ) {
  const uint32 wide = uint32( std::sqrt( bodies / 5.0 ) );
  for( uint32 i = 0; i < bodies / 5; ++i ) {
    const vec3 at( 20.0 * ( i % wide ), 0, 20.0 * ( i / wide ) );
    p.add( geometric::make_box( at - vec3( 0, 1, 0 ), quat::identity(), vec3( 10, 1, 10 ) ), 0 );
    for( uint32 k = 0; k < 4; ++k ) {
      p.cube( at + vec3( 0, 0.5 + k, 0 ) );
    }
  }
}
static void build_flying( PhysicsWorld &p, uint32 bodies ) {
  const uint32 wide = uint32( std::cbrt( fp64( bodies ) ) ) + 1;
  p.w.gravity       = vec3( 0, 0, 0 );
  for( uint32 i = 0; i < bodies; ++i ) {
    const vec3     at( 2.0 * ( i % wide ), 2.0 * ( i / wide % wide ), 2.0 * ( i / wide / wide ) );
    physics::body &b = p.at( p.ball( at, 0.4 ) );
    const vec3     way( p.rng.drand( -1, 1 ), p.rng.drand( -1, 1 ), p.rng.drand( -1, 1 ) );
    b.velocity = way * ( 2 / std::fmax( len( way ), 0.01 ) );
  }
}

// The time of the searches in `steps` steps, s, and how many pairs the first `counted` found.
struct SearchTime {
  fp64   spent;
  uint64 pairs;
};
static SearchTime time_searches(
  CrowdArenas &a, uint32 kind, uint32 bodies, uint32 steps, uint32 counted,
  const physics::broad_phase_options &how
) {
  a.reset();
  PhysicsWorld p( bodies, 0, a.memory, a.scratch, a.contacts_a, a.contacts_b, a.resting, how );
  if( kind == 2 ) {
    build_flying( p, bodies );
  } else {
    build_stacks( p, bodies );
  }
  physics::step_options o;
  o.sleep.time = o.sleep.gentle_wait = 0;
  o.sleep.enabled                    = kind == 1;
  for( uint32 i = 0; i < 3; ++i ) {
    physics::step( p.w, nullptr, 1.0 / 60, o, a.scratch );
  }
  mem::arena_ref scratch = a.scratch;
  SearchTime     r{ 0, 0 };
  timer::Timer   t;
  for( uint32 i = 0; i < steps; ++i ) {
    const usize mark = scratch.pos();
    t.tick();
    const col::slice<physics::body_pair> pairs =
      physics::find_pairs( p.w, o.contacts.reach, 1.0 / 60, scratch );
    r.spent += t.tick();
    r.pairs += i < counted ? pairs.count : 0;
    physics::find_contacts( p.w, pairs, o.contacts, 1.0 / 60, scratch );
    const uint32 *island = physics::wake_islands( p.w, scratch );
    physics::soft_step( p.w, 1.0 / 60, o.soft, scratch );
    if( kind == 1 ) {
      physics::sleep_islands( p.w, island, 1.0 / 60, o.sleep, scratch );
    }
    t.tick();
    physics::update_boxes( p.w, scratch );
    r.spent += t.tick();
    scratch.pop( scratch.pos() - mark );
  }
  checksum( &p.w.bodies[p.w.body_count - 1].position, sizeof( vec3 ) );
  return r;
}

static void physics_worlds( BenchBlock &, Runner &r ) {
  const char  *kinds[WORLD_KINDS] = { "stacks", "asleep", "flying" };
  const uint32 sizes[3] = { 1000, 10000, 100000 }, steps[3] = { 240, 60, 16 };
  CrowdArenas  arenas;
  for( uint32 kind = 0; kind < WORLD_KINDS; ++kind ) {
    for( uint32 s = 0; s < 3; ++s ) {
      uint64 pairs[2] = { 0, 0 };
      for( uint32 all = 0; all < ( s < 2 ? 2u : 1u ); ++all ) {
        physics::broad_phase_options how;
        how.enabled        = all == 0;
        const uint32 fewer = steps[s] / 6, taken = all == 1 ? fewer : steps[s];
        fp64         best = 1e300;
        for( int n = 0; n < r.runs; ++n ) {
          const SearchTime now = time_searches( arenas, kind, sizes[s], taken, fewer, how );
          best                 = now.spent < best ? now.spent : best;
          pairs[all]           = now.pairs;
          r.shortest           = 1000 * now.spent < r.shortest ? 1000 * now.spent : r.shortest;
          r.longest            = 1000 * now.spent > r.longest ? 1000 * now.spent : r.longest;
        }
        char row[64];
        std::snprintf(
          row, sizeof( row ), "%s, %u bodies%s", kinds[kind], sizes[s],
          all == 1 ? ", all with all" : ""
        );
        r.print( row, "vec3", best * 1e9 / ( fp64( sizes[s] ) * taken ) );
        if( all == 1 && pairs[0] != pairs[1] ) {
          std::printf( "note\t%s %s: %s: other pairs were found\n", r.precision, r.sim, row );
        }
      }
    }
  }
}

static const uint32 STORM_FLYING = 8000, STORM_TOWN = 2000, STORM_NEW = 100, STORM_STEPS = 60;

struct Storm : PhysicsWorld {
  const geometric::hull_data *rock;
  physics::body_id           *ids; // of what flies
  uint32                      next;

  explicit Storm( CrowdArenas &a )
  : PhysicsWorld(
      STORM_FLYING + STORM_TOWN + 1, 0, a.memory, a.scratch, a.contacts_a, a.contacts_b, a.resting
    ),
    next( 0 ) {
    vec3 points[16];
    for( vec3 &q : points ) {
      q = vec3( rng.drand( -0.5, 0.5 ), rng.drand( -0.4, 0.4 ), rng.drand( -0.5, 0.5 ) );
    }
    rock = geometric::make_hull_data( points, 16, arena, scratch ).hull;
    add_ground();
    for( uint32 i = 0; i < STORM_TOWN; ++i ) {
      const vec3 half( rng.drand( 0.3, 1.5 ), rng.drand( 0.5, 5 ), rng.drand( 0.3, 1.5 ) );
      const vec3 at( rng.drand( -60, 60 ), half.y, rng.drand( -60, 60 ) );
      add( geometric::make_box( at, quat::identity(), half ), 0 );
    }
    ids = arena.push_array<physics::body_id>( STORM_FLYING );
    for( uint32 i = 0; i < STORM_FLYING; ++i ) {
      ids[i] = throw_one();
    }
  }
  physics::body_id throw_one() {
    const vec3 p( rng.drand( -60, 60 ), rng.drand( 3, 40 ), rng.drand( -60, 60 ) );
    const quat q = norm( quat( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), 1.0 ) );
    const uint32     kind = uint32( rng.next() % 8 );
    physics::body_id id;
    if( kind < 2 ) {
      id = add( geometric::make_box( p, q, vec3( 0.3, 0.2, 0.4 ) ), 500 );
    } else if( kind < 4 ) {
      id = add( geometric::make_sphere( p, 0.3 ), 500 );
    } else if( kind < 6 ) {
      id = add( geometric::make_segment( p, q, 0.5, 0.1 ), 500 );
    } else if( kind == 6 ) { // a plank of 8 m
      id = add( geometric::make_box( p, q, vec3( 4, 0.05, 0.1 ) ), 500 );
    } else {
      id = add( geometric::make_hull( p, q, rock ), 500 );
    }
    at( id ).angular_velocity = vec3( rng.drand( -8, 8 ), rng.drand( -8, 8 ), rng.drand( -8, 8 ) );
    return id;
  }
  // Up to 30 m/s round the middle, inwards, and up below 25 m.
  void blow() {
    for( uint32 i = 0; i < STORM_FLYING; ++i ) {
      physics::body &b   = at( ids[i] );
      const vec3     p   = b.position;
      const fp64     out = std::sqrt( p.x * p.x + p.z * p.z ) + 1, speed = 30 * out / ( 10 + out );
      const vec3     wind(
        ( -p.z * speed - 3 * p.x ) / out, p.y < 25 ? 6 : -6, ( p.x * speed - 3 * p.z ) / out
      );
      b.velocity = b.velocity + ( wind - b.velocity ) * 0.1;
    }
  }
  void replace_some() {
    for( uint32 i = 0; i < STORM_NEW; ++i ) {
      physics::remove_body( w, ids[next] );
      ids[next] = throw_one();
      next      = ( next + 1 ) % STORM_FLYING;
    }
  }
};

static void physics_storm( BenchBlock &, Runner &r ) {
  const char *parts[4] = { "100 replaced", "pairs", "contacts", "solver, 4 lanes" };
  fp64        best[4]  = { 1e300, 1e300, 1e300, 1e300 };
  CrowdArenas arenas;
  for( int n = 0; n < r.runs; ++n ) {
    arenas.reset();
    Storm                 s( arenas );
    physics::step_options o;
    mem::arena_ref        scratch  = arenas.scratch;
    fp64                  spent[4] = { 0, 0, 0, 0 };
    timer::Timer          t;
    for( uint32 i = 0; i < STORM_STEPS; ++i ) {
      const usize mark = scratch.pos();
      s.blow();
      t.tick();
      s.replace_some();
      spent[0] += t.tick();
      const col::slice<physics::body_pair> pairs =
        physics::find_pairs( s.w, o.contacts.reach, 1.0 / 60, scratch );
      spent[1] += t.tick();
      physics::find_contacts( s.w, pairs, o.contacts, 1.0 / 60, scratch );
      spent[2] += t.tick();
      physics::soft_step( s.w, 1.0 / 60, o.soft, scratch );
      spent[3] += t.tick();
      scratch.pop( scratch.pos() - mark );
    }
    const double ms = 1000 * ( spent[0] + spent[1] + spent[2] + spent[3] );
    r.shortest      = ms < r.shortest ? ms : r.shortest;
    r.longest       = ms > r.longest ? ms : r.longest;
    for( int i = 0; i < 4; ++i ) {
      best[i] = spent[i] < best[i] ? spent[i] : best[i];
    }
    checksum( &s.at( s.ids[0] ).position, sizeof( vec3 ) );
  }
  for( int i = 0; i < 4; ++i ) {
    r.print(
      parts[i], "vec3", best[i] * 1e9 / ( fp64( STORM_FLYING + STORM_TOWN ) * STORM_STEPS )
    );
  }
}
