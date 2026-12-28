// The physics layer on several threads: included by simulation.cpp after crowds.h.
//
// physics-threads: whole steps with either solver. The search for contacts and the solver, which a
// pool's threads share, are timed each. The threads are kept awake.
//   mixed: the 384 bodies of physics-mixed
//   heap: 3,000 boxes, balls and hulls dropped into a pit of 10 x 10 m
//   stacks: 10,000 bodies in the stacks of physics-worlds
//   storm: physics-storm, without replacing
//
// Rows, in ns per body and step, static ones too. "alone" is without a pool; the row for the rest
// of the step says what the other parts take. That and the contacts are from the steps with the
// soft step. A note says when the bodies ended elsewhere than
// without a pool.
#pragma once

static void build_heap( PhysicsWorld &p ) {
  p.add_ground();
  for( uint32 k = 0; k < 4; ++k ) {
    const fp64 s = k % 2 == 0 ? 1 : -1;
    const bool x = k < 2;
    p.add(
      geometric::make_box(
        vec3( x ? 6 * s : 0, 20, x ? 0 : 6 * s ), quat::identity(),
        vec3( x ? 1.0 : 7.0, 20, x ? 7.0 : 1.0 )
      ),
      0
    );
  }
  for( uint32 i = 0; i < 3000; ++i ) {
    const vec3 at( i % 9 - 4.0 + p.rng.drand( -0.1, 0.1 ), 0.6 + i / 81, i / 9 % 9 - 4.0 );
    if( i % 3 == 0 ) {
      p.cube( at );
    } else if( i % 3 == 1 ) {
      p.ball( at, 0.4 );
    } else {
      p.hull( at );
    }
  }
}

struct ThreadedTimes {
  fp64   contacts, solver, rest; // s
  uint64 pairs;
  vec3   middle; // of all bodies at the end
};

// With AVBD where state isn't null.
static ThreadedTimes time_steps(
  PhysicsWorld &p, physics::avbd_state *state, uint32 steps, thr::worker *me
) {
  physics::step_options o;
  mem::arena_ref        scratch = p.scratch;
  ThreadedTimes         r{ 0, 0, 0, 0, vec3( 0, 0, 0 ) };
  timer::Timer          t;
  for( uint32 i = 0; i < steps; ++i ) {
    const usize mark = scratch.pos();
    t.tick();
    const col::slice<physics::body_pair> pairs =
      physics::find_pairs( p.w, o.contacts.reach, 1.0 / 60, scratch );
    r.pairs += pairs.count;
    r.rest += t.tick();
    physics::find_contacts( p.w, pairs, o.contacts, 1.0 / 60, scratch, me );
    r.contacts += t.tick();
    if( state != nullptr ) {
      physics::avbd_step( p.w, *state, 1.0 / 60, o.avbd, scratch, me );
    } else {
      physics::soft_step( p.w, 1.0 / 60, o.soft, scratch, me );
    }
    r.solver += t.tick();
    physics::update_boxes( p.w, scratch );
    r.rest += t.tick();
    scratch.pop( scratch.pos() - mark );
  }
  for( uint32 i = 0; i < p.w.body_count; ++i ) {
    r.middle += p.w.bodies[i].position;
  }
  return r;
}

// The fastest of the runs of one world, with a pool of so many threads or, for 0, without.
static ThreadedTimes time_world(
  Runner &r, CrowdArenas &arenas, uint32 kind, uint32 steps, bool avbd, uint32 threads,
  uint32 &bodies
) {
  static mem::growing_arena memory( 1 << 20, 1 << 20, usize( 1 ) << 32 );
  static mem::growing_arena kept_a( 1 << 20, 1 << 20, usize( 1 ) << 32 );
  static mem::growing_arena kept_b( 1 << 20, 1 << 20, usize( 1 ) << 32 );
  static mem::growing_arena resting( 1 << 20, 1 << 20, usize( 1 ) << 32 );
  ThreadedTimes             best{ 1e300, 1e300, 1e300, 0, vec3( 0, 0, 0 ) };
  for( int n = 0; n < r.runs; ++n ) {
    arenas.reset();
    memory.reset();
    kept_a.reset();
    kept_b.reset();
    resting.reset();
    mem::growing_arena pool_memory( 1 << 16, 1 << 16, 1 << 24 );
    thr::pool_options  o;
    o.threads = threads == 0 ? 1 : threads;
    thr::pool pool( pool_memory, o );
    thr::keep_awake( pool, true );
    thr::worker  *me = threads == 0 ? nullptr : &pool.outside;
    ThreadedTimes now;
    if( kind == 3 ) {
      Storm s( arenas );
      s.blow();
      physics::avbd_state state = physics::make_avbd_state( s.w, memory, kept_a, kept_b, resting );
      now                       = time_steps( s, avbd ? &state : nullptr, steps, me );
      bodies                    = s.w.body_count;
    } else {
      PhysicsWorld p(
        kind == 2 ? 10000 : 4000, 512, arenas.memory, arenas.scratch, arenas.contacts_a,
        arenas.contacts_b, arenas.resting
      );
      if( kind == 0 ) {
        build_mixed( p );
      } else if( kind == 1 ) {
        build_heap( p );
      } else {
        build_stacks( p, 10000 );
      }
      physics::avbd_state state = physics::make_avbd_state( p.w, memory, kept_a, kept_b, resting );
      now                       = time_steps( p, avbd ? &state : nullptr, steps, me );
      bodies                    = p.w.body_count;
    }
    const double ms = 1000 * ( now.contacts + now.solver + now.rest );
    r.shortest      = ms < r.shortest ? ms : r.shortest;
    r.longest       = ms > r.longest ? ms : r.longest;
    best.contacts   = now.contacts < best.contacts ? now.contacts : best.contacts;
    best.solver     = now.solver < best.solver ? now.solver : best.solver;
    best.rest       = now.rest < best.rest ? now.rest : best.rest;
    best.middle     = now.middle;
    best.pairs      = now.pairs;
  }
  return best;
}

static void physics_threads( BenchBlock &, Runner &r ) {
  const char  *kinds[4]   = { "mixed", "heap", "stacks", "storm" };
  const char  *solvers[2] = { "soft step", "AVBD" };
  const uint32 steps[4]   = { 120, 60, 12, 12 };
  const uint32 on[]       = { 0, 2, 4, 8, 16 }; // threads
  CrowdArenas  arenas;
  for( uint32 kind = 0; kind < 4; ++kind ) {
    vec3 alone[2] = { vec3( 0, 0, 0 ), vec3( 0, 0, 0 ) };
    for( uint32 threads : on ) {
      if( threads > os::cpu_count() ) {
        continue;
      }
      char with[16], row[64];
      if( threads == 0 ) {
        std::snprintf( with, sizeof( with ), "alone" );
      } else {
        std::snprintf( with, sizeof( with ), "%u threads", threads );
      }
      for( uint32 avbd = 0; avbd < 2; ++avbd ) {
        uint32              bodies = 0;
        const ThreadedTimes best =
          time_world( r, arenas, kind, steps[kind], avbd == 1, threads, bodies );
        const fp64 unit = 1e9 / ( fp64( bodies ) * steps[kind] );
        if( threads == 0 ) {
          alone[avbd] = best.middle;
        }
        if( threads == 0 && avbd == 0 ) {
          std::snprintf( row, sizeof( row ), "%s: rest of the step", kinds[kind] );
          r.print( row, "vec3", best.rest * unit );
        }
        if( avbd == 0 ) {
          std::snprintf( row, sizeof( row ), "%s: contacts, %s", kinds[kind], with );
          r.print( row, "vec3", best.contacts * unit );
        }
        std::snprintf( row, sizeof( row ), "%s: %s, %s", kinds[kind], solvers[avbd], with );
        r.print( row, "vec3", best.solver * unit );
        if( std::memcmp( &alone[avbd], &best.middle, sizeof( vec3 ) ) != 0 ) {
          std::printf( "note\t%s %s: %s: the bodies ended elsewhere\n", r.precision, r.sim, row );
        }
      }
    }
    checksum( alone, sizeof( alone ) );
  }
}
