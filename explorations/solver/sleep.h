#pragma once
#include "world.h"
// Islands and sleep (solver plan, step 4, decision 0.9), shared by both cores: the dynamic bodies
// joined by contact points or joints form islands, found by union-find each step as Box2D builds
// its islands. An island whose bodies all stay slow for a while sleeps: its bodies are made static
// for the cores (their mass kept aside), so their rows drop out of the solve, while the contact
// search still finds their points, which holds the island together and keeps its points' carried
// impulses. An island wakes, all of it, when a body that is awake joins it.

namespace solver {
  struct sleep_options {
    bool enabled = false;
    fp64 speed =
      0.05;          // m/s: a body is slow while its fastest point (speed + bound x spin) is below
    fp64 time = 0.5; // s: how long an island's bodies must all be slow to sleep
  };

  inline uint32 island_root( uint32 *parent, uint32 i ) {
    while( parent[i] != i ) {
      parent[i] = parent[parent[i]];
      i         = parent[i];
    }
    return i;
  }

  inline void join_islands( uint32 *parent, uint32 a, uint32 b ) {
    const uint32 ra = island_root( parent, a ), rb = island_root( parent, b );
    if( ra != rb ) {
      parent[ra < rb ? rb : ra] = ra < rb ? ra : rb;
    }
  }

  inline void wake_body( body &b ) {
    if( !b.asleep ) {
      return;
    }
    b.asleep                = false;
    b.sleep_time            = 0;
    b.inverse_mass          = b.awake_inverse_mass;
    b.inverse_inertia_local = b.awake_inverse_inertia_local;
  }

  inline void sleep_body( body &b ) {
    b.asleep                      = true;
    b.awake_inverse_mass          = b.inverse_mass;
    b.awake_inverse_inertia_local = b.inverse_inertia_local;
    b.inverse_mass                = 0;
    b.inverse_inertia_local       = mat3( 0.0 );
    b.inverse_inertia             = mat3( 0.0 );
    b.velocity                    = vec3( 0, 0, 0 );
    b.angular_velocity            = vec3( 0, 0, 0 );
  }

  // Each body's island (the root of its set; static bodies their own), from the contact points
  // and joints; statics join nothing, or the ground would make one island of everything.
  inline uint32 *find_islands( const world &w, mem::arena_ref scratch ) {
    const contact_set &cs     = w.contacts;
    const joint_set   &js     = w.joints;
    uint32            *parent = scratch.push_array<uint32>( w.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      parent[i] = i;
    }
    for( uint32 i = 0; i < cs.count; ++i ) {
      const contact_pair &c = cs.items[i];
      if( c.m.count > 0 && !is_static( w.bodies[c.a] ) && !is_static( w.bodies[c.b] ) ) {
        join_islands( parent, c.a, c.b );
      }
    }
    for( uint32 i = 0; i < js.count; ++i ) {
      const joint &j = js.items[i];
      if( !is_static( w.bodies[j.a] ) && !is_static( w.bodies[j.b] ) ) {
        join_islands( parent, j.a, j.b );
      }
    }
    for( uint32 i = 0; i < w.count; ++i ) {
      parent[i] = island_root( parent, i );
    }
    return parent;
  }

  // Before the solve: finds the islands, and every one with an awake body wakes whole. Returns each
  // body's island, for sleep_islands.
  inline const uint32 *wake_islands( world &w, mem::arena_ref scratch ) {
    const uint32 *island = find_islands( w, scratch );
    uint8        *awake  = scratch.push_array<uint8>( w.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      awake[i] = 0;
    }
    for( uint32 i = 0; i < w.count; ++i ) {
      if( !is_static( w.bodies[i] ) && !w.bodies[i].asleep ) {
        awake[island[i]] = 1;
      }
    }
    for( uint32 i = 0; i < w.count; ++i ) {
      if( w.bodies[i].asleep && awake[island[i]] ) {
        wake_body( w.bodies[i] );
      }
    }
    return island;
  }

  // After the solve: each awake body's slow time, and every island whose bodies have all been
  // slow long enough put to sleep.
  inline void sleep_islands(
    world &w, const uint32 *island, fp64 dt, const sleep_options &o, mem::arena_ref scratch
  ) {
    fp64 *least = scratch.push_array<fp64>( w.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      least[i] = 1e300;
    }
    for( uint32 i = 0; i < w.count; ++i ) {
      body &b = w.bodies[i];
      if( is_static( b ) || b.asleep ) {
        continue;
      }
      const fp64 fastest = len( b.velocity ) + b.bound * len( b.angular_velocity );
      b.sleep_time       = fastest < o.speed ? b.sleep_time + dt : 0;
      least[island[i]]   = std::fmin( least[island[i]], b.sleep_time );
    }
    for( uint32 i = 0; i < w.count; ++i ) {
      body &b = w.bodies[i];
      if( !is_static( b ) && !b.asleep && least[island[i]] >= o.time ) {
        sleep_body( b );
      }
    }
  }
} // namespace solver
