#pragma once
#include "soft_step.h"
// Overlaps projected apart before the solve (solver plan, step 4, the owner's addition): bodies
// are moved along their contacts' normals by position only, before the step records its start,
// so the move adds no velocity and no energy (AVBD's velocities come from the change of pose).
// Levelled from the statics: each body's level is its distance in contacts from a static body,
// and contacts are taken from the lowest level up, the upper body moved the whole overlap, so a
// stack is pushed out from the ground up and a body never pushes down on its support. Bodies at
// the same level, or in a group touching no static, share the move by inverse mass. Translation
// only; one pass. The contact points move with their bodies, so the rows see the new gaps.

namespace solver {
  struct project_options {
    // which cores it runs before: AVBD's by default; the soft step's soft contacts hold their
    // load through the overlap, so projecting it apart breaks them
    bool soft = false, avbd = true;
    // the overlap left (the contacts' slop is added): what the solver's own correction handles
    fp64 keep = 0;
    // the share of the overlap past keep moved, below 1 so a contact stays a contact and the
    // solver still sees it (the owner's way from an earlier engine)
    fp64 share = 0.95;
    // take back the speed gravity added over the distance moved: a body that fell d into
    // another spent about d / |v| inside it (at most a step) and gained g t, which a bounce would
    // return as height
    bool speed = true;
  };

  // Moves a contact's points with its bodies' moves da and db: the points with each body, the
  // distance by the change along the normal (B to A).
  inline void move_points( contact_pair &c, const vec3 &da, const vec3 &db ) {
    const fp64 along = dot( c.m.normal, da - db );
    for( uint32 k = 0; k < c.m.count; ++k ) {
      c.m.points[k].point_a = c.m.points[k].point_a + da;
      c.m.points[k].point_b = c.m.points[k].point_b + db;
      c.m.points[k].distance += along;
    }
  }

  inline void project_overlaps(
    world &w, contact_set &cs, fp64 keep, fp64 share, bool speed, fp64 h, mem::arena_ref scratch
  ) {
    const usize  mark  = scratch.pos();
    const uint32 never = 0xffffffffu;
    // levels by breadth-first search from the statics over the contacts with points
    uint32 *level = scratch.push_array<uint32>( w.count );
    uint32 *queue = scratch.push_array<uint32>( w.count + 1 );
    uint32  head = 0, tail = 0;
    for( uint32 i = 0; i < w.count; ++i ) {
      level[i] = w.bodies[i].inverse_mass == 0 ? 0 : never;
      if( level[i] == 0 ) {
        queue[tail++] = i;
      }
    }
    // adjacency in compressed rows
    uint32 *first = scratch.push_array<uint32>( w.count + 1 );
    for( uint32 i = 0; i <= w.count; ++i ) {
      first[i] = 0;
    }
    for( uint32 i = 0; i < cs.count; ++i ) {
      if( cs.items[i].m.count > 0 ) {
        ++first[cs.items[i].a + 1];
        ++first[cs.items[i].b + 1];
      }
    }
    for( uint32 i = 0; i < w.count; ++i ) {
      first[i + 1] += first[i];
    }
    uint32 *fill  = scratch.push_array<uint32>( w.count );
    uint32 *other = scratch.push_array<uint32>( first[w.count] + 1 );
    for( uint32 i = 0; i < w.count; ++i ) {
      fill[i] = first[i];
    }
    for( uint32 i = 0; i < cs.count; ++i ) {
      const contact_pair &c = cs.items[i];
      if( c.m.count > 0 ) {
        other[fill[c.a]++] = c.b;
        other[fill[c.b]++] = c.a;
      }
    }
    while( head < tail ) {
      const uint32 i = queue[head++];
      for( uint32 k = first[i]; k < first[i + 1]; ++k ) {
        const uint32 o = other[k];
        if( level[o] == never ) {
          level[o]      = level[i] + 1;
          queue[tail++] = o;
        }
      }
    }
    // the contacts by their lower body's level (a counting sort; floating groups last)
    uint32 most = 0;
    for( uint32 i = 0; i < w.count; ++i ) {
      if( level[i] != never && level[i] > most ) {
        most = level[i];
      }
    }
    const uint32 buckets = most + 2;
    uint32      *start   = scratch.push_array<uint32>( buckets + 1 );
    for( uint32 i = 0; i <= buckets; ++i ) {
      start[i] = 0;
    }
    uint32 *bucket = scratch.push_array<uint32>( cs.count + 1 );
    for( uint32 i = 0; i < cs.count; ++i ) {
      const contact_pair &c  = cs.items[i];
      const uint32        lo = level[c.a] < level[c.b] ? level[c.a] : level[c.b];
      bucket[i]              = lo == never ? most + 1 : lo;
      ++start[bucket[i] + 1];
    }
    for( uint32 i = 0; i < buckets; ++i ) {
      start[i + 1] += start[i];
    }
    uint32 *order = scratch.push_array<uint32>( cs.count + 1 );
    for( uint32 i = 0; i < cs.count; ++i ) {
      order[start[bucket[i]]++] = i;
    }
    // each body's move so far, applied to its later contacts' points as they are reached
    vec3 *moved  = scratch.push_array<vec3>( w.count );
    vec3 *seen_a = scratch.push_array<vec3>( cs.count + 1 );
    vec3 *seen_b = scratch.push_array<vec3>( cs.count + 1 );
    for( uint32 i = 0; i < w.count; ++i ) {
      moved[i] = vec3( 0, 0, 0 );
    }
    for( uint32 i = 0; i < cs.count; ++i ) {
      seen_a[i] = seen_b[i] = vec3( 0, 0, 0 );
    }
    for( uint32 q = 0; q < cs.count; ++q ) {
      contact_pair &c = cs.items[order[q]];
      if( c.m.count == 0 ) {
        continue;
      }
      // bring the points up to the bodies' moves so far
      move_points( c, moved[c.a] - seen_a[order[q]], moved[c.b] - seen_b[order[q]] );
      seen_a[order[q]] = moved[c.a];
      seen_b[order[q]] = moved[c.b];
      fp64 deepest     = 0;
      for( uint32 k = 0; k < c.m.count; ++k ) {
        deepest = std::fmin( deepest, c.m.points[k].distance );
      }
      const fp64 overlap = ( -deepest - keep ) * share;
      if( overlap <= 0 ) {
        continue;
      }
      const body &ba = w.bodies[c.a];
      const body &bb = w.bodies[c.b];
      // the shares of the overlap each moves: the upper body all of it, else by inverse mass
      fp64 sa = 0, sb = 0;
      if( ba.inverse_mass == 0 && bb.inverse_mass == 0 ) {
        continue;
      } else if( ba.inverse_mass == 0 || level[c.a] < level[c.b] ) {
        sb = 1;
      } else if( bb.inverse_mass == 0 || level[c.b] < level[c.a] ) {
        sa = 1;
      } else {
        sa = ba.inverse_mass / ( ba.inverse_mass + bb.inverse_mass );
        sb = 1 - sa;
      }
      const vec3 da = c.m.normal * ( overlap * sa ), db = c.m.normal * ( -overlap * sb );
      moved[c.a] = moved[c.a] + da;
      moved[c.b] = moved[c.b] + db;
      move_points( c, da, db );
      seen_a[order[q]] = moved[c.a];
      seen_b[order[q]] = moved[c.b];
    }
    // the moves, and every contact's points brought up to them
    for( uint32 i = 0; i < w.count; ++i ) {
      body      &b = w.bodies[i];
      const fp64 d = len( moved[i] );
      b.position   = b.position + moved[i];
      if( !speed || d == 0 ) {
        continue;
      }
      const vec3 u  = moved[i] / d;
      const fp64 vn = dot( b.velocity, u ); // below 0: moving against the push, into the overlap
      const fp64 gn = dot( w.gravity, u );  // below 0: gravity drove it in
      if( vn < 0 && gn < 0 ) {
        // the time inside, at most a step: gravity adds no more than a step's worth per step
        const fp64 inside = std::fmin( d / -vn, h );
        const fp64 back   = std::fmin( -gn * inside, -vn ); // never turned around
        b.velocity        = b.velocity + u * back;
      }
    }
    for( uint32 i = 0; i < cs.count; ++i ) {
      contact_pair &c = cs.items[i];
      move_points( c, moved[c.a] - seen_a[i], moved[c.b] - seen_b[i] );
    }
    scratch.pop( scratch.pos() - mark );
  }
} // namespace solver
