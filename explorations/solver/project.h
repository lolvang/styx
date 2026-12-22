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
// Bodies held by joints are left out of that pass: moving a link without its neighbours opens its
// joints. Their contacts are projected after it, together with the joints and with rotation, in
// a few position passes that keep each joint's gap as it was, less the share of it projected
// away as well (project_joined).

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
    // leave the overlap that holds a contact's load, as much as the solver says for the point's
    // last force and stiffness (held_overlap in avbd.h): it stands in for the share of the force
    // not carried over, and without it a resting pile falls again every step. Not for bodies on
    // joints: it left their gaps as they were, and a pile on hinges gained twice the energy
    bool hold = true;
    // take back the speed gravity added over the distance moved: a body that fell d into
    // another spent about d / |v| inside it (at most a step) and gained g t, which a bounce would
    // return as height
    bool speed = true;
    // the most passes over the contacts and joints of jointed bodies, stopping early once all are
    // within a tenth of a millimetre; 0 projects them as loose bodies, which opens the joints
    uint32 joint_passes = 20;
    // the share of a joint's own error (its gap, a hinge's axes apart) projected away too, in
    // trees that touch something or have a limit or a spring; the solve then leaves the rest
    // alone (avbd_options::joints_projected). 0 leaves joint errors to the solve
    fp64 joint_share = 0.95;
  };

  // The overlap of a contact's point that holds its load, for load_share (held_overlap, a multiple
  // of the point's last force over its stiffness); 0 for a point that carried nothing.
  inline fp64 load_overlap( const contact_pair &c, uint32 k, fp64 load_share ) {
    const point_impulse &p     = c.impulse[k];
    const fp64           stiff = std::fmin( p.penalty[0], p.penalty_b[0] );
    return stiff > 0 && p.lambda_n < 0 ? load_share * -p.lambda_n / stiff : 0;
  }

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

  // Moves a body by the impulse-like p at arm, position only: its inverse mass and, when it may
  // turn, its inverse inertia.
  inline void push_body( body &b, const vec3 &p, const vec3 &arm, bool turns ) {
    b.position = b.position + p * b.inverse_mass;
    if( turns ) {
      b.rotation = rotation_step( b.rotation, b.inverse_inertia * cross( arm, p ), 1, true );
    }
  }

  // The inverse mass a body shows along n at arm.
  inline fp64 give_along( const body &b, const vec3 &n, const vec3 &arm, bool turns ) {
    const vec3 j = cross( arm, n );
    return b.inverse_mass + ( turns ? dot( j, b.inverse_inertia * j ) : 0 );
  }

  // Per body, whether its joint tree is one AVBD doesn't solve as free: it has a contact with
  // points, a limit or a spring.
  inline uint8 *held_trees(
    const world &w, const contact_set &cs, const joint_set &js, mem::arena_ref scratch
  ) {
    uint8  *held = scratch.push_array<uint8>( w.count );
    uint32 *root = scratch.push_array<uint32>( w.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      held[i] = 0;
      root[i] = i;
    }
    for( uint32 i = 0; i < cs.count; ++i ) {
      if( cs.items[i].m.count > 0 ) {
        held[cs.items[i].a] = held[cs.items[i].b] = 1;
      }
    }
    for( uint32 i = 0; i < js.count; ++i ) {
      const joint &j = js.items[i];
      if( j.limit || j.hertz > 0 ) {
        held[j.a] = held[j.b] = 1;
      }
      if( w.bodies[j.a].inverse_mass > 0 && w.bodies[j.b].inverse_mass > 0 ) {
        uint32 x = j.a, y = j.b;
        while( root[x] != x ) {
          x = root[x];
        }
        while( root[y] != y ) {
          y = root[y];
        }
        root[x] = y;
      }
    }
    for( uint32 i = 0; i < w.count; ++i ) {
      uint32 x = i;
      while( root[x] != x ) {
        x = root[x];
      }
      root[i] = x;
      if( held[i] ) {
        held[x] = 1;
      }
    }
    for( uint32 i = 0; i < w.count; ++i ) {
      held[i] = w.bodies[i].inverse_mass > 0 && held[root[i]] ? 1 : 0;
    }
    return held;
  }

  // Projects the overlaps of jointed bodies apart, their joints held: passes over their contacts,
  // then over the joints out and back. In a contact the lower body (by level) stands still, as in
  // the loose bodies' pass; a loose body only moves, a jointed one turns too.
  inline void project_joined(
    world &w, contact_set &cs, const joint_set &js, const uint8 *joined, const uint32 *level,
    fp64 keep, const project_options &o, mem::arena_ref scratch
  ) {
    const fp64   share  = o.share;
    const uint32 passes = o.joint_passes;
    // the distance each point must reach
    fp64 *target = scratch.push_array<fp64>( usize( cs.count ) * 4 + 1 );
    bool  any    = false;
    for( uint32 i = 0; i < cs.count; ++i ) {
      const contact_pair &c = cs.items[i];
      for( uint32 k = 0; k < c.m.count && ( joined[c.a] || joined[c.b] ); ++k ) {
        const fp64 over   = -c.m.points[k].distance - keep;
        target[4 * i + k] = over > 0 ? c.m.points[k].distance + over * share : -keep;
        any               = any || over > 0;
      }
    }
    // the errors the joints keep: whole, or in the held trees what joint_share leaves
    const uint8 *held = o.joint_share > 0 ? held_trees( w, cs, js, scratch ) : nullptr;
    vec3        *gap  = scratch.push_array<vec3>( js.count + 1 );
    vec3        *skew = scratch.push_array<vec3>( js.count + 1 );
    for( uint32 i = 0; i < js.count; ++i ) {
      const joint &j    = js.items[i];
      const body  &ba   = w.bodies[j.a];
      const body  &bb   = w.bodies[j.b];
      const bool   mend = held != nullptr && ( held[j.a] || held[j.b] ) && j.hertz == 0;
      const fp64   left = mend ? 1 - o.joint_share : 1;
      gap[i]            = ( ( ba.position + rotate( j.local_a, ba.rotation ) ) -
                            ( bb.position + rotate( j.local_b, bb.rotation ) ) ) *
                          left;
      skew[i] = j.hinge ?
                  cross( rotate( j.axis_a, ba.rotation ), rotate( j.axis_b, bb.rotation ) ) * left :
                  vec3( 0, 0, 0 );
      any     = any || mend;
    }
    if( !any ) {
      return;
    }
    update_inertia( w );
    const fp64 close = 1e-4;
    for( uint32 pass = 0; pass < passes; ++pass ) {
      fp64 worst = 0;
      for( uint32 i = 0; i < cs.count; ++i ) {
        contact_pair &c  = cs.items[i];
        body         &ba = w.bodies[c.a];
        body         &bb = w.bodies[c.b];
        if( ( !joined[c.a] && !joined[c.b] ) || both_fixed( w, c.a, c.b ) ) {
          continue;
        }
        const bool moves_a =
          ba.inverse_mass > 0 && ( bb.inverse_mass == 0 || level[c.a] >= level[c.b] );
        const bool moves_b =
          bb.inverse_mass > 0 && ( ba.inverse_mass == 0 || level[c.b] >= level[c.a] );
        const vec3 n = c.m.normal;
        for( uint32 k = 0; k < c.m.count; ++k ) {
          const vec3 ra    = rotate( c.local_a[k], ba.rotation );
          const vec3 rb    = rotate( c.local_b[k], bb.rotation );
          const fp64 apart = dot( n, ( ba.position + ra ) - ( bb.position + rb ) );
          const fp64 miss  = target[4 * i + k] - apart;
          if( miss <= 0 ) {
            continue;
          }
          worst           = std::fmax( worst, miss );
          const fp64 give = ( moves_a ? give_along( ba, n, ra, joined[c.a] ) : 0 ) +
                            ( moves_b ? give_along( bb, n, rb, joined[c.b] ) : 0 );
          const vec3 p    = n * ( miss / give );
          if( moves_a ) {
            push_body( ba, p, ra, joined[c.a] );
          }
          if( moves_b ) {
            push_body( bb, -p, rb, joined[c.b] );
          }
        }
      }
      for( uint32 q = 0; q < 2 * js.count; ++q ) {
        const uint32 i = q < js.count ? q : 2 * js.count - 1 - q;
        const joint &j = js.items[i];
        if( j.hertz > 0 || both_fixed( w, j.a, j.b ) ) {
          continue;
        }
        body &ba = w.bodies[j.a];
        body &bb = w.bodies[j.b];
        if( j.hinge ) {
          // the axes turned back onto each other
          const vec3 a    = rotate( j.axis_a, ba.rotation );
          const vec3 off  = cross( a, rotate( j.axis_b, bb.rotation ) ) - skew[i];
          const fp64 size = len( off );
          if( size > 1e-9 ) {
            worst         = std::fmax( worst, size );
            const vec3 u  = off / size;
            const vec3 ia = ba.inverse_inertia * u, ib = bb.inverse_inertia * u;
            const fp64 l = size / ( dot( u, ia ) + dot( u, ib ) );
            ba.rotation  = rotation_step( ba.rotation, ia * l, 1, true );
            bb.rotation  = rotation_step( bb.rotation, ib * -l, 1, true );
          }
        }
        const vec3 ra   = rotate( j.local_a, ba.rotation );
        const vec3 rb   = rotate( j.local_b, bb.rotation );
        const vec3 off  = ( ba.position + ra ) - ( bb.position + rb ) - gap[i];
        const fp64 size = len( off );
        if( size < 1e-9 ) {
          continue;
        }
        worst           = std::fmax( worst, size );
        const vec3 n    = off / size;
        const fp64 give = give_along( ba, n, ra, true ) + give_along( bb, n, rb, true );
        const vec3 p    = n * ( -size / give );
        push_body( ba, p, ra, true );
        push_body( bb, -p, rb, true );
      }
      if( worst < close ) {
        break;
      }
    }
    // the points where their bodies are now
    for( uint32 i = 0; i < cs.count; ++i ) {
      contact_pair &c  = cs.items[i];
      const body   &ba = w.bodies[c.a];
      const body   &bb = w.bodies[c.b];
      if( !joined[c.a] && !joined[c.b] ) {
        continue;
      }
      for( uint32 k = 0; k < c.m.count; ++k ) {
        manifold_point &m = c.m.points[k];
        m.point_a         = ba.position + rotate( c.local_a[k], ba.rotation );
        m.point_b         = bb.position + rotate( c.local_b[k], bb.rotation );
        m.distance        = dot( m.point_a - m.point_b, c.m.normal );
      }
    }
  }

  inline void project_overlaps(
    world &w, contact_set &cs, const joint_set &js, fp64 keep, fp64 load_share,
    const project_options &o, fp64 h, mem::arena_ref scratch
  ) {
    const fp64   share = o.share;
    const bool   speed = o.speed;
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
        const uint32 next = other[k];
        if( level[next] == never ) {
          level[next]   = level[i] + 1;
          queue[tail++] = next;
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
    // the bodies a joint holds, projected with their joints
    uint8 *joined = scratch.push_array<uint8>( w.count );
    vec3  *from   = scratch.push_array<vec3>( w.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      joined[i] = 0;
      from[i]   = w.bodies[i].position;
    }
    bool some = false;
    for( uint32 i = 0; i < js.count && o.joint_passes > 0; ++i ) {
      const joint &j = js.items[i];
      if( j.hertz == 0 && !both_fixed( w, j.a, j.b ) ) {
        joined[j.a] = w.bodies[j.a].inverse_mass > 0 ? 1 : 0;
        joined[j.b] = w.bodies[j.b].inverse_mass > 0 ? 1 : 0;
        some        = true;
      }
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
      if( c.m.count == 0 || joined[c.a] || joined[c.b] ) {
        continue;
      }
      // bring the points up to the bodies' moves so far
      move_points( c, moved[c.a] - seen_a[order[q]], moved[c.b] - seen_b[order[q]] );
      seen_a[order[q]] = moved[c.a];
      seen_b[order[q]] = moved[c.b];
      fp64 deepest     = 0;
      for( uint32 k = 0; k < c.m.count; ++k ) {
        deepest = std::fmin( deepest, c.m.points[k].distance + load_overlap( c, k, load_share ) );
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
      w.bodies[i].position = w.bodies[i].position + moved[i];
    }
    for( uint32 i = 0; i < cs.count; ++i ) {
      contact_pair &c = cs.items[i];
      move_points( c, moved[c.a] - seen_a[i], moved[c.b] - seen_b[i] );
    }
    if( some ) {
      project_joined( w, cs, js, joined, level, keep, o, scratch );
      // a loose body the chain moved took its other contacts' points along
      for( uint32 i = 0; i < cs.count; ++i ) {
        contact_pair &c = cs.items[i];
        if( joined[c.a] || joined[c.b] ) {
          continue;
        }
        const vec3 da = w.bodies[c.a].position - from[c.a] - moved[c.a];
        const vec3 db = w.bodies[c.b].position - from[c.b] - moved[c.b];
        if( dot( da, da ) + dot( db, db ) > 1e-24 ) {
          move_points( c, da, db );
        }
      }
      for( uint32 i = 0; i < w.count; ++i ) {
        const vec3 d = w.bodies[i].position - from[i];
        if( joined[i] || dot( d - moved[i], d - moved[i] ) > 1e-24 ) {
          moved[i] = d;
        }
      }
    }
    for( uint32 i = 0; i < w.count && speed; ++i ) {
      body      &b = w.bodies[i];
      const fp64 d = len( moved[i] );
      if( d == 0 ) {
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
    scratch.pop( scratch.pos() - mark );
  }
} // namespace solver
