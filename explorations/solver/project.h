#pragma once
#include "avbd.h"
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
// away as well (project_joined). A joint tree with no contact is solved whole instead of in
// passes (project_trees).

namespace solver {
  // The overlap of a contact's point that holds its load, for load_share (held_overlap, a multiple
  // of the point's last force over its stiffness); 0 for a point that carried nothing.
  inline fp64 load_overlap(
    const avbd_contact_memory *memory, uint32 i, uint32 k, fp64 load_share
  ) {
    if( memory == nullptr ) {
      return 0;
    }
    const avbd_point_memory &p     = memory[i].point[k];
    const fp64               stiff = std::fmin( p.penalty[0], p.penalty[1] );
    return stiff > 0 && p.lambda_n < 0 ? load_share * -p.lambda_n / stiff : 0;
  }

  // Moves a contact's points with its bodies' moves da and db: the points with each body, the
  // distance by the change along the normal (B to A).
  inline void move_points(
    const contact_pair &c, contact_points &at, const vec3 &da, const vec3 &db
  ) {
    const fp64 along = dot( c.m.normal, da - db );
    for( uint32 k = 0; k < c.m.count; ++k ) {
      at.p[k].point_a = at.p[k].point_a + da;
      at.p[k].point_b = at.p[k].point_b + db;
      at.p[k].distance += along;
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
    uint8              *held  = scratch.push_array<uint8>( w.count );
    algo::disjoint_sets trees = algo::make_disjoint_sets( w.count, scratch );
    for( uint32 i = 0; i < w.count; ++i ) {
      held[i] = 0;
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
        algo::join( trees, j.a, j.b );
      }
    }
    algo::flatten( trees );
    for( uint32 i = 0; i < w.count; ++i ) {
      if( held[i] ) {
        held[trees.root[i]] = 1;
      }
    }
    for( uint32 i = 0; i < w.count; ++i ) {
      held[i] = w.bodies[i].inverse_mass > 0 && held[trees.root[i]] ? 1 : 0;
    }
    return held;
  }

  // How far a joint is from its targets: its anchors' gap past `gap`, and a hinge's axes' cross
  // product past `skew`.
  struct joint_miss {
    vec3 ra, rb, axis, off, turn;
  };

  inline joint_miss joint_miss_of(
    const world &w, const joint &j, const vec3 &gap, const vec3 &skew
  ) {
    const body &ba = w.bodies[j.a];
    const body &bb = w.bodies[j.b];
    joint_miss  e;
    e.ra   = rotate( j.local_a, ba.rotation );
    e.rb   = rotate( j.local_b, bb.rotation );
    e.off  = ( ba.position + e.ra ) - ( bb.position + e.rb ) - gap;
    e.axis = vec3( 0, 0, 0 );
    e.turn = vec3( 0, 0, 0 );
    if( j.hinge ) {
      e.axis = rotate( j.axis_a, ba.rotation );
      e.turn = cross( e.axis, rotate( j.axis_b, bb.rotation ) ) - skew;
    }
    return e;
  }

  // Adds ( I, [ra]x )^T k ( I, [rb]x ) to m, and with a hinge ka ( 1 - n n^T ) to its turns.
  inline void add_stiffness(
    mat6 &m, const vec3 &ra, const vec3 &rb, const vec3 &n, fp64 k, fp64 ka
  ) {
    const vec3 e[3] = { vec3( 1, 0, 0 ), vec3( 0, 1, 0 ), vec3( 0, 0, 1 ) };
    for( int i = 0; i < 3; ++i ) {
      const vec3 a = cross( ra, e[i] ), b = cross( rb, e[i] );
      const fp64 ja[3] = { a.x, a.y, a.z }, jb[3] = { b.x, b.y, b.z };
      m.m[i][i] += k;
      for( int x = 0; x < 3; ++x ) {
        m.m[3 + x][i] += k * ja[x];
        m.m[i][3 + x] += k * jb[x];
        for( int y = 0; y < 3; ++y ) {
          m.m[3 + x][3 + y] += k * ja[x] * jb[y];
        }
      }
    }
    const fp64 nn[3] = { n.x, n.y, n.z };
    for( int x = 0; x < 3; ++x ) {
      m.m[3 + x][3 + x] += ka;
      for( int y = 0; y < 3; ++y ) {
        m.m[3 + x][3 + y] -= ka * nn[x] * nn[y];
      }
    }
  }

  // Closes the joints of every tree that has no contact and no loop, each tree whole: the least
  // move, weighed by mass, that brings all its joints to their targets, by a very stiff spring
  // in each joint and one elimination from the leaves to the root. A second or third time only
  // when the turns were large enough to leave an error. Returns the joints it closed.
  inline uint8 *project_trees(
    world &w, const contact_set &cs, const joint_set &js, const vec3 *gap, const vec3 *skew,
    fp64 close, mem::arena_ref scratch
  ) {
    constexpr uint32    never  = 0xffffffffu;
    const fp64          stiff  = 1e6; // times the tree's largest mass: errors left are about 1e-6
    uint8              *closed = scratch.push_array<uint8>( js.count + 1 );
    algo::disjoint_sets trees  = algo::make_disjoint_sets( w.count, scratch );
    uint8              *skip   = scratch.push_array<uint8>( w.count + 1 );
    algo::edge         *ends   = scratch.push_array<algo::edge>( js.count );
    for( uint32 i = 0; i < w.count; ++i ) {
      skip[i] = 0;
    }
    // the trees: joints that hold, between bodies that move
    for( uint32 i = 0; i < js.count; ++i ) {
      const joint &j = js.items[i];
      closed[i]      = 0;
      ends[i]        = algo::edge{ algo::no_group, algo::no_group };
      if( j.hertz > 0 || both_fixed( w, j.a, j.b ) ) {
        continue;
      }
      ends[i] = algo::edge{ j.a, j.b };
      if( w.bodies[j.a].inverse_mass == 0 || w.bodies[j.b].inverse_mass == 0 ) {
        continue;
      }
      if( !algo::join( trees, j.a, j.b ) ) {
        skip[j.a] = 1; // a loop
      }
    }
    for( uint32 i = 0; i < cs.count; ++i ) {
      if( cs.items[i].m.count > 0 ) {
        skip[cs.items[i].a] = skip[cs.items[i].b] = 1;
      }
    }
    // a tree with one body to skip is skipped whole
    algo::flatten( trees );
    const uint32 *root = trees.root.data;
    for( uint32 i = 0; i < w.count; ++i ) {
      if( skip[i] ) {
        skip[root[i]] = 1;
      }
    }
    // each body's joints
    const algo::key_groups by_body = algo::edges_by_node( { ends, js.count }, w.count, scratch );
    const uint32          *first = by_body.first.data, *link = by_body.index.data;
    uint32 *order = scratch.push_array<uint32>( w.count + 1 ); // a tree's bodies, parents first
    uint32 *place = scratch.push_array<uint32>( w.count + 1 );
    uint32 *up    = scratch.push_array<uint32>( w.count + 1 ); // the joint to the parent
    mat6   *lhs   = scratch.push_array<mat6>( w.count + 1 );
    mat6   *over  = scratch.push_array<mat6>( w.count + 1 );
    vec6   *rhs   = scratch.push_array<vec6>( w.count + 1 );
    for( uint32 t = 0; t < w.count; ++t ) {
      if( root[t] != t || skip[t] || w.bodies[t].inverse_mass == 0 || first[t] == first[t + 1] ) {
        continue;
      }
      uint32 count = 1;
      order[0]     = t;
      place[t]     = 0;
      up[0]        = never;
      fp64 mass = 0, turn = 0;
      for( uint32 q = 0; q < count; ++q ) {
        const uint32 i = order[q];
        const mat3   m = mat3( w.bodies[i].rotation );
        const mat3   I = m * w.bodies[i].inertia_local * transpose( m );
        mass           = std::fmax( mass, 1 / w.bodies[i].inverse_mass );
        turn           = std::fmax( turn, I( 0, 0 ) + I( 1, 1 ) + I( 2, 2 ) );
        for( uint32 k = first[i]; k < first[i + 1]; ++k ) {
          const joint &j     = js.items[link[k]];
          const uint32 other = j.a == i ? j.b : j.a;
          closed[link[k]]    = 1;
          if( link[k] != up[q] && w.bodies[other].inverse_mass > 0 ) {
            order[count] = other;
            place[other] = count;
            up[count++]  = link[k];
          }
        }
      }
      const fp64 kl = stiff * mass, ka = stiff * turn;
      for( uint32 pass = 0; pass < 3; ++pass ) {
        fp64 worst = 0;
        for( uint32 q = 0; q < count; ++q ) {
          const body &b = w.bodies[order[q]];
          const mat3  m = mat3( b.rotation );
          const mat3  I = m * b.inertia_local * transpose( m );
          for( int r = 0; r < 6; ++r ) {
            rhs[q].v[r] = 0;
            for( int c = 0; c < 6; ++c ) {
              over[q].m[r][c] = 0;
              lhs[q].m[r][c]  = r >= 3 && c >= 3 ? I( uint32( r - 3 ), uint32( c - 3 ) ) :
                                r == c           ? 1 / b.inverse_mass :
                                                   0;
            }
          }
        }
        for( uint32 q = 0; q < count; ++q ) {
          const uint32 i = order[q];
          for( uint32 k = first[i]; k < first[i + 1]; ++k ) {
            const joint     &j    = js.items[link[k]];
            const joint_miss e    = joint_miss_of( w, j, gap[link[k]], skew[link[k]] );
            const bool       is_a = j.a == i;
            const vec3       arm  = is_a ? e.ra : e.rb;
            const vec3       back = is_a ? e.rb : e.ra;
            const vec3       f    = e.off * ( is_a ? -kl : kl );
            const fp64       kn   = j.hinge ? ka : 0;
            // turning A by w changes the axes' cross product by -( w - n ( n . w ) )
            const vec3 l =
              cross( arm, f ) + ( e.turn - e.axis * dot( e.axis, e.turn ) ) * ( is_a ? kn : -kn );
            worst = std::fmax( worst, std::fmax( len( e.off ), len( e.turn ) ) );
            add_stiffness( lhs[q], arm, arm, e.axis, kl, kn );
            if( link[k] == up[q] ) {
              add_stiffness( over[q], arm, back, e.axis, -kl, -kn );
            }
            rhs[q].v[0] += f.x;
            rhs[q].v[1] += f.y;
            rhs[q].v[2] += f.z;
            rhs[q].v[3] += l.x;
            rhs[q].v[4] += l.y;
            rhs[q].v[5] += l.z;
          }
        }
        if( worst < close ) {
          break;
        }
        for( uint32 q = count - 1; q > 0; --q ) {
          const joint  &j    = js.items[up[q]];
          const uint32  into = place[j.a == order[q] ? j.b : j.a];
          const factor6 f    = factor6_of( lhs[q] );
          const mat6    x    = solve6_columns( f, over[q] );
          for( int r = 0; r < 6; ++r ) {
            for( int k = 0; k < 6; ++k ) {
              for( int c = 0; c <= r; ++c ) {
                lhs[into].m[r][c] -= over[q].m[k][r] * x.m[k][c];
              }
              rhs[into].v[r] -= x.m[k][r] * rhs[q].v[k];
            }
          }
          rhs[q]  = solve6( f, rhs[q] );
          over[q] = x;
        }
        rhs[0] = solve6( lhs[0], rhs[0] );
        for( uint32 q = 0; q < count; ++q ) {
          if( q > 0 ) {
            const joint &j  = js.items[up[q]];
            const vec6  &dp = rhs[place[j.a == order[q] ? j.b : j.a]];
            for( int r = 0; r < 6; ++r ) {
              for( int k = 0; k < 6; ++k ) {
                rhs[q].v[r] -= over[q].m[r][k] * dp.v[k];
              }
            }
          }
          body      &b = w.bodies[order[q]];
          const vec6 d = rhs[q];
          b.position   = b.position + vec3( d.v[0], d.v[1], d.v[2] );
          b.rotation   = rotation_step( b.rotation, vec3( d.v[3], d.v[4], d.v[5] ), 1, true );
        }
      }
    }
    return closed;
  }

  // Joins two bodies' sets when both move.
  inline void join_moving( algo::disjoint_sets &sets, const world &w, uint32 a, uint32 b ) {
    if( w.bodies[a].inverse_mass > 0 && w.bodies[b].inverse_mass > 0 ) {
      algo::join( sets, a, b );
    }
  }

  // Projects the overlaps of jointed bodies apart, their joints held: passes over their contacts,
  // then over the joints out and back. In a contact the lower body (by level) stands still, as in
  // the loose bodies' pass; a loose body only moves, a jointed one turns too.
  inline void project_joined(
    world &w, contact_points *points, const uint8 *joined, const uint32 *level, fp64 keep,
    const project_options &o, mem::arena_ref scratch
  ) {
    const contact_set &cs     = w.contacts;
    const joint_set   &js     = w.joints;
    const fp64         share  = o.share;
    const uint32       passes = o.joint_passes;
    // the distance each point must reach
    fp64 *target = scratch.push_array<fp64>( usize( cs.count ) * manifold_point_room + 1 );
    bool  any    = false;
    for( uint32 i = 0; i < cs.count; ++i ) {
      const contact_pair &c = cs.items[i];
      for( uint32 k = 0; k < c.m.count && ( joined[c.a] || joined[c.b] ); ++k ) {
        const fp64 distance                 = points[i].p[k].distance;
        const fp64 over                     = -distance - keep;
        target[manifold_point_room * i + k] = over > 0 ? distance + over * share : -keep;
        any                                 = any || over > 0;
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
    const fp64   close = 1e-4;
    const uint8 *closed =
      o.joint_trees ? project_trees( w, cs, js, gap, skew, close, scratch ) : nullptr;
    // The contacts and joints to pass over, and the islands they make: bodies that move and touch
    // or hang together. An island is done when a pass finds it close; the others don't reach it.
    uint32             *contacts      = scratch.push_array<uint32>( cs.count + 1 );
    uint32             *links         = scratch.push_array<uint32>( js.count + 1 );
    fp64               *worst         = scratch.push_array<fp64>( w.count );
    algo::disjoint_sets islands       = algo::make_disjoint_sets( w.count, scratch );
    uint32              contact_count = 0, link_count = 0;
    for( uint32 i = 0; i < cs.count; ++i ) {
      const contact_pair &c = cs.items[i];
      if( c.m.count > 0 && ( joined[c.a] || joined[c.b] ) && !both_fixed( w, c.a, c.b ) ) {
        contacts[contact_count++] = i;
        join_moving( islands, w, c.a, c.b );
      }
    }
    for( uint32 i = 0; i < js.count; ++i ) {
      const joint &j = js.items[i];
      if( j.hertz > 0 || both_fixed( w, j.a, j.b ) || ( closed != nullptr && closed[i] ) ) {
        continue;
      }
      links[link_count++] = i;
      join_moving( islands, w, j.a, j.b );
    }
    algo::flatten( islands );
    const uint32 *root = islands.root.data;
    for( uint32 pass = 0; pass < passes && contact_count + link_count > 0; ++pass ) {
      for( uint32 i = 0; i < w.count; ++i ) {
        worst[i] = 0;
      }
      for( uint32 at = 0; at < contact_count; ++at ) {
        const uint32        i   = contacts[at];
        const contact_pair &c   = cs.items[i];
        body               &ba  = w.bodies[c.a];
        body               &bb  = w.bodies[c.b];
        fp64               &off = worst[root[ba.inverse_mass > 0 ? c.a : c.b]];
        const bool          moves_a =
          ba.inverse_mass > 0 && ( bb.inverse_mass == 0 || level[c.a] >= level[c.b] );
        const bool moves_b =
          bb.inverse_mass > 0 && ( ba.inverse_mass == 0 || level[c.b] >= level[c.a] );
        const vec3 n = c.m.normal;
        for( uint32 k = 0; k < c.m.count; ++k ) {
          const vec3 ra    = rotate( c.local_a[k], ba.rotation );
          const vec3 rb    = rotate( c.local_b[k], bb.rotation );
          const fp64 apart = dot( n, ( ba.position + ra ) - ( bb.position + rb ) );
          const fp64 miss  = target[manifold_point_room * i + k] - apart;
          if( miss <= 0 ) {
            continue;
          }
          off             = std::fmax( off, miss );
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
      for( uint32 q = 0; q < 2 * link_count; ++q ) {
        const uint32 i    = links[q < link_count ? q : 2 * link_count - 1 - q];
        const joint &j    = js.items[i];
        body        &ba   = w.bodies[j.a];
        body        &bb   = w.bodies[j.b];
        fp64        &most = worst[root[ba.inverse_mass > 0 ? j.a : j.b]];
        if( j.hinge ) {
          // the axes turned back onto each other
          const vec3 a    = rotate( j.axis_a, ba.rotation );
          const vec3 off  = cross( a, rotate( j.axis_b, bb.rotation ) ) - skew[i];
          const fp64 size = len( off );
          if( size > 1e-9 ) {
            most          = std::fmax( most, size );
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
        most            = std::fmax( most, size );
        const vec3 n    = off / size;
        const fp64 give = give_along( ba, n, ra, true ) + give_along( bb, n, rb, true );
        const vec3 p    = n * ( -size / give );
        push_body( ba, p, ra, true );
        push_body( bb, -p, rb, true );
      }
      // the islands that aren't close yet, in the same order
      uint32 kept = 0;
      for( uint32 at = 0; at < contact_count; ++at ) {
        const contact_pair &c = cs.items[contacts[at]];
        if( worst[root[w.bodies[c.a].inverse_mass > 0 ? c.a : c.b]] >= close ) {
          contacts[kept++] = contacts[at];
        }
      }
      contact_count = kept;
      kept          = 0;
      for( uint32 at = 0; at < link_count; ++at ) {
        const joint &j = js.items[links[at]];
        if( worst[root[w.bodies[j.a].inverse_mass > 0 ? j.a : j.b]] >= close ) {
          links[kept++] = links[at];
        }
      }
      link_count = kept;
    }
    // the points where their bodies are now
    for( uint32 i = 0; i < cs.count; ++i ) {
      const contact_pair &c  = cs.items[i];
      const body         &ba = w.bodies[c.a];
      const body         &bb = w.bodies[c.b];
      if( !joined[c.a] && !joined[c.b] ) {
        continue;
      }
      for( uint32 k = 0; k < c.m.count; ++k ) {
        manifold_point &m = points[i].p[k];
        m.point_a         = ba.position + rotate( c.local_a[k], ba.rotation );
        m.point_b         = bb.position + rotate( c.local_b[k], bb.rotation );
        m.distance        = dot( m.point_a - m.point_b, c.m.normal );
      }
    }
  }

  // Moves the bodies apart, and `points` with them, the contacts' points as the manifolds have
  // them. `memory` (null: none) and `load_share` are for the overlap that holds a load; past
  // `keep` and that, each overlap is projected by o.share.
  inline void project_overlaps(
    world &w, contact_points *points, const avbd_contact_memory *memory, fp64 keep, fp64 load_share,
    const project_options &o, fp64 h, mem::arena_ref scratch
  ) {
    const contact_set &cs    = w.contacts;
    const joint_set   &js    = w.joints;
    const fp64         share = o.share;
    const bool         speed = o.speed;
    const usize        mark  = scratch.pos();
    const uint32       never = 0xffffffffu;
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
    // the contacts at each body
    algo::edge *ends = scratch.push_array<algo::edge>( cs.count );
    for( uint32 i = 0; i < cs.count; ++i ) {
      const contact_pair &c = cs.items[i];
      ends[i] =
        c.m.count > 0 ? algo::edge{ c.a, c.b } : algo::edge{ algo::no_group, algo::no_group };
    }
    const algo::key_groups by_body = algo::edges_by_node( { ends, cs.count }, w.count, scratch );
    while( head < tail ) {
      const uint32 i = queue[head++];
      for( uint32 k = by_body.first[i]; k < by_body.first[i + 1]; ++k ) {
        const algo::edge e    = ends[by_body.index[k]];
        const uint32     next = e.a == i ? e.b : e.a;
        if( level[next] == never ) {
          level[next]   = level[i] + 1;
          queue[tail++] = next;
        }
      }
    }
    // the contacts by their lower body's level, floating groups last
    uint32 most = 0;
    for( uint32 i = 0; i < w.count; ++i ) {
      if( level[i] != never && level[i] > most ) {
        most = level[i];
      }
    }
    uint32 *bucket = scratch.push_array<uint32>( cs.count );
    for( uint32 i = 0; i < cs.count; ++i ) {
      const contact_pair &c  = cs.items[i];
      const uint32        lo = level[c.a] < level[c.b] ? level[c.a] : level[c.b];
      bucket[i]              = lo == never ? most + 1 : lo;
    }
    const uint32 *order = algo::group_by_key( { bucket, cs.count }, most + 2, scratch ).index.data;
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
      const contact_pair &c = cs.items[order[q]];
      if( c.m.count == 0 || joined[c.a] || joined[c.b] ) {
        continue;
      }
      // bring the points up to the bodies' moves so far
      move_points(
        c, points[order[q]], moved[c.a] - seen_a[order[q]], moved[c.b] - seen_b[order[q]]
      );
      seen_a[order[q]] = moved[c.a];
      seen_b[order[q]] = moved[c.b];
      fp64 deepest     = 0;
      for( uint32 k = 0; k < c.m.count; ++k ) {
        deepest = std::fmin(
          deepest, points[order[q]].p[k].distance + load_overlap( memory, order[q], k, load_share )
        );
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
      move_points( c, points[order[q]], da, db );
      seen_a[order[q]] = moved[c.a];
      seen_b[order[q]] = moved[c.b];
    }
    // the moves, and every contact's points brought up to them
    for( uint32 i = 0; i < w.count; ++i ) {
      w.bodies[i].position = w.bodies[i].position + moved[i];
    }
    for( uint32 i = 0; i < cs.count; ++i ) {
      const contact_pair &c = cs.items[i];
      move_points( c, points[i], moved[c.a] - seen_a[i], moved[c.b] - seen_b[i] );
    }
    if( some ) {
      project_joined( w, points, joined, level, keep, o, scratch );
      // a loose body the chain moved took its other contacts' points along
      for( uint32 i = 0; i < cs.count; ++i ) {
        const contact_pair &c = cs.items[i];
        if( joined[c.a] || joined[c.b] ) {
          continue;
        }
        const vec3 da = w.bodies[c.a].position - from[c.a] - moved[c.a];
        const vec3 db = w.bodies[c.b].position - from[c.b] - moved[c.b];
        if( dot( da, da ) + dot( db, db ) > 1e-24 ) {
          move_points( c, points[i], da, db );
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
