#pragma once

#include "../../algo/algo.h"
#include "avbd_joint_helpers.inl"

// Overlaps of jointed bodies pushed apart before AVBD's solve, their joints held. Moving a link
// without its neighbours would open its joints, so contacts and joints are gone over together, with
// rotation, in a few passes. A joint keeps its gap as it was, or in a tree that touches something
// has most of it closed too. A tree of joints with no contact is closed whole instead.

namespace styx {
  namespace physics {
    namespace helpers {
      // Moves a body by the impulse-like p at arm, position only: its inverse mass and, when it may
      // turn, its inverse inertia.
      inline void push_body( body &b, const vec3 &p, const vec3 &arm, bool turns ) {
        b.position = b.position + p * b.inverse_mass;
        if( turns ) {
          b.rotation = rotation_step( b.rotation, b.inverse_inertia * cross( arm, p ), 1 );
        }
      }

      // The inverse mass a body shows along n at arm.
      inline fp64 give_along( const body &b, const vec3 &n, const vec3 &arm, bool turns ) {
        const vec3 j = cross( arm, n );
        return b.inverse_mass + ( turns ? dot( j, b.inverse_inertia * j ) : 0 );
      }

      // Per body, whether its joint tree is one AVBD doesn't solve as free: it has a contact with
      // points, a limit, a spring or friction.
      inline uint8 *held_trees( const world &w, mem::arena_ref scratch ) {
        const contact_set  &cs    = w.contacts;
        uint8              *held  = scratch.push_array<uint8>( w.body_count );
        algo::disjoint_sets trees = algo::make_disjoint_sets( w.body_count, scratch );
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
          held[i]        = 0;
        }
        for( uint32 i = 0; i < cs.count; ++i ) {
          if( cs.keys[i].count > 0 ) {
            held[cs.keys[i].a] = held[cs.keys[i].b] = 1;
          }
        }
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          if( !holds_moving( w, j ) ) {
            continue;
          }
          if( j.limit || j.tilt_limit || j.hertz > 0 || j.friction > 0 ) {
            held[j.a] = held[j.b] = 1;
          }
          if( w.bodies[j.a].inverse_mass > 0 && w.bodies[j.b].inverse_mass > 0 ) {
            algo::join( trees, j.a, j.b );
          }
        }
        algo::flatten( trees );
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
          if( held[i] ) {
            held[trees.root[i]] = 1;
          }
        }
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
          held[i]        = w.bodies[i].inverse_mass > 0 && held[trees.root[i]] ? 1 : 0;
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
      inline uint8 *close_trees(
        world &w, const vec3 *gap, const vec3 *skew, fp64 close, mem::arena_ref scratch
      ) {
        constexpr uint32   never = 0xffffffffu;
        const contact_set &cs    = w.contacts;
        const fp64         stiff = 1e6; // times the tree's largest mass: errors left are about 1e-6
        uint8             *closed = scratch.push_array<uint8>( w.joint_count + 1 );
        algo::disjoint_sets trees = algo::make_disjoint_sets( w.body_count, scratch );
        uint8              *skip  = scratch.push_array<uint8>( w.body_count + 1 );
        algo::edge         *ends  = scratch.push_array<algo::edge>( w.joint_count );
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
          skip[i]        = 0;
        }
        // the trees: joints that hold, between bodies that move
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          closed[i]      = 0;
          ends[i]        = algo::edge{ algo::no_group, algo::no_group };
          if( j.hertz > 0 || !holds_moving( w, j ) ) {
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
          if( cs.keys[i].count > 0 ) {
            skip[cs.keys[i].a] = skip[cs.keys[i].b] = 1;
          }
        }
        // a tree with one body to skip is skipped whole
        algo::flatten( trees );
        const uint32 *root = trees.root.data;
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
          if( skip[i] ) {
            skip[root[i]] = 1;
          }
        }
        // each body's joints
        const algo::key_groups by_body =
          algo::edges_by_node( { ends, w.joint_count }, w.body_count, scratch );
        const uint32 *first = by_body.first.data, *link = by_body.index.data;
        uint32       *order =
          scratch.push_array<uint32>( w.body_count + 1 ); // a tree's bodies, parents first
        uint32 *place = scratch.push_array<uint32>( w.body_count + 1 );
        uint32 *up    = scratch.push_array<uint32>( w.body_count + 1 ); // the joint to the parent
        mat6   *lhs   = scratch.push_array<mat6>( w.body_count + 1 );
        mat6   *over  = scratch.push_array<mat6>( w.body_count + 1 );
        vec6   *rhs   = scratch.push_array<vec6>( w.body_count + 1 );
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 t = w.active.slots[nth];
          if(
            root[t] != t || skip[t] || w.bodies[t].inverse_mass == 0 || first[t] == first[t + 1]
          ) {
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
              const joint &j     = w.joints[link[k]];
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
                const joint     &j    = w.joints[link[k]];
                const joint_miss e    = joint_miss_of( w, j, gap[link[k]], skew[link[k]] );
                const bool       is_a = j.a == i;
                const vec3       arm  = is_a ? e.ra : e.rb;
                const vec3       back = is_a ? e.rb : e.ra;
                const vec3       f    = e.off * ( is_a ? -kl : kl );
                const fp64       kn   = j.hinge ? ka : 0;
                // turning A by w changes the axes' cross product by -( w - n ( n . w ) )
                const vec3 l = cross( arm, f ) +
                               ( e.turn - e.axis * dot( e.axis, e.turn ) ) * ( is_a ? kn : -kn );
                worst        = std::fmax( worst, std::fmax( len( e.off ), len( e.turn ) ) );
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
              const joint  &j    = w.joints[up[q]];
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
            rhs[0] = solve6( factor6_of( lhs[0] ), rhs[0] );
            for( uint32 q = 0; q < count; ++q ) {
              if( q > 0 ) {
                const joint &j  = w.joints[up[q]];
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
              b.rotation   = rotation_step( b.rotation, vec3( d.v[3], d.v[4], d.v[5] ), 1 );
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

      // Projects the overlaps of jointed bodies apart, their joints held: passes over their
      // contacts, then over the joints out and back. In a contact the lower body (by level) stands
      // still, as in the loose bodies' pass; a loose body only moves, a jointed one turns too.
      inline void push_joined_apart(
        world &w, const moved_points &points, const uint8 *joined, const uint32 *level,
        const avbd_tuning &t, mem::arena_ref scratch
      ) {
        const contact_set &cs = w.contacts;
        // the distance each point must reach
        fp64 *target =
          scratch.push_array<fp64>( usize( cs.count ) * geometric::manifold_point_room + 1 );
        bool any = false;
        for( uint32 i = 0; i < cs.count; ++i ) {
          const contact_key &c = cs.keys[i];
          for( uint32 k = 0; k < c.count && ( joined[c.a] || joined[c.b] ); ++k ) {
            const fp64 distance = points_of( cs, points, i )[k].distance;
            const fp64 over     = -distance;
            target[geometric::manifold_point_room * i + k] =
              over > 0 ? distance + over * t.push_apart : 0;
            any = any || over > 0;
          }
        }
        // the errors the joints keep: whole, or in the held trees what joint_closed leaves
        const uint8 *held = held_trees( w, scratch );
        vec3        *gap  = scratch.push_array<vec3>( w.joint_count + 1 );
        vec3        *skew = scratch.push_array<vec3>( w.joint_count + 1 );
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          gap[i] = skew[i] = vec3( 0, 0, 0 );
          if( !holds_moving( w, j ) ) {
            continue;
          }
          const body &ba   = w.bodies[j.a];
          const body &bb   = w.bodies[j.b];
          const bool  mend = ( held[j.a] || held[j.b] ) && j.hertz == 0;
          const fp64  left = mend ? 1 - t.joint_closed : 1;
          gap[i]           = ( ( ba.position + rotate( j.local_a, ba.rotation ) ) -
                               ( bb.position + rotate( j.local_b, bb.rotation ) ) ) *
                             left;
          skew[i] =
            j.hinge ?
              cross( rotate( j.axis_a, ba.rotation ), rotate( j.axis_b, bb.rotation ) ) * left :
              vec3( 0, 0, 0 );
          any = any || mend;
        }
        if( !any ) {
          return;
        }
        update_inertia( w );
        const fp64   close  = 1e-4;
        const uint8 *closed = close_trees( w, gap, skew, close, scratch );
        // The contacts and joints to pass over, and the islands they make: bodies that move and
        // touch or hang together. An island is done when a pass finds it close; the others don't
        // reach it.
        uint32             *contacts      = scratch.push_array<uint32>( cs.count + 1 );
        uint32             *links         = scratch.push_array<uint32>( w.joint_count + 1 );
        fp64               *worst         = scratch.push_array<fp64>( w.body_count );
        algo::disjoint_sets islands       = algo::make_disjoint_sets( w.body_count, scratch );
        uint32              contact_count = 0, link_count = 0;
        for( uint32 i = 0; i < cs.count; ++i ) {
          const contact_key &c = cs.keys[i];
          if( c.count > 0 && ( joined[c.a] || joined[c.b] ) ) {
            contacts[contact_count++] = i;
            join_moving( islands, w, c.a, c.b );
          }
        }
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          if( j.hertz > 0 || !holds_moving( w, j ) || closed[i] ) {
            continue;
          }
          links[link_count++] = i;
          join_moving( islands, w, j.a, j.b );
        }
        algo::flatten( islands );
        const uint32 *root = islands.root.data;
        for( uint32 pass = 0; pass < t.joint_passes && contact_count + link_count > 0; ++pass ) {
          for( uint32 nth = 0; nth < w.active.count; ++nth ) {
            const uint32 i = w.active.slots[nth];
            worst[i]       = 0;
          }
          for( uint32 at = 0; at < contact_count; ++at ) {
            const uint32           i       = contacts[at];
            const contact_key     &c       = cs.keys[i];
            const contact_anchors &anchors = cs.anchors[i];
            body                  &ba      = w.bodies[c.a];
            body                  &bb      = w.bodies[c.b];
            fp64                  &off     = worst[root[ba.inverse_mass > 0 ? c.a : c.b]];
            const bool             moves_a =
              ba.inverse_mass > 0 && ( bb.inverse_mass == 0 || level[c.a] >= level[c.b] );
            const bool moves_b =
              bb.inverse_mass > 0 && ( ba.inverse_mass == 0 || level[c.b] >= level[c.a] );
            const vec3 n = cs.manifolds[i].normal;
            for( uint32 k = 0; k < c.count; ++k ) {
              const vec3 ra    = rotate( anchors.local_a[k], ba.rotation );
              const vec3 rb    = rotate( anchors.local_b[k], bb.rotation );
              const fp64 apart = dot( n, ( ba.position + ra ) - ( bb.position + rb ) );
              const fp64 miss  = target[geometric::manifold_point_room * i + k] - apart;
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
            const joint &j    = w.joints[i];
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
                ba.rotation  = rotation_step( ba.rotation, ia * l, 1 );
                bb.rotation  = rotation_step( bb.rotation, ib * -l, 1 );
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
            const contact_key &c = cs.keys[contacts[at]];
            if( worst[root[w.bodies[c.a].inverse_mass > 0 ? c.a : c.b]] >= close ) {
              contacts[kept++] = contacts[at];
            }
          }
          contact_count = kept;
          kept          = 0;
          for( uint32 at = 0; at < link_count; ++at ) {
            const joint &j = w.joints[links[at]];
            if( worst[root[w.bodies[j.a].inverse_mass > 0 ? j.a : j.b]] >= close ) {
              links[kept++] = links[at];
            }
          }
          link_count = kept;
        }
        // the points where their bodies are now
        for( uint32 i = 0; i < cs.count; ++i ) {
          const contact_key     &c       = cs.keys[i];
          const contact_anchors &anchors = cs.anchors[i];
          const vec3            &n       = cs.manifolds[i].normal;
          const body            &ba      = w.bodies[c.a];
          const body            &bb      = w.bodies[c.b];
          if( !joined[c.a] && !joined[c.b] ) {
            continue;
          }
          geometric::manifold_point *own = copy_of( cs, points, i );
          for( uint32 k = 0; k < c.count; ++k ) {
            geometric::manifold_point &m = own[k];
            m.point_a                    = ba.position + rotate( anchors.local_a[k], ba.rotation );
            m.point_b                    = bb.position + rotate( anchors.local_b[k], bb.rotation );
            m.distance                   = dot( m.point_a - m.point_b, n );
          }
        }
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
