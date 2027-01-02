#pragma once

#include "../../algo/algo.h"
#include "avbd_joint_helpers.inl"

// Overlaps of jointed bodies pushed apart before AVBD's solve, their joints held. Moving a link
// without its neighbours would open its joints, so a machine, all that joints hold together, is
// moved whole: one elimination from its leaves to its root finds the least move that parts it from
// what it touches and keeps every joint. Machines go from the ground up, as the loose bodies do.
// Going over contacts and joints one at a time needs hundreds of passes for the same in a long
// chain or with a heavy load. It is done only where joints make a ring.
//
// A joint keeps its gap as it was, or in a tree that touches something has most of it closed too.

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

      // A contact point's arms from its bodies' centres, as the bodies are turned now.
      struct point_arms {
        vec3 ra, rb;
      };
      inline point_arms point_arms_of(
        const contact_anchors &anchors, uint32 k, const body &ba, const body &bb
      ) {
        return {
          rotate( anchors.local_a[k], ba.rotation ), rotate( anchors.local_b[k], bb.rotation )
        };
      }

      // Per body, whether its joint tree is one AVBD doesn't solve as free: it has a contact with
      // points, a limit, a spring or friction.
      inline uint8 *held_trees(
        const world &w, col::slice<const uint32> touched, mem::arena_ref scratch
      ) {
        const contact_set  &cs    = w.contacts;
        uint8              *held  = scratch.push_array<uint8>( w.body_count );
        algo::disjoint_sets trees = listed_sets( w, scratch );
        for( const uint32 i : touched ) {
          held[i] = 0;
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
          join_moving( trees, w, j.a, j.b );
        }
        algo::flatten( trees, listed_slots( w ) );
        for( const uint32 i : touched ) {
          if( held[i] ) {
            held[trees.root[i]] = 1;
          }
        }
        for( const uint32 i : touched ) {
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

      // Bodies that joints hold together without a ring, any number of joints between two of them:
      // what is solved whole.
      struct joint_machines {
        uint32           count;
        const uint32    *from;     // per machine its first place, and one more
        const uint32    *body;     // machine by machine, parents before their children
        const uint32    *parent;   // per place, the parent's; its own for the first
        const uint32    *place;    // per body of the world, only for those in a machine
        const uint32    *machine;  // per body of the world, no_machine for one in none
        algo::key_groups links;    // the joints at each body
        algo::key_groups touching; // the contacts at each body
      };
      constexpr uint32 no_machine = 0xffffffffu;

      // Finds them, with 24 bytes per body and 16 per joint from scratch. touching: the contacts at
      // each body.
      inline joint_machines find_machines(
        const world &w, col::slice<const uint32> touched, const algo::key_groups &touching,
        mem::arena_ref scratch
      ) {
        algo::edge *ends = scratch.push_array<algo::edge>( w.joint_count );
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          ends[i]        = holds_rigidly( w, j ) ? algo::edge{ j.a, j.b } :
                                                   algo::edge{ algo::no_group, algo::no_group };
        }
        joint_machines m;
        m.links =
          algo::edges_by_node( { ends, w.joint_count }, w.body_count, listed_slots( w ), scratch );
        m.touching      = touching;
        uint32 *from    = scratch.push_array<uint32>( w.body_count + 1 );
        uint32 *body    = scratch.push_array<uint32>( w.body_count + 1 );
        uint32 *parent  = scratch.push_array<uint32>( w.body_count + 1 );
        uint32 *place   = scratch.push_array<uint32>( w.body_count + 1 );
        uint32 *machine = scratch.push_array<uint32>( w.body_count + 1 );
        uint8  *seen    = scratch.push_array<uint8>( w.body_count + 1 );
        for( const uint32 i : touched ) {
          machine[i] = no_machine;
          seen[i]    = 0;
        }
        const uint32 *first = m.links.first.data, *link = m.links.index.data;
        m.count = 0;
        from[0] = 0;
        for( const uint32 t : touched ) {
          if( seen[t] || w.bodies[t].inverse_mass == 0 || first[t] == first[t + 1] ) {
            continue;
          }
          const uint32 begin = from[m.count];
          uint32       count = begin + 1;
          bool         ring  = false;
          body[begin]        = t;
          parent[begin]      = begin;
          place[t]           = begin;
          seen[t]            = 1;
          for( uint32 q = begin; q < count; ++q ) {
            const uint32 i = body[q];
            for( uint32 k = first[i]; k < first[i + 1]; ++k ) {
              const joint &j     = w.joints[link[k]];
              const uint32 other = other_of( j, i );
              if( w.bodies[other].inverse_mass == 0 ) {
                continue;
              }
              if( !seen[other] ) {
                body[count]   = other;
                parent[count] = q;
                place[other]  = count++;
                seen[other]   = 1;
              } else if( place[other] != parent[q] && parent[place[other]] != q ) {
                ring = true;
              }
            }
          }
          if( ring ) {
            continue;
          }
          for( uint32 q = begin; q < count; ++q ) {
            machine[body[q]] = m.count;
          }
          from[++m.count] = count;
        }
        m.from    = from;
        m.body    = body;
        m.parent  = parent;
        m.place   = place;
        m.machine = machine;
        return m;
      }

      // What the joints and contacts are to reach, and room for solving one machine.
      struct machine_work {
        const vec3   *gap, *skew; // per joint
        const fp64   *target;     // per contact and point, the distance to reach
        const uint32 *level;
        fp64         *room; // per machine, how far its bodies may still move in this step
        // per place
        mat6 *lhs, *over;
        vec6 *rhs, *move;
        pose *from; // before the move
        // per point against the machine
        struct point {
          uint32 at; // the place
          bool   pushes;
          vec6   row; // the miss's change with the body's move, negated
          fp64   miss;
        };
        point *points;
        // the joints' part of lhs and rhs, as the contacts that push are tried in turn
        mat6 *joints_lhs, *joints_over;
        vec6 *joints_rhs;
      };

      struct points_found {
        uint32 count;
        fp64   worst; // the largest miss, 0 when none pushes
      };

      // The points against machine t's bodies that may have to move for them, in `work.points`. In
      // a contact the lower body stands still. Of two at a level the first moves its part by mass,
      // and that of a later machine, or of none, what is left.
      inline points_found points_against(
        const world &w, const joint_machines &m, uint32 t, const machine_work &work
      ) {
        const contact_set &cs    = w.contacts;
        points_found       found = { 0, 0 };
        for( uint32 q = m.from[t]; q < m.from[t + 1]; ++q ) {
          const uint32 i = m.body[q];
          for( uint32 k = m.touching.first[i]; k < m.touching.first[i + 1]; ++k ) {
            const uint32       at    = m.touching.index[k];
            const contact_key &c     = cs.keys[at];
            const bool         is_a  = c.a == i;
            const uint32       other = is_a ? c.b : c.a;
            const bool         still = w.bodies[other].inverse_mass == 0;
            if( !still && work.level[i] < work.level[other] ) {
              continue;
            }
            const fp64 own    = w.bodies[i].inverse_mass;
            const fp64 part   = own / ( own + w.bodies[other].inverse_mass );
            const bool shares = !still && work.level[i] == work.level[other] &&
                                ( m.machine[other] == no_machine || m.machine[other] >= t );
            const contact_anchors &anchors = cs.anchors[at];
            const vec3             n       = cs.manifolds[at].normal;
            const body            &ba      = w.bodies[c.a];
            const body            &bb      = w.bodies[c.b];
            for( uint32 p = 0; p < c.count; ++p ) {
              const point_arms arm = point_arms_of( anchors, p, ba, bb );
              const fp64 apart     = dot( n, ( ba.position + arm.ra ) - ( bb.position + arm.rb ) );
              const fp64 miss      = work.target[geometric::manifold_point_room * at + p] - apart;
              const vec3 u         = is_a ? n : -n;
              const vec3 l         = cross( is_a ? arm.ra : arm.rb, u );
              found.worst          = std::fmax( found.worst, miss );
              machine_work::point &to = work.points[found.count++];
              to.at                   = q;
              to.pushes               = miss > 0;
              to.miss                 = shares && miss > 0 ? miss * part : miss;
              to.row                  = vec6{ { u.x, u.y, u.z, l.x, l.y, l.z } };
            }
          }
        }
        return found;
      }

      // How far the worst of machine t's joints is from its targets.
      inline fp64 worst_joint_miss(
        const world &w, const joint_machines &m, uint32 t, const machine_work &work
      ) {
        fp64 worst = 0;
        for( uint32 q = m.from[t]; q < m.from[t + 1]; ++q ) {
          const uint32 i = m.body[q];
          for( uint32 k = m.links.first[i]; k < m.links.first[i + 1]; ++k ) {
            const uint32 at = m.links.index[k];
            const joint &j  = w.joints[at];
            if( j.a != i && w.bodies[j.a].inverse_mass > 0 ) {
              continue; // looked at from A, which is in the machine too
            }
            const joint_miss e = joint_miss_of( w, j, work.gap[at], work.skew[at] );
            worst              = std::fmax( worst, std::fmax( len( e.off ), len( e.turn ) ) );
          }
        }
        return worst;
      }

      // The joints' and masses' part of machine t's system, in the joints' arrays.
      inline void set_machine(
        const world &w, const joint_machines &m, uint32 t, const machine_work &work, fp64 kl,
        fp64 ka
      ) {
        for( uint32 q = m.from[t]; q < m.from[t + 1]; ++q ) {
          const uint32 i    = m.body[q];
          const body  &b    = w.bodies[i];
          const mat3   turn = mat3( b.rotation );
          const mat3   I    = turn * b.inertia_local * transpose( turn );
          mat6        &lhs  = work.joints_lhs[q];
          mat6        &over = work.joints_over[q];
          vec3         f( 0, 0, 0 ), l( 0, 0, 0 );
          for( int r = 0; r < 6; ++r ) {
            for( int c = 0; c < 6; ++c ) {
              over.m[r][c] = 0;
              lhs.m[r][c]  = 0;
            }
          }
          for( uint32 r = 0; r < 3; ++r ) {
            lhs.m[r][r] = 1 / b.inverse_mass;
            for( uint32 c = 0; c < 3; ++c ) {
              lhs.m[3 + r][3 + c] = I( r, c );
            }
          }
          for( uint32 k = m.links.first[i]; k < m.links.first[i + 1]; ++k ) {
            const uint32     at   = m.links.index[k];
            const joint     &j    = w.joints[at];
            const joint_miss e    = joint_miss_of( w, j, work.gap[at], work.skew[at] );
            const bool       is_a = j.a == i;
            const vec3       arm  = is_a ? e.ra : e.rb;
            const vec3       back = is_a ? e.rb : e.ra;
            const vec3       pull = e.off * ( is_a ? -kl : kl );
            const fp64       kn   = j.hinge ? ka : 0;
            // turning A by w changes the axes' cross product by -( w - n ( n . w ) )
            const vec3 flat = e.turn - e.axis * dot( e.axis, e.turn );
            f               = f + pull;
            l               = l + cross( arm, pull ) + flat * ( is_a ? kn : -kn );
            add_stiffness( lhs, arm, arm, e.axis, kl, kn );
            const uint32 other = is_a ? j.b : j.a;
            if( q > m.from[t] && other == m.body[m.parent[q]] ) {
              add_stiffness( over, arm, back, e.axis, -kl, -kn );
            }
          }
          work.joints_rhs[q] = vec6{ { f.x, f.y, f.z, l.x, l.y, l.z } };
        }
      }

      // Solves the system in work.lhs, over and rhs, from the leaves to the root and back, into
      // work.move.
      inline void solve_machine( const joint_machines &m, uint32 t, const machine_work &work ) {
        const uint32 begin = m.from[t], end = m.from[t + 1];
        for( uint32 q = end - 1; q > begin; --q ) {
          const uint32  into = m.parent[q];
          const factor6 f    = factor6_of( work.lhs[q] );
          const mat6    over = work.over[q];
          const mat6    x    = solve6_columns( f, over );
          for( int r = 0; r < 6; ++r ) {
            for( int k = 0; k < 6; ++k ) {
              for( int c = 0; c <= r; ++c ) {
                work.lhs[into].m[r][c] -= over.m[k][r] * x.m[k][c];
              }
              work.rhs[into].v[r] -= x.m[k][r] * work.rhs[q].v[k];
            }
          }
          work.move[q] = solve6( f, work.rhs[q] );
          work.over[q] = x;
        }
        work.move[begin] = solve6( factor6_of( work.lhs[begin] ), work.rhs[begin] );
        for( uint32 q = begin + 1; q < end; ++q ) {
          const vec6 &dp = work.move[m.parent[q]];
          for( int r = 0; r < 6; ++r ) {
            for( int k = 0; k < 6; ++k ) {
              work.move[q].v[r] -= work.over[q].m[r][k] * dp.v[k];
            }
          }
        }
      }

      // Puts machine t's bodies at `share` of work.move from where they were.
      inline void move_machine(
        world &w, const joint_machines &m, uint32 t, const machine_work &work, fp64 share
      ) {
        for( uint32 q = m.from[t]; q < m.from[t + 1]; ++q ) {
          body       &b = w.bodies[m.body[q]];
          const vec6 &d = work.move[q];
          b.position    = work.from[q].position + vec3( d.v[0], d.v[1], d.v[2] ) * share;
          b.rotation =
            rotation_step( work.from[q].rotation, vec3( d.v[3], d.v[4], d.v[5] ), share );
        }
      }

      // The move of machine t that closes its joints and points, in work.move, from the joints'
      // part of its system (set_machine). Which points push is tried out: one that would pull is
      // let go, one that would be missed by more than `slack` is taken in.
      inline void solve_with_points(
        const joint_machines &m, uint32 t, const machine_work &work, uint32 point_count, fp64 kp,
        fp64 slack
      ) {
        bool changed = true;
        for( uint32 turns = 0; turns < 6 && changed; ++turns ) {
          for( uint32 q = m.from[t]; q < m.from[t + 1]; ++q ) {
            work.lhs[q]  = work.joints_lhs[q];
            work.over[q] = work.joints_over[q];
            work.rhs[q]  = work.joints_rhs[q];
          }
          for( uint32 i = 0; i < point_count; ++i ) {
            const machine_work::point &p = work.points[i];
            for( int r = 0; r < 6 && p.pushes; ++r ) {
              for( int c = 0; c < 6; ++c ) {
                work.lhs[p.at].m[r][c] += kp * p.row.v[r] * p.row.v[c];
              }
              work.rhs[p.at].v[r] += kp * p.miss * p.row.v[r];
            }
          }
          solve_machine( m, t, work );
          changed = false;
          for( uint32 i = 0; i < point_count; ++i ) {
            machine_work::point &p    = work.points[i];
            fp64                 left = p.miss;
            for( int r = 0; r < 6; ++r ) {
              left -= p.row.v[r] * work.move[p.at].v[r];
            }
            const bool pushes = left > ( p.pushes ? 0 : slack );
            changed           = changed || pushes != p.pushes;
            p.pushes          = pushes;
          }
        }
      }

      // The sum of a body's three inertias, kg m^2.
      inline fp64 inertia_sum( const body &b ) {
        const mat3 &I = b.inertia_local;
        return I( 0, 0 ) + I( 1, 1 ) + I( 2, 2 );
      }

      // How far work.move takes a body of machine t at most, a turn counted at the body's size.
      inline fp64 largest_move(
        const world &w, const joint_machines &m, uint32 t, const machine_work &work
      ) {
        fp64 most = 0;
        for( uint32 q = m.from[t]; q < m.from[t + 1]; ++q ) {
          const body &b    = w.bodies[m.body[q]];
          const vec6 &d    = work.move[q];
          const fp64  size = std::sqrt( inertia_sum( b ) * b.inverse_mass );
          most             = std::fmax( most, len( vec3( d.v[0], d.v[1], d.v[2] ) ) );
          most             = std::fmax( most, size * len( vec3( d.v[3], d.v[4], d.v[5] ) ) );
        }
        return most;
      }

      // Brings machine t's joints and contacts to their targets by the least move, weighed by mass:
      // each joint is a very stiff spring, and so is each point that pushes. Again only when the
      // turns were large enough to leave an error. Returns the largest miss there was; below
      // `close` nothing is done.
      //
      // It moves a body at most machine_reach times the error it first had, in all its passes, and
      // leaves the rest for later steps. A hanging bridge whose joints are each a little open must
      // lift its middle 50 times as far to close them all, which would throw what lies on it. A
      // move that leaves a larger error than it found, as one along a stretched chain can by its
      // turns, is taken back and a quarter of it tried.
      //
      // The points are softer, as they need not all be possible at once. A wheel wedged between two
      // would at the joints' stiffness go 1,000 times its overlap to be rid of the last of it.
      constexpr fp64 machine_reach = 5;
      inline fp64    close_machine(
        world &w, const joint_machines &m, uint32 t, const machine_work &work, fp64 close
      ) {
        if( work.room[t] == 0 ) {
          return 0;
        }
        const fp64 stiff       = 1e6; // times the largest mass: errors left are about 1e-6
        const fp64 point_stiff = 1e4;
        fp64       mass = 0, turn = 0, first = 0;
        for( uint32 q = m.from[t]; q < m.from[t + 1]; ++q ) {
          const body &b = w.bodies[m.body[q]];
          mass          = std::fmax( mass, 1 / b.inverse_mass );
          turn          = std::fmax( turn, inertia_sum( b ) );
        }
        const fp64       kl = stiff * mass, ka = stiff * turn, kp = point_stiff * mass;
        fp64             last = 0, share = 1;
        constexpr uint32 passes = 6; // the last only looks at what the one before did
        for( uint32 pass = 0; pass < passes; ++pass ) {
          const points_found found = points_against( w, m, t, work );
          const fp64         worst = std::fmax( found.worst, worst_joint_miss( w, m, t, work ) );
          if( pass == 0 ) {
            first        = worst;
            work.room[t] = work.room[t] < 0 ? machine_reach * worst : work.room[t];
          } else if( worst > last ) {
            share = share < 0.05 || pass + 1 == passes ? 0 : 0.25 * share;
            move_machine( w, m, t, work, share );
            if( share == 0 ) {
              work.room[t] = 0;
              break;
            }
            continue;
          }
          if( worst < close || work.room[t] == 0 || pass + 1 == passes ) {
            break;
          }
          last = worst;
          set_machine( w, m, t, work, kl, ka );
          solve_with_points( m, t, work, found.count, kp, 0.1 * close );
          const fp64 most = largest_move( w, m, t, work );
          share           = most > work.room[t] ? work.room[t] / most : 1;
          work.room[t]    = share < 1 ? 0 : work.room[t] - most;
          for( uint32 q = m.from[t]; q < m.from[t + 1]; ++q ) {
            const body &b = w.bodies[m.body[q]];
            work.from[q]  = pose{ b.position, b.rotation };
          }
          move_machine( w, m, t, work, share );
        }
        return first;
      }

      // What the joints and contacts of jointed bodies are to reach.
      struct joined_targets {
        const fp64 *distance;   // per contact and point, 0 or what push_apart leaves of an overlap
        const vec3 *gap, *skew; // per joint, see joint_miss_of
        bool        any;        // whether there is something to push or close
      };

      // A joint keeps its errors whole, or in the held trees what joint_closed leaves of them.
      inline joined_targets joined_targets_of(
        const world &w, col::slice<const uint32> touched, const moved_points &points,
        const uint8 *joined, const avbd_tuning &t, mem::arena_ref scratch
      ) {
        const contact_set &cs = w.contacts;
        fp64              *distance =
          scratch.push_array<fp64>( usize( cs.count ) * geometric::manifold_point_room + 1 );
        bool any = false;
        for( uint32 i = 0; i < cs.count; ++i ) {
          const contact_key &c = cs.keys[i];
          for( uint32 k = 0; k < c.count && ( joined[c.a] || joined[c.b] ); ++k ) {
            const fp64 now  = points_of( cs, points, i )[k].distance;
            const fp64 over = -now;
            distance[geometric::manifold_point_room * i + k] =
              over > 0 ? now + over * t.push_apart : 0;
            any = any || over > 0;
          }
        }
        const uint8 *held = held_trees( w, touched, scratch );
        const vec3   none( 0, 0, 0 );
        vec3        *gap  = scratch.push_array<vec3>( w.joint_count + 1 );
        vec3        *skew = scratch.push_array<vec3>( w.joint_count + 1 );
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          gap[i] = skew[i] = none;
          if( !holds_moving( w, j ) ) {
            continue;
          }
          const bool       mend = ( held[j.a] || held[j.b] ) && j.hertz == 0;
          const fp64       left = mend ? 1 - t.joint_closed : 1;
          const joint_miss now  = joint_miss_of( w, j, none, none );
          gap[i]                = now.off * left;
          skew[i]               = now.turn * left;
          any                   = any || mend;
        }
        return { distance, gap, skew, any };
      }

      // The most contact points that a machine has against it.
      inline uint32 most_points_against( const contact_set &cs, const joint_machines &m ) {
        uint32 most = 0;
        for( uint32 t = 0; t < m.count; ++t ) {
          uint32 count = 0;
          for( uint32 q = m.from[t]; q < m.from[t + 1]; ++q ) {
            const uint32 i = m.body[q];
            for( uint32 k = m.touching.first[i]; k < m.touching.first[i + 1]; ++k ) {
              count += cs.keys[m.touching.index[k]].count;
            }
          }
          most = count > most ? count : most;
        }
        return most;
      }

      // Room for solving any of the machines, one at a time.
      inline machine_work room_for_machines(
        const world &w, const joint_machines &m, const joined_targets &to, const uint32 *level,
        mem::arena_ref scratch
      ) {
        const uint32 places = m.from[m.count];
        machine_work work;
        work.gap         = to.gap;
        work.skew        = to.skew;
        work.target      = to.distance;
        work.level       = level;
        work.lhs         = scratch.push_array<mat6>( places );
        work.over        = scratch.push_array<mat6>( places );
        work.rhs         = scratch.push_array<vec6>( places );
        work.move        = scratch.push_array<vec6>( places );
        work.from        = scratch.push_array<pose>( places );
        work.joints_lhs  = scratch.push_array<mat6>( places );
        work.joints_over = scratch.push_array<mat6>( places );
        work.joints_rhs  = scratch.push_array<vec6>( places );
        work.points =
          scratch.push_array<machine_work::point>( most_points_against( w.contacts, m ) );
        work.room = scratch.push_array<fp64>( m.count );
        for( uint32 t = 0; t < m.count; ++t ) {
          work.room[t] = -1; // set by its first error
        }
        return work;
      }

      // The machines from the ground up, those that hang from no static last.
      inline uint32 *machines_from_ground(
        const world &w, const joint_machines &m, const uint32 *level, mem::arena_ref scratch
      ) {
        uint32 *key = scratch.push_array<uint32>( m.count );
        for( uint32 t = 0; t < m.count; ++t ) {
          const uint32 at = level[m.body[m.from[t]]];
          key[t]          = at < w.body_count ? at : w.body_count;
        }
        const algo::key_groups by_level =
          algo::group_by_key( { key, m.count }, w.body_count + 1, scratch );
        return scratch.push_array<uint32>( by_level.index.data, m.count );
      }

      // What the passes over jointed bodies have left to do, and the islands it makes: bodies that
      // move and touch or hang together. An island is done when a pass finds it close; the others
      // don't reach it.
      struct joined_left {
        uint32       *machines; // from the ground up
        uint32       *contacts; // of jointed bodies
        uint32       *rings;    // the joints that hold no machine
        uint32        machine_count, contact_count, ring_count;
        const uint32 *root;  // per body, its island
        fp64         *worst; // per island, the largest miss of this pass
      };

      inline joined_left joined_left_of(
        const world &w, const joint_machines &machines, const uint8 *joined, const uint32 *level,
        mem::arena_ref scratch
      ) {
        const contact_set &cs = w.contacts;
        joined_left        left;
        left.machines               = machines_from_ground( w, machines, level, scratch );
        left.contacts               = scratch.push_array<uint32>( cs.count + 1 );
        left.rings                  = scratch.push_array<uint32>( w.joint_count + 1 );
        left.worst                  = scratch.push_array<fp64>( w.body_count );
        left.machine_count          = machines.count;
        left.contact_count          = 0;
        left.ring_count             = 0;
        algo::disjoint_sets islands = listed_sets( w, scratch );
        for( uint32 i = 0; i < cs.count; ++i ) {
          const contact_key &c = cs.keys[i];
          if( c.count > 0 && ( joined[c.a] || joined[c.b] ) ) {
            left.contacts[left.contact_count++] = i;
            join_moving( islands, w, c.a, c.b );
          }
        }
        for( uint32 i = 0; i < w.joint_count; ++i ) {
          const joint &j = w.joints[i];
          if( !holds_rigidly( w, j ) ) {
            continue;
          }
          join_moving( islands, w, j.a, j.b );
          if( machines.machine[moving_end( w, j )] == no_machine ) {
            left.rings[left.ring_count++] = i;
          }
        }
        algo::flatten( islands, listed_slots( w ) );
        left.root = islands.root.data;
        return left;
      }

      // Counts a miss at body i to its island.
      inline void note_miss( const joined_left &left, uint32 i, fp64 miss ) {
        fp64 &worst = left.worst[left.root[i]];
        worst       = std::fmax( worst, miss );
      }

      // Leaves out, in the same order, what lies in islands that are close now.
      inline void drop_close(
        const world &w, const joint_machines &machines, fp64 close, joined_left &left
      ) {
        uint32 kept = 0;
        for( uint32 at = 0; at < left.contact_count; ++at ) {
          const contact_key &c = w.contacts.keys[left.contacts[at]];
          if( left.worst[left.root[moving_end( w, c )]] >= close ) {
            left.contacts[kept++] = left.contacts[at];
          }
        }
        left.contact_count = kept;
        kept               = 0;
        for( uint32 at = 0; at < left.ring_count; ++at ) {
          const joint &j = w.joints[left.rings[at]];
          if( left.worst[left.root[moving_end( w, j )]] >= close ) {
            left.rings[kept++] = left.rings[at];
          }
        }
        left.ring_count = kept;
        kept            = 0;
        for( uint32 at = 0; at < left.machine_count; ++at ) {
          const uint32 first = machines.body[machines.from[left.machines[at]]];
          if( left.worst[left.root[first]] >= close ) {
            left.machines[kept++] = left.machines[at];
          }
        }
        left.machine_count = kept;
      }

      // Brings contact i's points to their targets, moving its bodies that are in no machine: the
      // upper by level, or both. Returns the largest miss there was, 0 when neither moves.
      inline fp64 push_contact(
        world &w, const joint_machines &machines, uint32 i, const uint8 *joined,
        const uint32 *level, const fp64 *target
      ) {
        const contact_key     &c       = w.contacts.keys[i];
        const contact_anchors &anchors = w.contacts.anchors[i];
        const vec3             n       = w.contacts.manifolds[i].normal;
        body                  &ba      = w.bodies[c.a];
        body                  &bb      = w.bodies[c.b];
        const bool moves_a = ba.inverse_mass > 0 && machines.machine[c.a] == no_machine &&
                             ( bb.inverse_mass == 0 || level[c.a] >= level[c.b] );
        const bool moves_b = bb.inverse_mass > 0 && machines.machine[c.b] == no_machine &&
                             ( ba.inverse_mass == 0 || level[c.b] >= level[c.a] );
        fp64       worst   = 0;
        for( uint32 k = 0; k < c.count && ( moves_a || moves_b ); ++k ) {
          const point_arms at   = point_arms_of( anchors, k, ba, bb );
          const fp64       miss = target[geometric::manifold_point_room * i + k] -
                                  dot( n, ( ba.position + at.ra ) - ( bb.position + at.rb ) );
          if( miss <= 0 ) {
            continue;
          }
          worst           = std::fmax( worst, miss );
          const fp64 give = ( moves_a ? give_along( ba, n, at.ra, joined[c.a] ) : 0 ) +
                            ( moves_b ? give_along( bb, n, at.rb, joined[c.b] ) : 0 );
          const vec3 p    = n * ( miss / give );
          if( moves_a ) {
            push_body( ba, p, at.ra, joined[c.a] );
          }
          if( moves_b ) {
            push_body( bb, -p, at.rb, joined[c.b] );
          }
        }
        return worst;
      }

      // Brings a joint to its targets: a hinge's axes turned back onto each other, then the
      // anchors together. Returns the largest miss there was.
      inline fp64 push_joint( world &w, const joint &j, const vec3 &gap, const vec3 &skew ) {
        body &ba    = w.bodies[j.a];
        body &bb    = w.bodies[j.b];
        fp64  worst = 0;
        if( j.hinge ) {
          const vec3 a    = rotate( j.axis_a, ba.rotation );
          const vec3 off  = cross( a, rotate( j.axis_b, bb.rotation ) ) - skew;
          const fp64 size = len( off );
          if( size > 1e-9 ) {
            worst         = size;
            const vec3 u  = off / size;
            const vec3 ia = ba.inverse_inertia * u, ib = bb.inverse_inertia * u;
            const fp64 l = size / ( dot( u, ia ) + dot( u, ib ) );
            ba.rotation  = rotation_step( ba.rotation, ia * l, 1 );
            bb.rotation  = rotation_step( bb.rotation, ib * -l, 1 );
          }
        }
        const vec3 ra   = rotate( j.local_a, ba.rotation );
        const vec3 rb   = rotate( j.local_b, bb.rotation );
        const vec3 off  = ( ba.position + ra ) - ( bb.position + rb ) - gap;
        const fp64 size = len( off );
        if( size < 1e-9 ) {
          return worst;
        }
        const vec3 n    = off / size;
        const fp64 give = give_along( ba, n, ra, true ) + give_along( bb, n, rb, true );
        const vec3 p    = n * ( -size / give );
        push_body( ba, p, ra, true );
        push_body( bb, -p, rb, true );
        return std::fmax( worst, size );
      }

      // Sets the points at jointed bodies to where the bodies are now.
      inline void follow_joined( const world &w, const moved_points &points, const uint8 *joined ) {
        const contact_set &cs = w.contacts;
        for( uint32 i = 0; i < cs.count; ++i ) {
          const contact_key &c = cs.keys[i];
          if( !joined[c.a] && !joined[c.b] ) {
            continue;
          }
          const body                &ba  = w.bodies[c.a];
          const body                &bb  = w.bodies[c.b];
          geometric::manifold_point *own = copy_of( cs, points, i );
          for( uint32 k = 0; k < c.count; ++k ) {
            const point_arms at = point_arms_of( cs.anchors[i], k, ba, bb );
            own[k].point_a      = ba.position + at.ra;
            own[k].point_b      = bb.position + at.rb;
            own[k].distance     = dot( own[k].point_a - own[k].point_b, cs.manifolds[i].normal );
          }
        }
      }

      // Projects the overlaps of jointed bodies apart, their joints held: passes over the machines,
      // the contacts of the others, then the joints that make rings, out and back. Mostly one pass
      // does it and a second finds nothing to do. In a contact the lower body (by level) stands
      // still, as in the loose bodies' pass; a loose body only moves, a jointed one turns too.
      inline void push_joined_apart(
        world &w, col::slice<const uint32> touched, const moved_points &points, const uint8 *joined,
        const uint32 *level, const joint_machines &machines, const avbd_tuning &t,
        mem::arena_ref scratch
      ) {
        const joined_targets to = joined_targets_of( w, touched, points, joined, t, scratch );
        if( !to.any ) {
          return;
        }
        update_inertia( w );
        const fp64         close = 1e-4;
        const machine_work work  = room_for_machines( w, machines, to, level, scratch );
        joined_left        left  = joined_left_of( w, machines, joined, level, scratch );
        for( uint32 pass = 0; pass < t.joint_passes; ++pass ) {
          if( left.contact_count + left.ring_count + left.machine_count == 0 ) {
            break;
          }
          for( const uint32 i : touched ) {
            left.worst[i] = 0;
          }
          for( uint32 at = 0; at < left.machine_count; ++at ) {
            const uint32 one = left.machines[at];
            note_miss(
              left, machines.body[machines.from[one]],
              close_machine( w, machines, one, work, close )
            );
          }
          for( uint32 at = 0; at < left.contact_count; ++at ) {
            const uint32 i = left.contacts[at];
            note_miss(
              left, moving_end( w, w.contacts.keys[i] ),
              push_contact( w, machines, i, joined, level, to.distance )
            );
          }
          for( uint32 q = 0; q < 2 * left.ring_count; ++q ) {
            const uint32 i = left.rings[q < left.ring_count ? q : 2 * left.ring_count - 1 - q];
            const joint &j = w.joints[i];
            note_miss( left, moving_end( w, j ), push_joint( w, j, to.gap[i], to.skew[i] ) );
          }
          drop_close( w, machines, close, left );
        }
        follow_joined( w, points, joined );
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
