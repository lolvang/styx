#pragma once

#include "../../algo/algo.h"
#include "../../batch/batch.h"
#include "avbd_joint_helpers.inl"

// AVBD's joint trees: the bodies that joints hold together, solved as one block in each iteration.
// One body at a time, a correction would travel one joint per iteration and long chains would
// stretch.

namespace styx {
  namespace physics {
    namespace helpers {
      using namespace batch::wide;

      // Every line of a pair or a joint with both its Jacobians and the stiffness the two sides
      // share in a tree, for the blocks coupling its bodies there.
      struct coupled_line {
        vec3 lin, ang[2];
        fp64 stiff;
      };
      struct coupled_lines {
        uint32       count;
        coupled_line line[geometric::manifold_point_room + 5];
      };

      inline coupled_line coupled_of(
        const avbd_line &l, const vec3 &lin, const vec3 &ja, const vec3 &jb
      ) {
        return coupled_line{ lin, { ja, jb }, std::sqrt( l.penalty[0] * l.penalty[1] ) };
      }

      inline coupled_lines lines_of( const avbd_contact &c ) {
        const vec3    none( 0, 0, 0 );
        coupled_lines out;
        out.count = 0;
        for( uint32 k = 0; k < c.count; ++k ) {
          out.line[out.count++] =
            coupled_of( c.point[k].push, c.normal, c.point[k].turn[0], c.point[k].turn[1] );
        }
        if( grips( c ) ) {
          for( int i = 0; i < 2; ++i ) {
            out.line[out.count++] =
              coupled_of( c.rub[rub_slide + i], c.tangent[i], c.slide[i][0], c.slide[i][1] );
          }
          out.line[out.count++] = coupled_of( c.rub[rub_twist], none, c.normal, -c.normal );
        }
        for( int i = 0; i < 2 && c.bound_r > 0; ++i ) {
          out.line[out.count++] =
            coupled_of( c.rub[rub_roll + i], none, c.tangent[i], -c.tangent[i] );
        }
        return out;
      }

      // A joint's, at the values it was last evaluated with.
      inline coupled_lines lines_of( const avbd_joint &j ) {
        coupled_lines out;
        out.count         = 0;
        const fp64 pin[3] = { j.stiff.x, j.stiff.y, j.stiff.z };
        for( uint32 i = 0; i < 3; ++i ) {
          out.line[out.count++] =
            coupled_line{ world_axis( i ), { pin_turn( j, i, 0 ), pin_turn( j, i, 1 ) }, pin[i] };
        }
        const vec3 none( 0, 0, 0 );
        for( uint32 i = 0; i < turn_lines; ++i ) {
          if( j.has[i] ) {
            out.line[out.count++] =
              coupled_of( j.line[turn_from + i], none, j.turn[0][i], j.turn[1][i] );
          }
        }
        if( j.has[turn_lean] ) {
          out.line[out.count++] = coupled_line{ none, { j.sway_axis, -j.sway_axis }, j.sway_stiff };
        }
        const fp64 rub[3] = { j.rub_stiff.x, j.rub_stiff.y, j.rub_stiff.z };
        for( uint32 i = 0; i < j.rub_count; ++i ) {
          out.line[out.count++] = coupled_line{ none, { j.rub_axis[i], -j.rub_axis[i] }, rub[i] };
        }
        return out;
      }

      // The 6 x 6 block k J_i^T J_j of a line, for the body on `side` against the other.
      inline void add_block( mat6 &to, const coupled_line &l, int side ) {
        const vec3 jl = side == 0 ? l.lin : -l.lin, ja = l.ang[side], pa = l.ang[1 - side];
        const fp64 j[6] = { jl.x, jl.y, jl.z, ja.x, ja.y, ja.z };
        const fp64 q[6] = { -jl.x, -jl.y, -jl.z, pa.x, pa.y, pa.z };
        for( int x = 0; x < 6; ++x ) {
          for( int y = 0; y < 6; ++y ) {
            to.m[x][y] += l.stiff * j[x] * q[y];
          }
        }
      }

      // A body eliminated into its parent over a ball joint, H(body, parent) = -U K U_p^T with
      // U = ( I, [r]x ) for the arm r on each: D^-1 U in the first three lanes, D^-1 g in the last.
      struct pin_link {
        vec4 row[6];
      };

      // Eliminates the body with matrix d and right-hand side g, held by its arm r with stiffness k
      // to the parent's arm rp. Three directions couple them, so it takes one factorisation and
      // four right-hand sides, solved side by side, and the parent gets U_p ( K U^T D^-1 U K )
      // U_p^T.
      inline pin_link eliminate_pinned(
        const mat6 &d, const vec6 &g, const vec3 &r, const vec3 &rp, const vec3 &k, mat6 &dp,
        vec6 &gp
      ) {
        const factor6 f = factor6_of( d );
        pin_link      w;
        w.row[0] = vec4( 1, 0, 0, g.v[0] );
        w.row[1] = vec4( 0, 1, 0, g.v[1] );
        w.row[2] = vec4( 0, 0, 1, g.v[2] );
        w.row[3] = vec4( 0, -r.z, r.y, g.v[3] );
        w.row[4] = vec4( r.z, 0, -r.x, g.v[4] );
        w.row[5] = vec4( -r.y, r.x, 0, g.v[5] );
        for( int i = 1; i < 6; ++i ) {
          for( int j = 0; j < i; ++j ) {
            w.row[i] = w.row[i] - w.row[j] * f.l[i][j];
          }
        }
        for( int i = 5; i >= 0; --i ) {
          w.row[i] = w.row[i] * f.inv[i];
          for( int j = i + 1; j < 6; ++j ) {
            w.row[i] = w.row[i] - w.row[j] * f.l[j][i];
          }
        }
        // K U^T ( D^-1 U, D^-1 g ), then the first three columns times K
        const vec4 *a  = w.row + 3;
        const vec4  z0 = ( w.row[0] - ( a[2] * r.y - a[1] * r.z ) ) * k.x;
        const vec4  z1 = ( w.row[1] - ( a[0] * r.z - a[2] * r.x ) ) * k.y;
        const vec4  z2 = ( w.row[2] - ( a[1] * r.x - a[0] * r.y ) ) * k.z;
        const vec3  v( z0.w, z1.w, z2.w );
        const vec3  m0 = vec3( z0.x, z0.y, z0.z ) * k;
        const vec3  m1 = vec3( z1.x, z1.y, z1.z ) * k;
        const vec3  m2 = vec3( z2.x, z2.y, z2.z ) * k;
        // t = [rp]x m by rows; the turns' block takes t [rp]x^T, whose rows are rp x t's
        const vec3 t[3] = { m2 * rp.y - m1 * rp.z, m0 * rp.z - m2 * rp.x, m1 * rp.x - m0 * rp.y };
        const vec3 m[3] = { m0, m1, m2 };
        const vec3 tw   = cross( rp, v );
        for( int i = 0; i < 3; ++i ) {
          const vec3 u = cross( rp, t[i] );
          dp.m[i][0] -= m[i].x;
          dp.m[i][1] -= m[i].y;
          dp.m[i][2] -= m[i].z;
          dp.m[3 + i][0] -= t[i].x;
          dp.m[3 + i][1] -= t[i].y;
          dp.m[3 + i][2] -= t[i].z;
          dp.m[3 + i][3] -= u.x;
          dp.m[3 + i][4] -= u.y;
          dp.m[3 + i][5] -= u.z;
        }
        gp.v[0] += v.x;
        gp.v[1] += v.y;
        gp.v[2] += v.z;
        gp.v[3] += tw.x;
        gp.v[4] += tw.y;
        gp.v[5] += tw.z;
        return w;
      }

      // The eliminated body's move from its parent's: D^-1 g + D^-1 U K U_p^T dp.
      inline vec6 pinned_moves( const pin_link &w, const vec3 &rp, const vec3 &k, const vec6 &dp ) {
        const vec3 along =
          vec3( dp.v[0], dp.v[1], dp.v[2] ) - cross( rp, vec3( dp.v[3], dp.v[4], dp.v[5] ) );
        const vec4 pull( along.x * k.x, along.y * k.y, along.z * k.z, 1 );
        vec6       out;
        for( int i = 0; i < 6; ++i ) {
          out.v[i] = dot( w.row[i], pull );
        }
        return out;
      }

      // A joint tree whose links also touch each other has loops, and the elimination along the
      // tree can't see the rows that close them. Such a tree is solved whole, by Cholesky with each
      // body's rows stored from their first nonzero block on (the factor stays within them). The
      // bodies go from the leaves to the root, so without loops a row would reach only over its
      // children. With those rows taken body by body instead, each link would close the overlap
      // unaware of the other's move, and folded hinge chains gained energy.
      struct loop_system {
        uint32  count; // bodies
        uint32 *start; // per body: the first body its rows reach
        usize  *at;    // per body: where its 6 rows are in m, each from column 6 start to 6 i + 5
        fp64   *m;
        usize   size; // of m
        fp64   *rhs;  // the solution after solve_loops
      };

      // Scalar row 6 i + r; its first entry is column 6 start[i].
      inline fp64 *loop_row( const loop_system &s, uint32 i, uint32 r ) {
        return s.m + s.at[i] + usize( r ) * 6 * ( i + 1 - s.start[i] );
      }

      // Adds the coupling k J_i^T J_j of a line between its bodies A and B, at places a and b.
      inline void couple_line( const loop_system &s, const coupled_line &l, uint32 a, uint32 b ) {
        const bool   later = a > b;
        const uint32 i = later ? a : b, j = later ? b : a;
        const vec3   lin = l.lin, ta = l.ang[0], tb = l.ang[1];
        const fp64   ja[6] = { lin.x, lin.y, lin.z, ta.x, ta.y, ta.z };
        const fp64   jb[6] = { -lin.x, -lin.y, -lin.z, tb.x, tb.y, tb.z };
        for( uint32 r = 0; r < 6; ++r ) {
          fp64      *to = loop_row( s, i, r ) + usize( j - s.start[i] ) * 6;
          const fp64 kr = l.stiff * ( later ? ja[r] : jb[r] );
          for( uint32 c = 0; c < 6; ++c ) {
            to[c] += kr * ( later ? jb[c] : ja[c] );
          }
        }
      }

      // The sum of a[k] b[k] over n.
      STYX_FORCE_INLINE fp64 run_product( const fp64 *a, const fp64 *b, uint32 n ) {
        uint32 k     = 0;
        fp64   total = 0;
        if( n >= 4 ) {
          f64x4 sum = take_run( a ) * take_run( b );
          for( k = 4; k + 4 <= n; k += 4 ) {
            sum = mul_add( take_run( a + k ), take_run( b + k ), sum );
          }
          total = total_of( sum );
        }
        for( ; k < n; ++k ) {
          total += a[k] * b[k];
        }
        return total;
      }

      // Factors m in place and solves for rhs. A body's 6 rows are taken together, column by
      // column: each row's next entry waits for its last one, so six at once keep the processor
      // busy. The diagonal is left inverted.
      inline void solve_loops( const loop_system &s ) {
        for( uint32 i = 0; i < s.count; ++i ) {
          const uint32 from_y = s.start[i] * 6;
          for( uint32 x = from_y; x < 6 * i + 6; ++x ) {
            const uint32 from_x = s.start[x / 6] * 6;
            const fp64  *row_x  = loop_row( s, x / 6, x % 6 );
            const uint32 from   = from_x > from_y ? from_x : from_y;
            for( uint32 r = x < 6 * i ? 0 : x - 6 * i; r < 6; ++r ) {
              fp64      *row_y = loop_row( s, i, r );
              const fp64 left =
                row_y[x - from_y] -
                run_product( row_y + ( from - from_y ), row_x + ( from - from_x ), x - from );
              row_y[x - from_y] = x == 6 * i + r ? 1 / std::sqrt( left ) : left * row_x[x - from_x];
            }
          }
          for( uint32 r = 0; r < 6; ++r ) {
            const uint32 y     = 6 * i + r;
            const fp64  *row_y = loop_row( s, i, r );
            s.rhs[y] =
              ( s.rhs[y] - run_product( row_y, s.rhs + from_y, y - from_y ) ) * row_y[y - from_y];
          }
        }
        for( uint32 y = s.count * 6; y-- > 0; ) {
          const uint32 from  = s.start[y / 6] * 6;
          const fp64  *row_y = loop_row( s, y / 6, y % 6 );
          s.rhs[y] *= row_y[y - from];
          for( uint32 k = from; k < y; ++k ) {
            s.rhs[k] -= row_y[k - from] * s.rhs[y];
          }
        }
      }

      constexpr uint32 no_body  = 0xFFFFFFFFu;
      constexpr uint32 no_joint = 0xFFFFFFFFu;

      // The step's joints with a body to move, their ends, and per moving body which of them hold
      // it.
      struct joint_rows {
        avbd_joint      *items;
        uint32           count;
        algo::edge      *ends;
        algo::key_groups by_body;
      };

      // The moving bodies that joints hold together, as trees; a joint that closes a loop couples
      // its bodies beside the tree. A tree has two bodies or more, or one that is free
      // (joint_groups); another body held to static ones only is swept with the loose ones.
      struct tree_set {
        uint32  count;
        uint32 *body; // tree by tree, parents before their children
        uint32 *from; // per tree its first place in body, and one more
        // per body of the world
        uint32 *tree;   // no_tree for a body in none
        uint32 *parent; // no_body for a root and for a body in none
        uint32 *place;  // in body
        uint32 *pinned; // the joint to the parent, where that is a ball without limits or friction
                        // and all that couples the two, as its elimination is short; else no_joint
        // per place, the systems being solved
        mat6     *lhs, *over; // over: the block coupling the body to its parent
        vec6     *rhs, *move;
        pin_link *link;
        // per tree, count 0 for one without loops; and the joints and pairs inside each tree, a
        // pair's index after all the joints'
        loop_system     *loops;
        algo::key_groups inside;
      };

      // The trees and what hangs on what in them, by a breadth-first search over the joints; the
      // rest of the set is for make_trees.
      inline tree_set find_trees(
        const world &w, col::slice<const uint32> touched, const joint_rows &js,
        const uint8 *is_free, mem::arena_ref scratch
      ) {
        tree_set t;
        t.count         = 0;
        t.body          = scratch.push_array<uint32>( w.body_count );
        t.from          = scratch.push_array<uint32>( w.body_count + 1 );
        t.tree          = scratch.push_array<uint32>( w.body_count );
        t.parent        = scratch.push_array<uint32>( w.body_count );
        t.place         = scratch.push_array<uint32>( w.body_count );
        uint8 *visited  = clear_marks( w, scratch );
        uint32 in_trees = 0;
        for( const uint32 i : touched ) {
          t.tree[i]   = no_tree;
          t.parent[i] = no_body;
          t.place[i]  = 0;
        }
        for( const uint32 root : touched ) {
          if( visited[root] || js.by_body.first[root] == js.by_body.first[root + 1] ) {
            continue;
          }
          const uint32 start = in_trees;
          visited[root]      = 1;
          t.body[in_trees++] = root;
          for( uint32 q = start; q < in_trees; ++q ) {
            const uint32 i = t.body[q];
            for( uint32 k = js.by_body.first[i]; k < js.by_body.first[i + 1]; ++k ) {
              const uint32 other = other_of( js.ends[js.by_body.index[k]], i );
              if( !visited[other] && w.bodies[other].inverse_mass > 0 ) {
                visited[other]     = 1;
                t.parent[other]    = i;
                t.body[in_trees++] = other;
              }
            }
          }
          if( in_trees - start < 2 && !is_free[root] ) {
            in_trees = start;
            continue;
          }
          for( uint32 q = start; q < in_trees; ++q ) {
            t.tree[t.body[q]]  = t.count;
            t.place[t.body[q]] = q;
          }
          t.from[t.count++] = start;
        }
        t.from[t.count] = in_trees;
        return t;
      }

      // Which of two coupled bodies hangs on the other in its tree, or no_body.
      inline uint32 child_of( const tree_set &t, const algo::edge &e ) {
        if( t.parent[e.a] == e.b ) {
          return e.a;
        }
        return t.parent[e.b] == e.a ? e.b : no_body;
      }

      // Joint or pair k, as tree_set::inside counts them.
      inline algo::edge coupled_by( const joint_rows &js, const step_pairs &pairs, uint32 k ) {
        return k < js.count ? js.ends[k] : pairs.ends[k - js.count];
      }

      // Finds the bodies that one plain ball holds to their parents, as far as the joints go.
      inline void find_pinned( tree_set &t, const joint_rows &js ) {
        for( uint32 pass = 0; pass < 2; ++pass ) {
          for( uint32 k = 0; k < js.count; ++k ) {
            const uint32 child = child_of( t, js.ends[k] );
            if( child == no_body ) {
              continue;
            }
            if( pass == 0 ) {
              t.pinned[child] = k;
            } else if(
              t.pinned[child] != k || holds_turns( *js.items[k].source ) ||
              js.items[k].rub_count > 0
            ) {
              t.pinned[child] = no_joint;
            }
          }
        }
      }

      // Finds what is inside each tree, and which of them have loops. A body that touches its
      // parent isn't pinned to it.
      inline void find_inside(
        tree_set &t, const joint_rows &js, const step_pairs &pairs, mem::arena_ref scratch
      ) {
        const uint32 rows = js.count + pairs.count;
        uint32      *key  = scratch.push_array<uint32>( rows );
        t.loops           = scratch.push_array_zeroed<loop_system>( t.count );
        for( uint32 k = 0; k < rows; ++k ) {
          const algo::edge e    = coupled_by( js, pairs, k );
          const uint32     tree = t.tree[e.a];
          key[k]                = algo::no_group;
          if( tree == no_tree || tree != t.tree[e.b] ) {
            continue;
          }
          key[k]             = tree;
          const uint32 child = child_of( t, e );
          if( child == no_body ) {
            t.loops[tree].count = t.from[tree + 1] - t.from[tree];
          } else if( k >= js.count ) {
            t.pinned[child] = no_joint;
          }
        }
        t.inside = algo::group_by_key( { key, rows }, t.count, scratch );
      }

      // Makes room for the system of a tree with loops: each body's row from the first one that it
      // is coupled to.
      inline void lay_out_loops(
        const tree_set &t, uint32 tree, const joint_rows &js, const step_pairs &pairs,
        mem::arena_ref scratch
      ) {
        loop_system &l    = t.loops[tree];
        const uint32 last = t.from[tree + 1] - 1; // the leaves' end, first in the order
        l.start           = scratch.push_array<uint32>( l.count );
        l.at              = scratch.push_array<usize>( l.count );
        l.rhs             = scratch.push_array<fp64>( usize( l.count ) * 6 );
        for( uint32 i = 0; i < l.count; ++i ) {
          l.start[i] = i;
        }
        for( uint32 q = t.inside.first[tree]; q < t.inside.first[tree + 1]; ++q ) {
          const algo::edge e = coupled_by( js, pairs, t.inside.index[q] );
          const uint32     a = last - t.place[e.a], b = last - t.place[e.b];
          const uint32     i = a > b ? a : b, j = a > b ? b : a;
          l.start[i] = j < l.start[i] ? j : l.start[i];
        }
        l.size = 0;
        for( uint32 i = 0; i < l.count; ++i ) {
          l.at[i] = l.size;
          l.size += usize( i + 1 - l.start[i] ) * 36;
        }
        l.m = scratch.push_array<fp64>( l.size );
      }

      // The trees of the step, with room for solving them.
      inline tree_set make_trees(
        const world &w, col::slice<const uint32> touched, const joint_rows &js,
        const uint8 *is_free, const step_pairs &pairs, mem::arena_ref scratch
      ) {
        tree_set     t        = find_trees( w, touched, js, is_free, scratch );
        const uint32 in_trees = t.from[t.count];
        t.lhs                 = scratch.push_array<mat6>( in_trees );
        t.over                = scratch.push_array<mat6>( in_trees );
        t.rhs                 = scratch.push_array<vec6>( in_trees );
        t.move                = scratch.push_array<vec6>( in_trees );
        t.link                = scratch.push_array<pin_link>( in_trees );
        t.pinned              = scratch.push_array<uint32>( w.body_count );
        for( const uint32 i : touched ) {
          t.pinned[i] = no_joint;
        }
        find_pinned( t, js );
        find_inside( t, js, pairs, scratch );
        for( uint32 n = 0; n < t.count; ++n ) {
          if( t.loops[n].count > 0 ) {
            lay_out_loops( t, n, js, pairs, scratch );
          }
        }
        return t;
      }

      // A body's whole sum, its joints included.
      inline body_sum joined_sum(
        const world &w, uint32 i, const step_rows &s, const joint_rows &js, const avbd_start &st,
        const avbd_tuning &t, uint32 pass
      ) {
        body_sum sum = touched_sum( w.bodies[i], i, s, st, t );
        for( uint32 k = js.by_body.first[i]; k < js.by_body.first[i + 1]; ++k ) {
          avbd_joint &j = js.items[js.by_body.index[k]];
          add_joint( sum, w, j, side_of( j, i ), in_one_tree( s, j.a, j.b ), st, t, pass );
        }
        return sum;
      }

      // The block coupling a body to its parent: each line between the two adds k J_body^T
      // J_parent, with one k for both sides, so the tree's whole matrix is a sum of k J^T J terms
      // and stays positive definite. After joined_sum, which evaluates the joints.
      inline mat6 coupling_of( uint32 i, uint32 parent, const step_rows &s, const joint_rows &js ) {
        mat6 out = {};
        for( uint32 k = s.pairs.by_body.first[i]; k < s.pairs.by_body.first[i + 1]; ++k ) {
          const avbd_contact &c = record_of( s, s.pairs.by_body.index[k] );
          if( parent == other_of( c, i ) ) {
            const int           side = side_of( c, i );
            const coupled_lines l    = lines_of( c );
            for( uint32 x = 0; x < l.count; ++x ) {
              add_block( out, l.line[x], side );
            }
          }
        }
        for( uint32 k = js.by_body.first[i]; k < js.by_body.first[i + 1]; ++k ) {
          const avbd_joint &j = js.items[js.by_body.index[k]];
          if( parent == other_of( j, i ) ) {
            const int           side = side_of( j, i );
            const coupled_lines l    = lines_of( j );
            for( uint32 x = 0; x < l.count; ++x ) {
              add_block( out, l.line[x], side );
            }
          }
        }
        return out;
      }

      // Solves a tree with loops whole, from its bodies' systems.
      inline void solve_looped(
        const tree_set &t, uint32 n, const step_rows &s, const joint_rows &js
      ) {
        const loop_system &l    = t.loops[n];
        const uint32       last = t.from[n + 1] - 1;
        for( usize k = 0; k < l.size; ++k ) {
          l.m[k] = 0;
        }
        for( uint32 i = 0; i < l.count; ++i ) {
          for( uint32 r = 0; r < 6; ++r ) {
            fp64 *own        = loop_row( l, i, r ) + usize( i - l.start[i] ) * 6;
            l.rhs[6 * i + r] = t.rhs[last - i].v[r];
            for( uint32 c = 0; c <= r; ++c ) {
              own[c] = t.lhs[last - i].m[r][c];
            }
          }
        }
        for( uint32 q = t.inside.first[n]; q < t.inside.first[n + 1]; ++q ) {
          const uint32        k     = t.inside.index[q];
          const bool          joint = k < js.count;
          const coupled_lines lines =
            joint ? lines_of( js.items[k] ) : lines_of( record_of( s, k - js.count ) );
          const algo::edge e = coupled_by( js, s.pairs, k );
          for( uint32 x = 0; x < lines.count; ++x ) {
            couple_line( l, lines.line[x], last - t.place[e.a], last - t.place[e.b] );
          }
        }
        solve_loops( l );
        for( uint32 i = 0; i < l.count; ++i ) {
          for( uint32 r = 0; r < 6; ++r ) {
            t.move[last - i].v[r] = l.rhs[6 * i + r];
          }
        }
      }

      // Solves a tree without loops: the leaves eliminated into their parents, the root solved,
      // then the moves back out to the leaves. The time grows with the number of bodies.
      inline void solve_branches( const tree_set &t, uint32 n, const joint_rows &js ) {
        const uint32 from = t.from[n], to = t.from[n + 1];
        for( uint32 q = to - 1; q > from; --q ) {
          const uint32 i  = t.body[q];
          const uint32 up = t.place[t.parent[i]];
          if( t.pinned[i] != no_joint ) {
            const avbd_joint &j    = js.items[t.pinned[i]];
            const int         side = side_of( j, i );
            t.link[q]              = eliminate_pinned(
              t.lhs[q], t.rhs[q], j.arm[side], j.arm[1 - side], j.stiff, t.lhs[up], t.rhs[up]
            );
            continue;
          }
          const mat6    over = t.over[q];
          const factor6 f    = factor6_of( t.lhs[q] );
          const mat6    x    = solve6_columns( f, over );
          const vec6    y    = solve6( f, t.rhs[q] );
          for( int r = 0; r < 6; ++r ) {
            for( int c = 0; c <= r; ++c ) {
              fp64 sum = 0;
              for( int k = 0; k < 6; ++k ) {
                sum += over.m[k][r] * x.m[k][c];
              }
              t.lhs[up].m[r][c] -= sum;
            }
            fp64 sum = 0;
            for( int k = 0; k < 6; ++k ) {
              sum += x.m[k][r] * t.rhs[q].v[k];
            }
            t.rhs[up].v[r] -= sum;
          }
          t.over[q] = x;
          t.rhs[q]  = y;
        }
        t.move[from] = solve6( factor6_of( t.lhs[from] ), t.rhs[from] );
        for( uint32 q = from + 1; q < to; ++q ) {
          const uint32 i  = t.body[q];
          const vec6  &up = t.move[t.place[t.parent[i]]];
          if( t.pinned[i] != no_joint ) {
            const avbd_joint &j = js.items[t.pinned[i]];
            t.move[q] = pinned_moves( t.link[q], j.arm[1 - side_of( j, i )], j.stiff, up );
            continue;
          }
          for( int r = 0; r < 6; ++r ) {
            fp64 sum = t.rhs[q].v[r];
            for( int k = 0; k < 6; ++k ) {
              sum -= t.over[q].m[r][k] * up.v[k];
            }
            t.move[q].v[r] = sum;
          }
        }
      }

      // One Newton step over all of a tree's bodies together, with the others as they stand, into
      // its `move`.
      inline void solve_tree(
        const world &w, const tree_set &t, uint32 n, const step_rows &s, const joint_rows &js,
        const avbd_start &st, const avbd_tuning &tuning, uint32 pass
      ) {
        const bool loops = t.loops[n].count > 0;
        for( uint32 q = t.from[n]; q < t.from[n + 1]; ++q ) {
          const uint32   i   = t.body[q];
          const body_sum sum = joined_sum( w, i, s, js, st, tuning, pass );
          t.lhs[q]           = matrix_of( sum );
          t.rhs[q]           = side_of( sum );
          if( !loops && t.parent[i] != no_body && t.pinned[i] == no_joint ) {
            t.over[q] = coupling_of( i, t.parent[i], s, js );
          }
        }
        if( loops ) {
          solve_looped( t, n, s, js );
        } else {
          solve_branches( t, n, js );
        }
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
