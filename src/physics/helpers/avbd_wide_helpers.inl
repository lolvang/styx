#pragma once

#include <atomic>
#include <cstddef>
#include <cstring>

#include "../../algo/algo.h"
#include "../../batch/batch.h"
#include "avbd_body_helpers.inl"

// AVBD's bodies in lanes: bodies of one colour share no pair, so several are solved at once, one
// per lane, each with its own sum, 6 x 6 system and move. The arithmetic is that of
// avbd_body_helpers.inl and so is the order, so the results differ only by rounding.
//
// Every pair is held once per moving body it touches, as that body sees it: its own side and the
// other. Each copy updates its own multipliers and stiffnesses, which costs the update twice but
// needs no lookup of where the other copy went. The sweep then runs straight through memory.
//
// The copies are built straight from the contacts and stored straight back to what the next step
// remembers: in a large world a record per pair in between is read and written from main memory,
// which several threads can't do faster than one.

namespace styx {
  namespace physics {
    namespace helpers {
      using namespace batch::wide;

      // Bodies are coloured so that no two of one colour touch. With this many colours taken a body
      // gets the last one, which others it touches may have as well.
      constexpr uint32 last_colour = 63;

      // avbd_line, per side of the body: its own and the other one's.
      template <class F> struct wide_line {
        F start, lambda;        // start: the share of the step's starting value to correct
        F own, other;           // the stiffnesses
        F soft_own, soft_other; // what the ramps and the caps are multiples of
      };

      constexpr uint32 no_pair = 0xFFFFFFFFu; // of an empty lane

      template <class F> struct wide_push {
        vec3x<F>     turn_own, turn_other;
        wide_line<F> line;
        F            last, lever;
      };

      // avbd_contact, seen from the body in each lane. The normal and the tangents point towards
      // it.
      template <class F> struct wide_pair {
        const vec3   *moved[F::width], *turned[F::width]; // the other body's, in avbd_start
        uint32        index[F::width];                    // of the pair, or no_pair
        uint32        stored; // the lanes that are stored back, a bit each
        uint32        count;  // the most points of its pairs
        wide_push<F> *push;
        vec3x<F>      normal, tangent[2];
        vec3x<F>      slide_own[2], slide_other[2];
        wide_line<F>  drag[2], twist, roll[2];
        F             friction, rolling, bound_t, bound_w, bound_r;
        F             side; // 0 where the body is the pair's A, 1 where it is B
      };

      // Bodies of one colour. An empty lane has a mass, but no pairs and nowhere to go.
      template <class F> struct wide_body {
        uint32        index[F::width];
        uint32        used; // the lanes with a body, a bit each
        vec3         *moved_at[F::width], *turned_at[F::width];
        uint32        count;
        wide_pair<F> *pairs;
        F             mass;    // over the mass term's step squared, as the inertia
        sym3x<F>      inertia; // world
        F             bound;
        vec3x<F>      target;             // the predicted move
        quatx<F>      predicted, started; // rotations: predicted, and at the step's start
        quatx<F>      rotation;
        vec3x<F>      moved, turned;
        vec3          nowhere[2]; // where the empty lanes put their moves
      };

      // The bodies of one colour that are swept together: the groups, then the others in order.
      struct wide_run {
        uint32 group, group_end;
        uint32 single, single_end;
      };

      struct wide_rank;

      // What a group is filled from: its bodies, and the room for its pairs and their points.
      struct wide_plan {
        const wide_rank *ranks;
        uint32           bodies, count; // count: the most pairs of a body
        usize            pair, push;    // the first of its own in wide_sweep
      };

      // The bodies of one step, cut into groups and singles.
      template <class F> struct wide_sweep {
        wide_run     *runs;
        uint32        run_count;
        uint32       *single;   // the bodies one at a time
        uint8        *in_lanes; // per body
        wide_body<F> *groups;
        uint32        group_count;
        wide_plan    *plans; // per group
        wide_pair<F> *pairs;
        wide_push<F> *pushes;
      };

      // What a sweep reads and marks for stopping early.
      struct wide_stop {
        bool          enabled;
        fp64          at, free_at;
        const uint32 *group;
        const uint8  *is_free; // the bodies that go by free_at, null without joints
        const uint8  *done;

        std::atomic<uint8> *stirred; // per body, a mark for the group it names
      };

      // Marks body i's group as one that still moves. Several threads may do so at once. Only the
      // first writes, as each write takes the cache line from the others.
      inline void stir( const wide_stop &stop, uint32 i ) {
        std::atomic<uint8> &mark = stop.stirred[stop.group[i]];
        if( mark.load( std::memory_order_relaxed ) == 0 ) {
          mark.store( 1, std::memory_order_relaxed );
        }
      }

      // Whose forces a sweep notes for even_velocities, of the bodies in step_rows::noted. Only
      // those of a body's last move are read, and noting them costs about as much as the move.
      enum force_notes : uint32 {
        note_none  = 0, // they all move again
        note_calm  = 1, // a group that nobody has stirred yet may be done after this sweep
        note_unhit = 2, // the same for the groups with a hit, and the others are done after it
        note_all   = 3,
      };

      // Whether a group is stirred yet depends on the threads' timing. So where it isn't noted for
      // that it has to move again, and be noted then.
      inline bool is_noted(
        force_notes notes, const step_rows &rows, const wide_stop &stop, uint32 i
      ) {
        if( notes == note_none || rows.noted == nullptr || !rows.noted[i] ) {
          return false;
        }
        const bool ends = notes == note_all || ( notes == note_unhit && !rows.hit[i] );
        return ends || stop.stirred[stop.group[i]].load( std::memory_order_relaxed ) == 0;
      }

      // What a body's stiffness is shared out over: the weights of those it touches or is joined
      // to, summed, and how many they are.
      struct body_loads {
        fp64   *weights;
        uint32 *touching;
      };

      struct wide_spares;

      // What a pair is found to be as its rows are built.
      constexpr uint8 mark_hit = 1, mark_bounces = 2;

      // What the rows are built from, and what they are stored back to.
      struct row_source {
        const world               *w;
        const avbd_options        *o;
        fp64                       h;
        const avbd_start          *start;
        const uint32              *contact; // per pair, the world's
        moved_points               points;
        const avbd_contact_memory *memory;      // per contact
        const uint32              *first_joint; // per body, where its joints begin, or null
        body_loads                 loads;
        const fp64                *part; // per pair, one over how many its two bodies have together
        const wide_spares         *spares; // what empty lanes read
        uint8                     *marks;  // per pair, set as its rows are built
      };

      // The mass term's step under BDF2.
      inline fp64 smooth_step( fp64 h ) { return h * 2 / 3; }

      // The step that a pair's stiffnesses go by: a joined body steps by BDF2.
      inline fp64 step_of( const row_source &from, uint32 a, uint32 b ) {
        const uint32 *first = from.first_joint;
        const bool    joined =
          first != nullptr && ( first[a] < first[a + 1] || first[b] < first[b + 1] );
        return joined ? smooth_step( from.h ) : from.h;
      }

      // The share of its stiffness that `self` gives its pair with `other`: by its weight, or in a
      // hit by how many it touches. Bodies of several parts can have many pairs together, which
      // split it: with the whole of it each they would be far too stiff for the iterations to
      // converge, and throw the bodies apart. A body that can't move takes the other's stiffness
      // instead.
      struct pair_share {
        fp64 calm, hit;
      };

      inline pair_share share_of( const row_source &from, uint32 self, uint32 other, uint32 pair ) {
        const uint32 touching = from.loads.touching[self];
        if( touching == 0 ) {
          return pair_share{ 1, 1 };
        }
        const body *bodies = from.w->bodies;
        return pair_share{
          neighbour_weight( bodies[self], bodies[other] ) / from.loads.weights[self] *
            from.part[pair],
          from.part[pair] / fp64( touching )
        };
      }

      // ---- The stiffnesses of a record ----

      // Sets the start, the ramps and the caps of all of a pair's lines, four lines at a time, and
      // holds the stiffnesses they carried between start and cap. Each side goes by its own body's
      // mass as the line sees it, over h^2, times its share. Beside a sleeper the normals' may only
      // grow slowly (avbd_tuning::asleep_growth).
      inline void set_pair_stiffness(
        avbd_contact &c, const body &ba, const body &bb, const avbd_options &o, fp64 h,
        const fp64 *share
      ) {
        using F = f64x4;
        avbd_line  *line[geometric::manifold_point_room + 8];
        const vec3 *turn[2][geometric::manifold_point_room + 8];
        fp64 moves[geometric::manifold_point_room + 8], begin[geometric::manifold_point_room + 8],
          ramp[geometric::manifold_point_room + 8];
        uint32 count = 0;
        for( uint32 k = 0; k < c.count; ++k, ++count ) {
          line[count]    = &c.push[k];
          turn[0][count] = &c.turn[k][0];
          turn[1][count] = &c.turn[k][1];
          moves[count]   = 1;
          begin[count]   = o.tuning.normal_start;
          ramp[count]    = o.tuning.ramp;
        }
        for( int k = 0; k < 2; ++k, ++count ) {
          line[count]    = &c.drag[k];
          turn[0][count] = &c.slide[k][0];
          turn[1][count] = &c.slide[k][1];
          moves[count]   = 1;
          begin[count]   = 1;
          ramp[count]    = o.tuning.ramp * o.tuning.friction_ramp;
        }
        for( int k = 0; k < 3; ++k, ++count ) {
          line[count]    = k == 0 ? &c.twist : &c.roll[k - 1];
          turn[0][count] = k == 0 ? &c.normal : &c.tangent[k - 1];
          turn[1][count] = turn[0][count];
          moves[count]   = 0;
          begin[count]   = 1;
          ramp[count]    = o.tuning.ramp * ( k == 0 ? o.tuning.friction_ramp : 1 );
        }
        const body *bodies[2] = { &ba, &bb };
        const F     zero( 0.0 );
        const bool  asleep = ba.asleep || bb.asleep;
        const fp64  rise   = ( 1 + o.tuning.asleep_growth ) / o.tuning.normal_start;
        for( uint32 from = 0; from < count; from += 4 ) {
          avbd_line   spare;
          F           s[2], ll, low, up, slowly;
          vec3x<F>    ja[2];
          fp64       *at[2][4];
          const vec3 *turns[2][4];
          for( uint32 i = 0; i < 4; ++i ) {
            const uint32 k = from + i < count ? from + i : count - 1;
            avbd_line   &l = from + i < count ? *line[k] : spare;
            if( from + i >= count ) {
              spare = *line[k];
            }
            at[0][i]    = &l.c0;
            at[1][i]    = l.ramp;
            turns[0][i] = turn[0][k];
            turns[1][i] = turn[1][k];
            set_lane( ll, i, moves[k] );
            set_lane( low, i, begin[k] );
            set_lane( up, i, ramp[k] );
            set_lane( slowly, i, asleep && k < c.count ? 1.0 : 0.0 );
          }
          for( int side = 0; side < 2; ++side ) {
            const mat3 &m = bodies[side]->inverse_inertia;
            sym3x<F>    inertia;
            inertia.xx = F( m( 0, 0 ) );
            inertia.xy = F( m( 0, 1 ) );
            inertia.xz = F( m( 0, 2 ) );
            inertia.yy = F( m( 1, 1 ) );
            inertia.yz = F( m( 1, 2 ) );
            inertia.zz = F( m( 2, 2 ) );
            ja[side]   = take_vec3<F>( turns[side] );
            const F k  = mul_add(
              F( bodies[side]->inverse_mass ), ll, dot( ja[side], mul( inertia, ja[side] ) )
            );
            const F::mask moving = above( k, zero );
            const F       soft   = only( moving, F( 1 / ( h * h ) ) / pick( moving, k, F( 1.0 ) ) );
            s[side]              = soft * F( share[side] );
          }
          F c0, lambda, k[2], ramps[2], caps[2];
          take4( at[0], c0, lambda, k[0], k[1] );
          for( int side = 0; side < 2; ++side ) {
            // a side that can't move takes the other's
            const F       whole = pick( above( s[side], zero ), s[side], s[1 - side] );
            const F::mask slow  = both( above( slowly, zero ), above( k[side], zero ) );
            const F       soft  = pick( slow, lower( whole, k[side] * F( rise ) ), whole );
            ramps[side]         = up * soft;
            caps[side]          = soft * F( o.tuning.most );
            k[side]             = lower( higher( k[side], soft * low ), caps[side] );
          }
          give4( at[0], c0, lambda, k[0], k[1] );
          give4( at[1], ramps[0], ramps[1], caps[0], caps[1] );
        }
      }

      // ---- Rotations ----

      // rotation_delta and rotation_step (over 1) in lanes; a lane that turns too far for the
      // series takes the exact form by itself.
      template <class F>
      STYX_FORCE_INLINE vec3x<F> rotation_delta( const quatx<F> &r, const quatx<F> &r0 ) {
        const F        zero( 0.0 );
        const vec3x<F> rv = { r.x, r.y, r.z }, sv = { r0.x, r0.y, r0.z };
        // the vector part of r conj( r0 )
        const vec3x<F>         v    = mul_take( sv, r.w, rv * r0.w ) - cross( rv, sv );
        const F                w    = mul_add( r.w, r0.w, dot( rv, sv ) );
        const typename F::mask back = above( zero, w );
        const F                q    = dot( v, v );
        F                      by   = mul_add( q, F( 35.0 / 576 ), F( 5.0 / 56 ) );
        by                          = mul_add( q, by, F( 3.0 / 20 ) );
        by                          = mul_add( q, by, F( 1.0 / 3 ) );
        by                          = mul_add( q, by, F( 2.0 ) );
        by                          = pick( back, zero - by, by );
        vec3x<F> out                = v * by;
        uint32   large              = bits_of( above( q, F( 0.02 * 0.02 ) ) );
        for( uint32 i = 0; large != 0; ++i, large >>= 1 ) {
          if( ( large & 1 ) != 0 ) {
            const vec3 one = rotation_delta(
              quat( lane( r.x, i ), lane( r.y, i ), lane( r.z, i ), lane( r.w, i ) ),
              quat( lane( r0.x, i ), lane( r0.y, i ), lane( r0.z, i ), lane( r0.w, i ) )
            );
            set_lane( out.x, i, one.x );
            set_lane( out.y, i, one.y );
            set_lane( out.z, i, one.z );
          }
        }
        return out;
      }

      template <class F>
      STYX_FORCE_INLINE quatx<F> rotation_step( const quatx<F> &q, const vec3x<F> &w ) {
        const F one( 1.0 ), half( 0.5 );
        const F a2        = dot( w, w );
        const F x         = F( 0.25 ) * a2;
        F       sine      = mul_take( x, F( 1.0 / 5040 ), F( 1.0 / 120 ) );
        sine              = mul_take( x, sine, F( 1.0 / 6 ) );
        sine              = half * mul_take( x, sine, one );
        F cosine          = mul_take( x, F( 1.0 / 720 ), F( 1.0 / 24 ) );
        cosine            = mul_take( x, cosine, half );
        cosine            = mul_take( x, cosine, one );
        const vec3x<F> tv = w * sine, qv = { q.x, q.y, q.z };
        const vec3x<F> v = mul_add( qv, cosine, tv * q.w ) + cross( tv, qv );
        const F        s =
          mul_take( tv.x, q.x, mul_take( tv.y, q.y, mul_take( tv.z, q.z, cosine * q.w ) ) );
        const F  by    = one / root( mul_add( s, s, dot( v, v ) ) );
        quatx<F> out   = { v.x * by, v.y * by, v.z * by, s * by };
        uint32   large = bits_of( above( a2, F( 0.04 * 0.04 ) ) );
        for( uint32 i = 0; large != 0; ++i, large >>= 1 ) {
          if( ( large & 1 ) != 0 ) {
            const quat single = rotation_step(
              quat( lane( q.x, i ), lane( q.y, i ), lane( q.z, i ), lane( q.w, i ) ),
              vec3( lane( w.x, i ), lane( w.y, i ), lane( w.z, i ) ), 1
            );
            set_lane( out.x, i, single.x );
            set_lane( out.y, i, single.y );
            set_lane( out.z, i, single.z );
            set_lane( out.w, i, single.w );
          }
        }
        return out;
      }

      // ---- The primal pass ----

      // body_sum in lanes: the 6 x 6 matrix's lower triangle in its 3 x 3 blocks (moves, turns by
      // moves with a row per turn, turns), and the two halves of the right-hand side.
      template <class F> struct wide_sum {
        sym3x<F> ll;
        vec3x<F> al[3];
        sym3x<F> aa;
        vec3x<F> push, twist;

        STYX_FORCE_INLINE void add_turn( const vec3x<F> &ja, const vec3x<F> &kja, const F &f ) {
          twist = mul_add( ja, f, twist );
          aa.xx = mul_add( kja.x, ja.x, aa.xx );
          aa.xy = mul_add( kja.x, ja.y, aa.xy );
          aa.xz = mul_add( kja.x, ja.z, aa.xz );
          aa.yy = mul_add( kja.y, ja.y, aa.yy );
          aa.yz = mul_add( kja.y, ja.z, aa.yz );
          aa.zz = mul_add( kja.z, ja.z, aa.zz );
        }
        STYX_FORCE_INLINE void add_move(
          const vec3x<F> &jl, const vec3x<F> &kja, const F &k, const F &f
        ) {
          const vec3x<F> kjl = jl * k;
          push               = mul_add( jl, f, push );
          ll.xx              = mul_add( kjl.x, jl.x, ll.xx );
          ll.xy              = mul_add( kjl.x, jl.y, ll.xy );
          ll.xz              = mul_add( kjl.x, jl.z, ll.xz );
          ll.yy              = mul_add( kjl.y, jl.y, ll.yy );
          ll.yz              = mul_add( kjl.y, jl.z, ll.yz );
          ll.zz              = mul_add( kjl.z, jl.z, ll.zz );
          al[0]              = mul_add( jl, kja.x, al[0] );
          al[1]              = mul_add( jl, kja.y, al[1] );
          al[2]              = mul_add( jl, kja.z, al[2] );
        }
      };

      // How large a pair's bodies have moved against each other, own less other.
      template <class F> struct wide_move {
        vec3x<F> moved, turned, other;
      };

      template <class F>
      STYX_FORCE_INLINE wide_move<F> move_of( const wide_body<F> &b, const wide_pair<F> &p ) {
        return wide_move<F>{
          b.moved - take_vec3<F>( p.moved ), b.turned, take_vec3<F>( p.turned )
        };
      }

      // held_share in lanes, and where the two are past the bound.
      template <class F> struct wide_share {
        F                share;
        typename F::mask past;
      };

      template <class F>
      STYX_FORCE_INLINE wide_share<F> held_share( const F &f0, const F &f1, const F &bound ) {
        const F                one( 1.0 );
        const F                l2   = mul_add( f0, f0, f1 * f1 );
        const typename F::mask past = above( l2, bound * bound );
        return wide_share<F>{ pick( past, bound / root( pick( past, l2, one ) ), one ), past };
      }

      // Adds what a pair puts on the body in each lane.
      template <class F>
      STYX_FORCE_INLINE void add_pair(
        wide_sum<F> &sum, const wide_body<F> &b, const wide_pair<F> &p
      ) {
        const F            zero( 0.0 );
        const vec3x<F>     none  = { zero, zero, zero };
        const wide_move<F> m     = move_of( b, p );
        const F            along = dot( p.normal, m.moved );
        F                  k_all = zero, f_all = zero;
        vec3x<F>           lever = none;
        for( uint32 k = 0; k < p.count; ++k ) {
          const wide_push<F> &q = p.push[k];
          const F             gap =
            q.line.start + along + dot( q.turn_own, m.turned ) + dot( q.turn_other, m.other );
          const F        f   = lower( mul_add( q.line.own, gap, q.line.lambda ), zero );
          const vec3x<F> kja = q.turn_own * q.line.own;
          sum.add_turn( q.turn_own, kja, f );
          lever = lever + kja;
          k_all = k_all + q.line.own;
          f_all = f_all + f;
        }
        sum.add_move( p.normal, lever, k_all, f_all );
        const typename F::mask grips = either( above( p.bound_t, zero ), above( p.bound_w, zero ) );
        if( bits_of( grips ) == 0 ) {
          return;
        }
        const vec3x<F> turned = m.turned - m.other;
        F              k[2], f[2];
        for( int x = 0; x < 2; ++x ) {
          const F v = p.drag[x].start + dot( p.tangent[x], m.moved ) +
                      dot( p.slide_own[x], m.turned ) + dot( p.slide_other[x], m.other );
          k[x]      = only( grips, p.drag[x].own );
          f[x]      = mul_add( k[x], v, p.drag[x].lambda );
        }
        const F drag = held_share( f[0], f[1], p.bound_t ).share;
        for( int x = 0; x < 2; ++x ) {
          const vec3x<F> kja = p.slide_own[x] * k[x];
          const F        fx  = f[x] * drag;
          sum.add_turn( p.slide_own[x], kja, fx );
          sum.add_move( p.tangent[x], kja, k[x], fx );
        }
        const F kw = only( grips, p.twist.own );
        const F fw = mul_add( kw, p.twist.start + dot( p.normal, turned ), p.twist.lambda );
        sum.add_turn( p.normal, p.normal * kw, lower( higher( fw, zero - p.bound_w ), p.bound_w ) );
        const typename F::mask rolls = both( grips, above( p.bound_r, zero ) );
        if( bits_of( rolls ) != 0 ) {
          for( int x = 0; x < 2; ++x ) {
            k[x] = only( rolls, p.roll[x].own );
            f[x] = mul_add( k[x], p.roll[x].start + dot( p.tangent[x], turned ), p.roll[x].lambda );
          }
          const F roll = held_share( f[0], f[1], p.bound_r ).share;
          for( int x = 0; x < 2; ++x ) {
            sum.add_turn( p.tangent[x], p.tangent[x] * k[x], only( rolls, f[x] * roll ) );
          }
        }
      }

      template <class F> STYX_FORCE_INLINE wide_sum<F> sum_of( const wide_body<F> &b ) {
        const F        zero( 0.0 );
        const vec3x<F> none = { zero, zero, zero };
        wide_sum<F>    sum;
        sum.ll    = sym3x<F>{ b.mass, zero, zero, b.mass, zero, b.mass };
        sum.al[0] = sum.al[1] = sum.al[2] = none;
        sum.aa                            = b.inertia;
        sum.push                          = ( b.moved - b.target ) * b.mass;
        sum.twist = mul( b.inertia, rotation_delta( b.rotation, b.predicted ) );
        for( uint32 i = 0; i < b.count; ++i ) {
          add_pair( sum, b, b.pairs[i] );
        }
        return sum;
      }

      // solve6 in lanes, the matrix from its lower triangle: L D L^T, then the two substitutions.
      template <class F> struct wide_step {
        vec3x<F> move, turn;
      };

      template <class F> STYX_FORCE_INLINE wide_step<F> solve6( const wide_sum<F> &s ) {
        const F one( 1.0 );
        const F a[6][6] = {
          { s.ll.xx },
          { s.ll.xy, s.ll.yy },
          { s.ll.xz, s.ll.yz, s.ll.zz },
          { s.al[0].x, s.al[0].y, s.al[0].z, s.aa.xx },
          { s.al[1].x, s.al[1].y, s.al[1].z, s.aa.xy, s.aa.yy },
          { s.al[2].x, s.al[2].y, s.al[2].z, s.aa.xz, s.aa.yz, s.aa.zz },
        };
        F l[6][6], ld[6][6], inv[6];
        F x[6] = { s.push.x, s.push.y, s.push.z, s.twist.x, s.twist.y, s.twist.z };
        for( int i = 0; i < 6; ++i ) {
          F d = a[i][i];
          for( int j = 0; j < i; ++j ) {
            F t = a[i][j];
            for( int k = 0; k < j; ++k ) {
              t = mul_take( ld[i][k], l[j][k], t );
            }
            ld[i][j] = t;
            l[i][j]  = t * inv[j];
            d        = mul_take( t, l[i][j], d );
            x[i]     = mul_take( l[i][j], x[j], x[i] );
          }
          inv[i] = one / d;
        }
        for( int i = 5; i >= 0; --i ) {
          x[i] = x[i] * inv[i];
          for( int k = i + 1; k < 6; ++k ) {
            x[i] = mul_take( l[k][i], x[k], x[i] );
          }
        }
        return wide_step<F>{ { x[0], x[1], x[2] }, { x[3], x[4], x[5] } };
      }

      // The lanes whose bodies are not done, a bit each.
      template <class F> inline uint32 active_of( const wide_body<F> &b, const uint8 *done ) {
        uint32 bits = b.used;
        for( uint32 i = 0; i < F::width; ++i ) {
          if( ( bits >> i & 1 ) != 0 && done[b.index[i]] ) {
            bits &= ~( 1u << i );
          }
        }
        return bits;
      }

      template <class F> inline typename F::mask mask_of( uint32 bits ) {
        F on;
        for( uint32 i = 0; i < F::width; ++i ) {
          set_lane( on, i, fp64( bits >> i & 1 ) );
        }
        return above( on, F( 0.5 ) );
      }

      // What the pairs pushed the bodies of the lanes in `of` with, where all stand now.
      template <class F>
      inline void note_forces( const wide_body<F> &b, uint32 of, const step_rows &rows ) {
        const F        zero( 0.0 );
        const vec3x<F> none = { zero, zero, zero };
        for( uint32 n = 0; n < b.count; ++n ) {
          const wide_pair<F> &p = b.pairs[n];
          wide_sum<F>         sum;
          sum.ll = sum.aa = sym3x<F>{ zero, zero, zero, zero, zero, zero };
          sum.al[0] = sum.al[1] = sum.al[2] = sum.push = sum.twist = none;
          add_pair( sum, b, p );
          for( uint32 i = 0; i < F::width; ++i ) {
            if( ( of >> i & 1 ) != 0 && p.index[i] != no_pair ) {
              const int   side = lane( p.side, i ) > 0.5 ? 1 : 0;
              pair_force &to   = rows.forces[p.index[i]];
              to.push[side] =
                vec3( lane( sum.push.x, i ), lane( sum.push.y, i ), lane( sum.push.z, i ) );
              to.twist[side] =
                vec3( lane( sum.twist.x, i ), lane( sum.twist.y, i ), lane( sum.twist.z, i ) );
            }
          }
        }
      }

      // One Newton step for each body of the groups from `from` to `to`.
      template <class F>
      inline void sweep_groups(
        const wide_sweep<F> &s, uint32 from, uint32 to, const step_rows &rows,
        const wide_stop &stop, force_notes notes
      ) {
        for( uint32 g = from; g < to; ++g ) {
          wide_body<F> &b      = s.groups[g];
          const uint32  active = active_of( b, stop.done );
          if( active == 0 ) {
            continue;
          }
          wide_step<F> dx = solve6( sum_of( b ) );
          if( active != ( 1u << F::width ) - 1 ) {
            const typename F::mask on = mask_of<F>( active );
            dx.move =
              vec3x<F>{ only( on, dx.move.x ), only( on, dx.move.y ), only( on, dx.move.z ) };
            dx.turn =
              vec3x<F>{ only( on, dx.turn.x ), only( on, dx.turn.y ), only( on, dx.turn.z ) };
          }
          const F zero( 0.0 );
          b.moved    = b.moved - dx.move;
          b.rotation = rotation_step(
            b.rotation, vec3x<F>{ zero - dx.turn.x, zero - dx.turn.y, zero - dx.turn.z }
          );
          b.turned = rotation_delta( b.rotation, b.started );
          give_vec3( b.moved_at, b.moved );
          give_vec3( b.turned_at, b.turned );
          const F reach =
            mul_add( root( dot( dx.turn, dx.turn ) ), b.bound, root( dot( dx.move, dx.move ) ) );
          const uint32 still = stop.enabled ? bits_of( above( F( stop.at ), reach ) ) : ~0u;
          for( uint32 i = 0; i < F::width; ++i ) {
            if( ( active >> i & 1 ) != 0 && ( still >> i & 1 ) == 0 ) {
              stir( stop, b.index[i] );
            }
          }
          uint32 noted = 0;
          for( uint32 i = 0; i < F::width && notes != note_none; ++i ) {
            const bool on = ( active >> i & 1 ) != 0;
            noted |= on && is_noted( notes, rows, stop, b.index[i] ) ? 1u << i : 0;
          }
          if( noted != 0 ) {
            note_forces( b, noted, rows );
          }
        }
      }

      // ---- The dual pass ----

      // How a kind of line's stiffness grows, as multiples of its soft one: by `ramp` times its
      // value, up to `most`.
      template <class F> struct wide_growth {
        F ramp, most;
      };

      template <class F>
      STYX_FORCE_INLINE void grow(
        wide_line<F> &l, const F &c, const wide_growth<F> &g, const typename F::mask &on
      ) {
        const F by = only( on, size_of( c ) ) * g.ramp;
        l.own      = lower( mul_add( l.soft_own, by, l.own ), l.soft_own * g.most );
        l.other    = lower( mul_add( l.soft_other, by, l.other ), l.soft_other * g.most );
      }

      template <class F>
      STYX_FORCE_INLINE void update_pair(
        wide_line<F> *l, const F *c, const F &bound, const wide_growth<F> &g,
        const typename F::mask &on
      ) {
        const F                f0    = mul_add( lower( l[0].own, l[0].other ), c[0], l[0].lambda );
        const F                f1    = mul_add( lower( l[1].own, l[1].other ), c[1], l[1].lambda );
        const wide_share<F>    held  = held_share( f0, f1, bound );
        const typename F::mask holds = only_not( on, held.past );
        grow( l[0], c[0], g, holds );
        grow( l[1], c[1], g, holds );
        l[0].lambda = pick( on, f0 * held.share, l[0].lambda );
        l[1].lambda = pick( on, f1 * held.share, l[1].lambda );
      }

      // update_contact for every pair of every group with a body that isn't done.
      template <class F>
      inline void update_groups(
        const wide_sweep<F> &s, uint32 from, uint32 to, const uint8 *done, const avbd_tuning &t
      ) {
        const F              zero( 0.0 ), reach( rolling_reach );
        const wide_growth<F> plain = { F( t.ramp ), F( t.most ) };
        const wide_growth<F> drags = { F( t.ramp * t.friction_ramp ), F( t.most ) };
        for( uint32 g = from; g < to; ++g ) {
          wide_body<F> &b      = s.groups[g];
          const uint32  active = active_of( b, done );
          if( active == 0 ) {
            continue;
          }
          const typename F::mask on = mask_of<F>( active );
          for( uint32 i = 0; i < b.count; ++i ) {
            wide_pair<F>      &p     = b.pairs[i];
            const wide_move<F> m     = move_of( b, p );
            const F            along = dot( p.normal, m.moved );
            F                  total = zero, twist = zero, rolling = zero;
            for( uint32 k = 0; k < p.count; ++k ) {
              wide_push<F> &q = p.push[k];
              const F       gap =
                q.line.start + along + dot( q.turn_own, m.turned ) + dot( q.turn_other, m.other );
              const F lambda =
                lower( mul_add( lower( q.line.own, q.line.other ), gap, q.line.lambda ), zero );
              const typename F::mask pushes = above( zero, lambda );
              grow( q.line, gap, plain, both( on, pushes ) );
              q.line.lambda = pick( on, lambda, q.line.lambda );
              const F push  = only( pushes, higher( zero - lambda, q.last ) );
              total         = total + push;
              twist         = mul_add( push, q.lever, twist );
              rolling       = mul_add( push, lower( q.lever, reach ), rolling );
            }
            p.bound_t = pick( on, p.friction * total, p.bound_t );
            p.bound_w = pick( on, p.friction * twist, p.bound_w );
            p.bound_r = pick( on, p.rolling * p.friction * rolling, p.bound_r );
            const typename F::mask grips =
              either( above( p.bound_t, zero ), above( p.bound_w, zero ) );
            const typename F::mask grown  = both( on, grips );
            const vec3x<F>         turned = m.turned - m.other;
            F                      v[2], r[2];
            for( int x = 0; x < 2; ++x ) {
              v[x] = p.drag[x].start + dot( p.tangent[x], m.moved ) +
                     dot( p.slide_own[x], m.turned ) + dot( p.slide_other[x], m.other );
              r[x] = p.roll[x].start + dot( p.tangent[x], turned );
            }
            update_pair( p.drag, v, p.bound_t, drags, grown );
            update_pair( p.roll, r, p.bound_r, plain, grown );
            const F w = p.twist.start + dot( p.normal, turned );
            const F f = mul_add( lower( p.twist.own, p.twist.other ), w, p.twist.lambda );
            grow( p.twist, w, drags, both( grown, above( p.bound_w, size_of( f ) ) ) );
            p.twist.lambda =
              pick( grown, lower( higher( f, zero - p.bound_w ), p.bound_w ), p.twist.lambda );
            // a pair that lost its grip carries no friction
            const typename F::mask lost = only_not( on, grips );
            if( bits_of( lost ) != 0 ) {
              wide_line<F> *lines[5] = { &p.drag[0], &p.drag[1], &p.twist, &p.roll[0], &p.roll[1] };
              for( int x = 0; x < 5; ++x ) {
                lines[x]->lambda = pick( lost, zero, lines[x]->lambda );
              }
            }
          }
        }
      }

      // ---- Building the groups and storing them back ----

      // The order of a colour's bodies: those with as many pairs together, so their groups have few
      // empty lanes.
      struct wide_rank {
        uint32 body, key;
      };
      struct by_wide_rank {
        uint32 key( const wide_rank &r ) const { return r.key; }
      };

      // What the empty lanes read: a body at rest that nothing moves, a contact that carries
      // nothing, and the poses of a body that stays where it is.
      struct wide_spares {
        body                      still;
        geometric::manifold_point point;
        avbd_contact_memory       memory;
        vec3                      none, up;
        quat                      level;
        mat3                      unit;
      };

      inline const wide_spares *make_spares( mem::arena_ref scratch ) {
        wide_spares *s = scratch.push_array<wide_spares>( 1 );
        std::memset( static_cast<void *>( s ), 0, sizeof( wide_spares ) );
        s->up    = vec3( 0, 0, 1 );
        s->level = quat::identity();
        s->unit  = mat3( 1.0 );
        return s;
      }

      template <class F>
      STYX_FORCE_INLINE vec3x<F> only( const typename F::mask &on, const vec3x<F> &v ) {
        return vec3x<F>{ only( on, v.x ), only( on, v.y ), only( on, v.z ) };
      }

      // any_perpendicular in lanes.
      template <class F> STYX_FORCE_INLINE vec3x<F> any_perpendicular( const vec3x<F> &n ) {
        const F                zero( 0.0 );
        const typename F::mask along_x = above( F( 0.6 ), size_of( n.x ) );
        const vec3x<F>         u =
          { pick( along_x, zero, zero - n.z ), pick( along_x, n.z, zero ),
            pick( along_x, zero - n.y, n.x ) };
        return u * ( F( 1.0 ) / root( dot( u, u ) ) );
      }

      // One body of the pair in each lane, as the step begins.
      template <class F> struct wide_end {
        vec3x<F> position, velocity, angular;
        F        inverse_mass, friction, rolling, asleep; // 1 for a sleeper, else 0
        sym3x<F> inertia;                                 // the inverse, world
      };

      template <class F>
      inline wide_end<F> take_end( const body *const *b, const vec3 *const *position ) {
        wide_end<F> out;
        const vec3 *v[5][F::width];
        for( uint32 i = 0; i < F::width; ++i ) {
          const vec3 *rows = reinterpret_cast<const vec3 *>( &b[i]->inverse_inertia );
          v[0][i]          = &b[i]->velocity;
          v[1][i]          = &b[i]->angular_velocity;
          for( int k = 0; k < 3; ++k ) {
            v[2 + k][i] = rows + k;
          }
          set_lane( out.inverse_mass, i, b[i]->inverse_mass );
          set_lane( out.asleep, i, b[i]->asleep ? 1.0 : 0.0 );
          set_lane( out.friction, i, b[i]->friction );
          set_lane( out.rolling, i, b[i]->rolling );
        }
        out.position     = take_vec3<F>( position );
        out.velocity     = take_vec3<F>( v[0] );
        out.angular      = take_vec3<F>( v[1] );
        const vec3x<F> x = take_vec3<F>( v[2] ), y = take_vec3<F>( v[3] );
        const vec3x<F> z = take_vec3<F>( v[4] );
        out.inertia      = sym3x<F>{ x.x, x.y, x.z, y.y, y.z, z.z };
        return out;
      }

      // Per side the share of the stiffness, over the step squared.
      template <class F> struct wide_stiff {
        F own, other;
      };

      // Sets a line's soft stiffnesses. `moves` is 1 for a line along which the bodies move, 0 for
      // one about which they only turn. 0 all of it outside `there`.
      template <class F>
      STYX_FORCE_INLINE void soften(
        wide_line<F> &l, const F &moves, const vec3x<F> &ja_own, const vec3x<F> &ja_other,
        const wide_end<F> &own, const wide_end<F> &other, const wide_stiff<F> &share,
        const typename F::mask &there
      ) {
        const F zero( 0.0 ), one( 1.0 );
        const F k0 = mul_add( own.inverse_mass, moves, dot( ja_own, mul( own.inertia, ja_own ) ) );
        const F k1 =
          mul_add( other.inverse_mass, moves, dot( ja_other, mul( other.inertia, ja_other ) ) );
        const typename F::mask m0 = above( k0, zero ), m1 = above( k1, zero );
        const F                s0 = only( both( m0, there ), share.own / pick( m0, k0, one ) );
        const F                s1 = only( both( m1, there ), share.other / pick( m1, k1, one ) );
        // a side that can't move takes the other's
        l.soft_own   = pick( m0, s0, s1 );
        l.soft_other = pick( m1, s1, s0 );
      }

      // Where `asleep`, holds the soft stiffnesses down to `rise` times those that the line
      // carried, if it carried any (avbd_tuning::asleep_growth).
      template <class F>
      STYX_FORCE_INLINE void hold_down(
        wide_line<F> &l, const typename F::mask &asleep, const F &rise
      ) {
        const F                zero( 0.0 );
        const typename F::mask own   = both( asleep, above( l.own, zero ) );
        const typename F::mask other = both( asleep, above( l.other, zero ) );
        l.soft_own                   = pick( own, lower( l.soft_own, l.own * rise ), l.soft_own );
        l.soft_other = pick( other, lower( l.soft_other, l.other * rise ), l.soft_other );
      }

      // Holds the stiffnesses that a line carried between start and cap.
      template <class F>
      STYX_FORCE_INLINE void hold_between( wide_line<F> &l, fp64 start, fp64 most ) {
        l.own   = lower( higher( l.own, l.soft_own * F( start ) ), l.soft_own * F( most ) );
        l.other = lower( higher( l.other, l.soft_other * F( start ) ), l.soft_other * F( most ) );
      }

      // even_out in lanes, where `hit`.
      template <class F>
      STYX_FORCE_INLINE void even_out(
        wide_line<F> &l, const typename F::mask &hit, const avbd_tuning &t
      ) {
        const F                one( 1.0 );
        const F                least = lower( l.soft_own, l.soft_other );
        const F                most  = higher( l.soft_own, l.soft_other );
        const typename F::mask on    = both( hit, above( most, F( t.uneven_from ) * least ) );
        if( bits_of( on ) == 0 ) {
          return;
        }
        const F                ratio = most / pick( on, least, one );
        const typename F::mask part  = above( F( t.uneven_all ), ratio );
        const F                share = only(
          on,
          pick(
            part, ( ratio - F( t.uneven_from ) ) * F( 1 / ( t.uneven_all - t.uneven_from ) ), one
          )
        );
        F *lines[2][2] = { { &l.own, &l.other }, { &l.soft_own, &l.soft_other } };
        for( int k = 0; k < 2; ++k ) {
          F      &a = *lines[k][0], &b = *lines[k][1];
          const F mean = F( 2.0 ) * a * b / pick( on, a + b, one );
          a            = mul_add( mean - a, share, a );
          b            = mul_add( mean - b, share, b );
        }
      }

      // Where a pair's rows are taken from, lane by lane.
      template <class F> struct wide_taken {
        const vec3                      *normal[F::width];
        const geometric::manifold_point *points[F::width];
        const avbd_contact_memory       *memory[F::width];
        uint32                           count[F::width]; // points, 0 in an empty lane
        F                                calm_own, calm_other, hit_own, hit_other; // pair_share
        F                                per_step; // 1 / step^2, for the stiffness
      };

      static_assert( sizeof( avbd_point_memory ) == 4 * sizeof( fp64 ), "set_rows reads it so" );
      static_assert(
        offsetof( avbd_friction_memory, rolling_penalty ) ==
          offsetof( avbd_friction_memory, penalty ) + 6 * sizeof( fp64 ),
        "set_rows reads them as ten in a row"
      );

      // Builds a pair's rows in lanes, as set_contact and set_pair_stiffness do one pair's, with
      // each lane's own body first. p has its side, its count and room for its points. What both
      // copies of a pair need alike is summed so that both get the same bits. Returns the lanes
      // that hit.
      template <class F>
      inline uint32 set_rows(
        wide_pair<F> &p, const wide_taken<F> &from, const wide_end<F> &own,
        const wide_end<F> &other, const row_source &source
      ) {
        using mask                 = typename F::mask;
        const wide_spares  &spares = *source.spares;
        const avbd_options &o      = *source.o;
        const avbd_tuning  &t      = o.tuning;
        const F             zero( 0.0 ), one( 1.0 ), half( 0.5 );
        const mask          is_b = above( p.side, half );
        const F             sign = pick( is_b, F( -1.0 ), one );
        F                   counts;
        for( uint32 i = 0; i < F::width; ++i ) {
          set_lane( counts, i, from.count[i] );
        }
        const mask     some = above( counts, zero );
        const vec3x<F> n0 = take_vec3<F>( from.normal ), t0 = any_perpendicular( n0 );
        p.normal         = n0 * sign;
        p.tangent[0]     = t0 * sign;
        p.tangent[1]     = cross( n0, t0 ) * sign;
        const vec3x<F> n = p.normal, back = { zero - n.x, zero - n.y, zero - n.z };
        const vec3x<F> none = { zero, zero, zero };
        vec3x<F>       mid[geometric::manifold_point_room];
        vec3x<F>       centre = none, centre_own = none, centre_other = none;
        mask           hit  = above( zero, zero );
        const fp64     keep = t.force_kept, faded = normal_keep( o );
        for( uint32 k = 0; k < p.count; ++k ) {
          wide_push<F> &q     = p.push[k];
          const mask    there = above( counts, F( fp64( k ) ) );
          const vec3   *at[2][F::width];
          const fp64   *held[F::width];
          F             distance;
          for( uint32 i = 0; i < F::width; ++i ) {
            const bool                       has = k < from.count[i];
            const geometric::manifold_point &mp  = has ? from.points[i][k] : spares.point;
            const bool                       b   = lane( p.side, i ) > 0.5;
            at[0][i]                             = b ? &mp.point_b : &mp.point_a;
            at[1][i]                             = b ? &mp.point_a : &mp.point_b;
            held[i] = &( has ? from.memory[i]->point[k] : spares.memory.point[0] ).lambda_n;
            set_lane( distance, i, mp.distance );
          }
          const vec3x<F> on_own = take_vec3<F>( at[0] ), on_other = take_vec3<F>( at[1] );
          const vec3x<F> arm = on_own - own.position, arm_other = on_other - other.position;
          const vec3x<F> away = n * ( distance * half );
          mid[k]              = ( on_own + on_other ) * half;
          centre              = centre + only( there, mid[k] );
          centre_own          = centre_own + only( there, arm - away );
          centre_other        = centre_other + only( there, arm_other + away );
          q.turn_own          = cross( arm, n );
          q.turn_other        = cross( arm_other, back );
          const F approach =
            dot( n, own.velocity - other.velocity ) +
            ( dot( q.turn_own, own.angular ) + dot( q.turn_other, other.angular ) );
          const F closes = mul_add( higher( distance, zero ), F( 1 / source.h ), approach );
          hit            = either( hit, both( there, above( F( -t.impact_speed ), closes ) ) );
          F k_a, k_b;
          take4( held, q.line.lambda, q.last, k_a, k_b );
          q.line.lambda = q.line.lambda * F( keep );
          q.line.own    = pick( is_b, k_b, k_a ) * F( faded );
          q.line.other  = pick( is_b, k_a, k_b ) * F( faded );
          q.line.start  = distance * pick( above( distance, zero ), one, F( 1 - t.overlap_left ) );
        }
        const F             each = one / pick( some, counts, one );
        const fp64          slid = 1 - t.slip_left;
        const uint32        hits = bits_of( hit );
        const F             by   = from.per_step;
        const wide_stiff<F> share =
          { pick( hit, from.hit_own, from.calm_own ) * by,
            pick( hit, from.hit_other, from.calm_other ) * by };
        centre       = centre * each;
        centre_own   = centre_own * each;
        centre_other = centre_other * each;
        // the friction, from the last step's as world vectors
        const vec3 *v[4][F::width];
        const fp64 *held[2][F::width];
        F           extra[2];
        for( uint32 i = 0; i < F::width; ++i ) {
          const avbd_friction_memory &m = from.memory[i]->friction;
          v[0][i]                       = &m.slid;
          v[1][i]                       = &m.lambda_t;
          v[2][i]                       = &m.rolled;
          v[3][i]                       = &m.lambda_r;
          held[0][i]                    = &m.penalty[0][0];
          held[1][i]                    = &m.rolling_penalty[0][0];
          set_lane( extra[0], i, m.penalty[1][1] );
          set_lane( extra[1], i, m.penalty[1][2] );
          set_lane( p.twist.start, i, m.twisted * slid );
          set_lane( p.twist.lambda, i, m.lambda_w * keep );
        }
        F grip[4], roll[4]; // A's two and its twist, then B's first; A's two, then B's
        take4( held[0], grip[0], grip[1], grip[2], grip[3] );
        take4( held[1], roll[0], roll[1], roll[2], roll[3] );
        const F        side_a[3] = { grip[0], grip[1], grip[2] };
        const F        side_b[3] = { grip[3], extra[0], extra[1] };
        const vec3x<F> slid_by = take_vec3<F>( v[0] ), dragged = take_vec3<F>( v[1] );
        const vec3x<F> rolled_by = take_vec3<F>( v[2] ), rolled = take_vec3<F>( v[3] );
        for( int x = 0; x < 2; ++x ) {
          p.slide_own[x]   = cross( centre_own, p.tangent[x] );
          p.slide_other[x] = cross(
            centre_other,
            vec3x<F>{ zero - p.tangent[x].x, zero - p.tangent[x].y, zero - p.tangent[x].z }
          );
          p.drag[x].start  = dot( p.tangent[x], slid_by ) * sign * F( slid );
          p.drag[x].lambda = dot( p.tangent[x], dragged ) * sign * F( keep );
          p.drag[x].own    = pick( is_b, side_b[x], side_a[x] );
          p.drag[x].other  = pick( is_b, side_a[x], side_b[x] );
          p.roll[x].start  = dot( p.tangent[x], rolled_by ) * sign * F( slid );
          p.roll[x].lambda = dot( p.tangent[x], rolled ) * sign * F( keep );
          p.roll[x].own    = pick( is_b, roll[2 + x], roll[x] );
          p.roll[x].other  = pick( is_b, roll[x], roll[2 + x] );
          soften( p.drag[x], one, p.slide_own[x], p.slide_other[x], own, other, share, some );
          soften( p.roll[x], zero, p.tangent[x], p.tangent[x], own, other, share, some );
          hold_between( p.drag[x], 1, t.most );
          hold_between( p.roll[x], 1, t.most );
        }
        p.twist.own   = pick( is_b, side_b[2], side_a[2] );
        p.twist.other = pick( is_b, side_a[2], side_b[2] );
        soften( p.twist, zero, n, n, own, other, share, some );
        hold_between( p.twist, 1, t.most );
        // the last step's pushes count less the faster the pair slides (avbd_tuning)
        const vec3x<F> slip   = ( own.velocity + cross( own.angular, centre_own ) ) -
                                ( other.velocity + cross( other.angular, centre_other ) );
        const vec3x<F> across = mul_take( n, dot( slip, n ), slip );
        const F        speed  = root( dot( across, across ) );
        const F        fade   = lower( higher( F( 2.0 ) - speed / F( t.slide_speed ), zero ), one );
        // the points' stiffnesses, and the bounds that their pushes give (set_friction_bounds)
        const mask asleep = above( own.asleep + other.asleep, zero );
        const bool sleeps = bits_of( asleep ) != 0;
        const F    rise( ( 1 + t.asleep_growth ) / t.normal_start );
        F          total = zero, twist = zero, rolling = zero;
        for( uint32 k = 0; k < p.count; ++k ) {
          wide_push<F>  &q     = p.push[k];
          const mask     there = above( counts, F( fp64( k ) ) );
          const vec3x<F> d     = mid[k] - centre;
          const vec3x<F> flat  = mul_take( n, dot( d, n ), d );
          q.lever              = only( there, root( dot( flat, flat ) ) );
          q.last               = q.last * fade;
          soften( q.line, one, q.turn_own, q.turn_other, own, other, share, there );
          if( sleeps ) {
            hold_down( q.line, asleep, rise );
          }
          hold_between( q.line, t.normal_start, t.most );
          if( hits != 0 ) {
            even_out( q.line, hit, t );
          }
          const F push =
            only( above( zero, q.line.lambda ), higher( zero - q.line.lambda, q.last ) );
          total   = total + push;
          twist   = mul_add( push, q.lever, twist );
          rolling = mul_add( push, lower( q.lever, F( rolling_reach ) ), rolling );
        }
        p.friction = root( own.friction * other.friction );
        p.rolling  = higher( own.rolling, other.rolling );
        p.bound_t  = p.friction * total;
        p.bound_w  = p.friction * twist;
        p.bound_r  = p.rolling * p.friction * rolling;
        return hits;
      }

      // Builds a group from its bodies and their contacts.
      template <class F>
      inline void fill_group(
        wide_body<F> &g, const wide_plan &plan, wide_pair<F> *pairs, wide_push<F> *pushes,
        const row_source &from, const step_rows &s, const uint8 *in_lanes
      ) {
        const world       &w      = *from.w;
        const avbd_start  &st     = *from.start;
        const wide_spares &spares = *from.spares;
        const wide_rank   *ranks  = plan.ranks;
        const uint32       count  = plan.bodies;
        const vec3        &none   = spares.none;
        alignas( 64 ) vec3 target[F::width];
        const vec3        *v[4][F::width];
        const quat        *q[3][F::width];
        const vec3        *rows[3][F::width];
        const body        *bodies[F::width];
        const F            weight( s.weight );
        g.count = plan.count;
        g.pairs = pairs;
        g.used  = ( 1u << count ) - 1;
        for( uint32 i = 0; i < F::width; ++i ) {
          const bool   some = i < count;
          const uint32 at   = some ? ranks[i].body : 0;
          const mat3  &m    = some ? s.inertia[at] : spares.unit;
          bodies[i]         = some ? &w.bodies[at] : &spares.still;
          g.index[i]        = at;
          g.moved_at[i]     = some ? &st.moved[at] : &g.nowhere[0];
          g.turned_at[i]    = some ? &st.turned[at] : &g.nowhere[1];
          target[i]         = some ? s.inertial[at] - st.position[at] : none;
          v[0][i]           = &target[i];
          v[1][i]           = some ? &st.moved[at] : &none;
          v[2][i]           = some ? &st.turned[at] : &none;
          v[3][i]           = some ? &st.position[at] : &none;
          q[0][i]           = some ? &s.turn[at] : &spares.level;
          q[1][i]           = some ? &st.rotation[at] : &spares.level;
          q[2][i]           = some ? &bodies[i]->rotation : &spares.level;
          for( int k = 0; k < 3; ++k ) {
            rows[k][i] = reinterpret_cast<const vec3 *>( &m ) + k;
          }
          set_lane( g.mass, i, some ? s.weight / bodies[i]->inverse_mass : 1 );
          set_lane( g.bound, i, bodies[i]->bound );
        }
        const vec3x<F> x = take_vec3<F>( rows[0] ) * weight, y = take_vec3<F>( rows[1] ) * weight;
        const vec3x<F> z      = take_vec3<F>( rows[2] ) * weight;
        g.inertia             = sym3x<F>{ x.x, x.y, x.z, y.y, y.z, z.z };
        g.target              = take_vec3<F>( v[0] );
        g.moved               = take_vec3<F>( v[1] );
        g.turned              = take_vec3<F>( v[2] );
        g.predicted           = take_quat<F>( q[0] );
        g.started             = take_quat<F>( q[1] );
        g.rotation            = take_quat<F>( q[2] );
        const wide_end<F> own = take_end<F>( bodies, v[3] );
        for( uint32 n = 0; n < g.count; ++n ) {
          wide_pair<F> &p = g.pairs[n];
          wide_taken<F> of;
          const body   *others[F::width];
          const vec3   *position[F::width];
          p.count  = 0;
          p.stored = 0;
          for( uint32 i = 0; i < F::width; ++i ) {
            pair_share mine = { 0, 0 }, theirs = { 0, 0 };
            fp64       step = 1, side = 0;
            others[i]    = &spares.still;
            position[i]  = &none;
            p.moved[i]   = &none;
            p.turned[i]  = &none;
            p.index[i]   = no_pair;
            of.normal[i] = &spares.up;
            of.points[i] = &spares.point;
            of.memory[i] = &spares.memory;
            of.count[i]  = 0;
            if( i < count && n < s.first_pair[g.index[i] + 1] - s.first_pair[g.index[i]] ) {
              const uint32     self  = g.index[i];
              const uint32     pair  = s.pair_index[s.first_pair[self] + n];
              const uint32     at    = from.contact[pair];
              const algo::edge e     = s.ends[pair];
              const uint32     other = e.a == self ? e.b : e.a;
              side                   = e.a == self ? 0 : 1;
              p.index[i]             = pair;
              p.moved[i]             = &st.moved[other];
              p.turned[i]            = &st.turned[other];
              others[i]              = &w.bodies[other];
              position[i]            = &st.position[other];
              of.normal[i]           = &w.contacts.manifolds[at].normal;
              of.points[i]           = points_of( w.contacts, from.points, at );
              of.memory[i]           = &from.memory[at];
              of.count[i]            = w.contacts.keys[at].count;
              mine                   = share_of( from, self, other, pair );
              theirs                 = share_of( from, other, self, pair );
              step                   = step_of( from, self, other );
              p.count                = of.count[i] > p.count ? of.count[i] : p.count;
              // both bodies have a copy when both are in lanes; A's is the one stored
              p.stored |= side == 0 || !in_lanes[other] ? 1u << i : 0;
            }
            set_lane( p.side, i, side );
            set_lane( of.calm_own, i, mine.calm );
            set_lane( of.calm_other, i, theirs.calm );
            set_lane( of.hit_own, i, mine.hit );
            set_lane( of.hit_other, i, theirs.hit );
            set_lane( of.per_step, i, 1 / ( step * step ) );
          }
          p.push = pushes;
          pushes += p.count;
          const wide_end<F> other = take_end<F>( others, position );
          const uint32      hits  = set_rows( p, of, own, other, from );
          for( uint32 i = 0; i < F::width; ++i ) {
            if( ( p.stored >> i & 1 ) != 0 ) {
              const bool bounces = bodies[i]->restitution > 0 || others[i]->restitution > 0;
              from.marks[p.index[i]] =
                uint8( ( hits >> i & 1 ) * mark_hit | ( bounces ? mark_bounces : 0 ) );
            }
          }
        }
      }

      // The bodies' poses back, after the last sweep.
      template <class F>
      inline void store_poses( const wide_body<F> &b, world &w, const avbd_start &st ) {
        for( uint32 i = 0; i < F::width; ++i ) {
          if( ( b.used >> i & 1 ) != 0 ) {
            body &to    = w.bodies[b.index[i]];
            to.position = st.position[b.index[i]] + st.moved[b.index[i]];
            to.rotation = quat(
              lane( b.rotation.x, i ), lane( b.rotation.y, i ), lane( b.rotation.z, i ),
              lane( b.rotation.w, i )
            );
          }
        }
      }

      // Stores the lanes of a pair that are its own to their contacts' memory, as store_contact
      // does one pair: to[i] is lane i's, null where it isn't stored.
      template <class F>
      inline void store_rows(
        const wide_body<F> &b, const wide_pair<F> &p, avbd_contact_memory *const *to,
        const uint32 *count
      ) {
        using mask = typename F::mask;
        const F            zero( 0.0 );
        const mask         is_b  = above( p.side, F( 0.5 ) );
        const F            sign  = pick( is_b, F( -1.0 ), F( 1.0 ) );
        const wide_move<F> m     = move_of( b, p );
        const F            along = dot( p.normal, m.moved );
        // where the lanes that aren't stored go
        avbd_contact_memory  nowhere;
        avbd_contact_memory *at[F::width];
        for( uint32 i = 0; i < F::width; ++i ) {
          at[i] = to[i] != nullptr ? to[i] : &nowhere;
        }
        for( uint32 k = 0; k < p.count; ++k ) {
          const wide_push<F> &q = p.push[k];
          const wide_line<F> &l = q.line;
          const F             gap =
            l.start + along + dot( q.turn_own, m.turned ) + dot( q.turn_other, m.other );
          // the whole push, with what the last iteration's stiffness carried
          const F push = higher( zero - mul_add( higher( l.own, l.other ), gap, l.lambda ), zero );
          fp64   *out[F::width];
          for( uint32 i = 0; i < F::width; ++i ) {
            out[i] = &( k < count[i] ? at[i] : &nowhere )->point[k].lambda_n;
          }
          give4( out, l.lambda, push, pick( is_b, l.other, l.own ), pick( is_b, l.own, l.other ) );
        }
        // how far it has slid, rolled and twisted (store_slip); the memory still has what it
        // started from
        const vec3 *had[2][F::width];
        F           twisted;
        nowhere.friction.slid = nowhere.friction.rolled = vec3( 0, 0, 0 );
        nowhere.friction.twisted                        = 0;
        for( uint32 i = 0; i < F::width; ++i ) {
          had[0][i] = &at[i]->friction.slid;
          had[1][i] = &at[i]->friction.rolled;
          set_lane( twisted, i, at[i]->friction.twisted );
        }
        const vec3x<F> slid = take_vec3<F>( had[0] ), rolled = take_vec3<F>( had[1] );
        const vec3x<F> turned = m.turned - m.other;
        const F        below( below_bound );
        F              drag[2], roll[2];
        for( int x = 0; x < 2; ++x ) {
          drag[x] = dot( p.tangent[x], slid ) * sign + dot( p.tangent[x], m.moved ) +
                    dot( p.slide_own[x], m.turned ) + dot( p.slide_other[x], m.other );
          roll[x] = dot( p.tangent[x], rolled ) * sign + dot( p.tangent[x], turned );
        }
        const F    f0 = p.drag[0].lambda, f1 = p.drag[1].lambda;
        const F    r0 = p.roll[0].lambda, r1 = p.roll[1].lambda;
        const mask sticks = both(
          above( p.bound_t, zero ), above( p.bound_t * below, root( mul_add( f0, f0, f1 * f1 ) ) )
        );
        const mask     grips = above( p.bound_r * below, root( mul_add( r0, r0, r1 * r1 ) ) );
        const mask     still = above( p.bound_w * below, size_of( p.twist.lambda ) );
        const vec3x<F> t0 = p.tangent[0] * sign, t1 = p.tangent[1] * sign;
        const F        twist = only( still, twisted + dot( p.normal, turned ) );
        const vec3x<F> vectors[4] =
          { mul_add( t0, f0, t1 * f1 ), mul_add( t0, r0, t1 * r1 ),
            only( sticks, mul_add( t0, drag[0], t1 * drag[1] ) ),
            only( grips, mul_add( t0, roll[0], t1 * roll[1] ) ) };
        vec3 *v[4][F::width];
        fp64 *out[2][F::width];
        for( uint32 i = 0; i < F::width; ++i ) {
          avbd_friction_memory &f = at[i]->friction;
          v[0][i]                 = &f.lambda_t;
          v[1][i]                 = &f.lambda_r;
          v[2][i]                 = &f.slid;
          v[3][i]                 = &f.rolled;
          out[0][i]               = &f.penalty[0][0];
          out[1][i]               = &f.rolling_penalty[0][0];
          const bool b_own        = lane( p.side, i ) > 0.5;
          f.lambda_w              = lane( p.twist.lambda, i );
          f.twisted               = lane( twist, i );
          f.penalty[1][1]         = lane( b_own ? p.drag[1].own : p.drag[1].other, i );
          f.penalty[1][2]         = lane( b_own ? p.twist.own : p.twist.other, i );
        }
        for( int k = 0; k < 4; ++k ) {
          give_vec3( v[k], vectors[k] );
        }
        give4(
          out[0], pick( is_b, p.drag[0].other, p.drag[0].own ),
          pick( is_b, p.drag[1].other, p.drag[1].own ), pick( is_b, p.twist.other, p.twist.own ),
          pick( is_b, p.drag[0].own, p.drag[0].other )
        );
        give4(
          out[1], pick( is_b, p.roll[0].other, p.roll[0].own ),
          pick( is_b, p.roll[1].other, p.roll[1].own ),
          pick( is_b, p.roll[0].own, p.roll[0].other ), pick( is_b, p.roll[1].own, p.roll[1].other )
        );
      }

      // Makes room for the groups' pairs and their points, each group's own, so that threads can
      // fill them on their own. points: per pair, how many it has.
      template <class F>
      inline void plan_groups(
        wide_sweep<F> &sweep, const step_rows &s, const uint8 *points, mem::arena_ref scratch
      ) {
        usize pairs = 0, pushes = 0;
        for( uint32 g = 0; g < sweep.group_count; ++g ) {
          wide_plan &p = sweep.plans[g];
          p.count      = 0;
          p.pair       = pairs;
          p.push       = pushes;
          for( uint32 i = 0; i < p.bodies; ++i ) {
            const uint32 at    = p.ranks[i].body;
            const uint32 count = s.first_pair[at + 1] - s.first_pair[at];
            p.count            = count > p.count ? count : p.count;
          }
          for( uint32 n = 0; n < p.count; ++n ) {
            uint32 most = 0;
            for( uint32 i = 0; i < p.bodies; ++i ) {
              const uint32 at = s.first_pair[p.ranks[i].body] + n;
              if( at < s.first_pair[p.ranks[i].body + 1] ) {
                const uint32 count = points[s.pair_index[at]];
                most               = count > most ? count : most;
              }
            }
            pushes += most;
          }
          pairs += p.count;
        }
        sweep.pairs  = scratch.push_array<wide_pair<F>>( pairs );
        sweep.pushes = scratch.push_array<wide_push<F>>( pushes );
      }

      template <class F>
      inline void fill_groups(
        const wide_sweep<F> &sweep, uint32 from, uint32 to, const row_source &source,
        const step_rows &s
      ) {
        for( uint32 g = from; g < to; ++g ) {
          const wide_plan &p = sweep.plans[g];
          fill_group(
            sweep.groups[g], p, sweep.pairs + p.pair, sweep.pushes + p.push, source, s,
            sweep.in_lanes
          );
        }
      }

      // Splits the swept bodies, `order` sorted by `key` (on_static, then the colour), into groups
      // and singles, run by run of one key. A body goes in lanes when its colour is its own: the
      // last one is shared by all that found none free. Bodies on joints go one at a time;
      // first_joint, null without joints, is where each one's begin in a list. fill_groups does the
      // rest. points: per pair, how many it has.
      template <class F>
      inline wide_sweep<F> make_wide_sweep(
        const world &w, const step_rows &s, const uint8 *points, col::slice<const uint32> order,
        const uint32 *key, const uint32 *colour, const uint32 *first_joint, mem::arena_ref scratch
      ) {
        const uint32  count = uint32( order.count );
        wide_sweep<F> out;
        out.runs           = scratch.push_array<wide_run>( count + 1 );
        out.run_count      = 0;
        out.single         = scratch.push_array<uint32>( count + 1 );
        out.in_lanes       = scratch.push_array_zeroed<uint8>( w.body_count );
        out.group_count    = 0;
        wide_rank *ranks   = scratch.push_array<wide_rank>( count + 1 );
        uint32    *from    = scratch.push_array<uint32>( count + 2 );
        uint32     singles = 0, ranked = 0;
        for( uint32 q = 0; q < count; ) {
          const uint32 k   = key[order.data[q]];
          const uint32 at  = out.run_count++;
          wide_run    &run = out.runs[at];
          run.single       = singles;
          from[at]         = ranked;
          for( ; q < count && key[order.data[q]] == k; ++q ) {
            const uint32 i      = order.data[q];
            const bool   joined = first_joint != nullptr && first_joint[i] < first_joint[i + 1];
            if( joined || colour[i] >= last_colour ) {
              out.single[singles++] = i;
              continue;
            }
            const uint32 pairs = s.first_pair[i + 1] - s.first_pair[i];
            out.in_lanes[i]    = 1;
            ranks[ranked++]    = wide_rank{ i, pairs < 0xffffu ? 0xffffu - pairs : 0 };
          }
          run.single_end = singles;
          algo::radix_sort( ranks + from[at], ranked - from[at], by_wide_rank{}, scratch );
          run.group = out.group_count;
          out.group_count += ( ranked - from[at] + F::width - 1 ) / F::width;
          run.group_end = out.group_count;
        }
        from[out.run_count] = ranked;
        out.groups          = scratch.push_array<wide_body<F>>( out.group_count );
        out.plans           = scratch.push_array<wide_plan>( out.group_count );
        for( uint32 r = 0; r < out.run_count; ++r ) {
          for( uint32 g = out.runs[r].group; g < out.runs[r].group_end; ++g ) {
            const uint32 at     = from[r] + ( g - out.runs[r].group ) * F::width;
            const uint32 left   = from[r + 1] - at;
            out.plans[g].ranks  = ranks + at;
            out.plans[g].bodies = left < F::width ? left : F::width;
          }
        }
        plan_groups( out, s, points, scratch );
        return out;
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
