#pragma once
#include "wide.h"
// AVBD's bodies in lanes (solver plan, step 5's look at SIMD): bodies of one colour share no row,
// so several are solved at once, one per lane, each with its own sum, 6 x 6 system and move. Only
// bodies that touch pairs and nothing else; those on joints go one at a time (avbd.h). The
// arithmetic is avbd.h's and so is the order, so the results differ only by rounding.
//
// Every pair is held once per moving body it touches, as that body sees it: its own side and the
// other. Each copy updates its own multipliers and stiffnesses, which costs the update twice but
// needs no lookup of where the other copy went. The sweep then runs straight through memory.
//
// Included by avbd.h, after its records.

namespace solver {
  // avbd_line, per side of the body: its own and the other one's.
  template <class F> struct wide_line {
    F start, lambda; // start: what alpha keeps of the value at the step's start
    F own, other;    // the stiffnesses
    F ramp_own, ramp_other, most_own, most_other;
  };

  template <class F> struct wide_push {
    vec3x<F>     turn_own, turn_other;
    wide_line<F> line;
    F            last, lever;
  };

  // avbd_contact, seen from the body in each lane. The normal and the tangents point towards it.
  template <class F> struct wide_pair {
    const vec3   *moved[F::width], *turned[F::width]; // the other body's, in avbd_start
    avbd_contact *store[F::width];                    // where the lane is stored back, or null
    uint32        count;                              // the most points of its pairs
    wide_push<F> *push;
    vec3x<F>      normal, tangent[2];
    vec3x<F>      slide_own[2], slide_other[2];
    wide_line<F>  drag[2], twist, roll[2];
    F             friction, bound_t, bound_w, bound_r;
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
  };

  // The bodies of one colour that are swept together: the groups, then the others in order.
  struct wide_run {
    uint32 group, group_end;
    uint32 single, single_end;
  };

  template <class F> struct wide_groups {
    wide_body<F> *items;
    uint32        count;
  };

  struct wide_sweep {
    uint32             lanes; // 0: every body is a single
    wide_run          *runs;
    uint32             run_count;
    uint32            *single;   // the bodies one at a time
    uint8             *in_lanes; // per body
    wide_groups<f64x4> four;
#if defined( VECMATH_HAS_AVX512 )
    wide_groups<f64x8> eight;
#endif
  };

  // What a sweep reads and marks for stopping early.
  struct wide_stop {
    bool          enabled;
    fp64          at;
    const uint32 *group;
    const uint8  *done;
    uint8        *stirred;
  };

  // ---- The stiffnesses ----

  // set_line_stiffness with stiffness_of for all of a pair's lines, four at a time: one pair's
  // lines in lanes, not several pairs. For the derived parameters and a share per side (per_side 2
  // and up, but not 4, which has a share per point).
  inline void set_pair_stiffness(
    avbd_contact &c, const body &ba, const body &bb, const avbd_options &o, fp64 h,
    const row_share &share
  ) {
    using F = f64x4;
    avbd_line  *line[manifold_point_room + 8];
    const vec3 *turn[2][manifold_point_room + 8];
    fp64        moves[manifold_point_room + 8], begin[manifold_point_room + 8],
      ramp[manifold_point_room + 8];
    uint32 count = 0;
    for( uint32 k = 0; k < c.count; ++k, ++count ) {
      line[count]    = &c.push[k];
      turn[0][count] = &c.turn[k][0];
      turn[1][count] = &c.turn[k][1];
      moves[count]   = 1;
      begin[count]   = o.normal_start;
      ramp[count]    = o.beta_scale;
    }
    for( int k = 0; k < 2; ++k, ++count ) {
      line[count]    = &c.drag[k];
      turn[0][count] = &c.slide[k][0];
      turn[1][count] = &c.slide[k][1];
      moves[count]   = 1;
      begin[count]   = o.start_scale;
      ramp[count]    = o.beta_scale * o.friction_ramp;
    }
    for( int k = 0; k < 3; ++k, ++count ) {
      line[count]    = k == 0 ? &c.twist : &c.roll[k - 1];
      turn[0][count] = k == 0 ? &c.normal : &c.tangent[k - 1];
      turn[1][count] = turn[0][count];
      moves[count]   = 0;
      begin[count]   = o.start_scale;
      ramp[count]    = o.beta_scale * ( k == 0 ? o.friction_ramp : 1 );
    }
    const body *bodies[2] = { &ba, &bb };
    const F     zero( 0.0 );
    for( uint32 from = 0; from < count; from += 4 ) {
      avbd_line   spare;
      F           s[2], cap[2], ll, low, up;
      vec3x<F>    ja[2];
      fp64       *at[2][4];
      const vec3 *turns[2][4];
      for( uint32 i = 0; i < 4; ++i ) {
        const uint32 k = std::min( from + i, count - 1 );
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
        const F k =
          mul_add( F( bodies[side]->inverse_mass ), ll, dot( ja[side], mul( inertia, ja[side] ) ) );
        const F::mask moving = above( k, zero );
        const F       soft   = only( moving, F( 1 / ( h * h ) ) / pick( moving, k, F( 1.0 ) ) );
        s[side]              = soft * F( share.start[side] );
        cap[side]            = soft * F( share.cap[side] );
      }
      F c0, lambda, k[2], ramps[2], caps[2];
      take4( at[0], c0, lambda, k[0], k[1] );
      for( int side = 0; side < 2; ++side ) {
        // a side that can't move takes the other's
        const F soft = pick( above( s[side], zero ), s[side], s[1 - side] );
        const F most = pick( above( cap[side], zero ), cap[side], cap[1 - side] );
        ramps[side]  = up * soft;
        caps[side]   = most * F( o.max_scale );
        k[side]      = lower( higher( k[side], soft * low ), caps[side] );
      }
      give4( at[0], c0, lambda, k[0], k[1] );
      give4( at[1], ramps[0], ramps[1], caps[0], caps[1] );
    }
  }

  // ---- Rotations ----

  // rotation_delta and rotation_step (over 1) in lanes; a lane that turns too far for the series
  // takes the exact form by itself.
  template <class F>
  STYX_FORCE_INLINE vec3x<F> rotation_delta( const quatx<F> &r, const quatx<F> &r0, bool exact ) {
    const F        zero( 0.0 );
    const vec3x<F> rv = { r.x, r.y, r.z }, sv = { r0.x, r0.y, r0.z };
    // the vector part of r conj( r0 )
    const vec3x<F>         v    = mul_take( sv, r.w, rv * r0.w ) - cross( rv, sv );
    const F                w    = mul_add( r.w, r0.w, dot( rv, sv ) );
    const typename F::mask back = above( zero, w );
    const F                q    = dot( v, v );
    F                      by   = F( 2.0 );
    if( exact ) {
      by = mul_add( q, F( 35.0 / 576 ), F( 5.0 / 56 ) );
      by = mul_add( q, by, F( 3.0 / 20 ) );
      by = mul_add( q, by, F( 1.0 / 3 ) );
      by = mul_add( q, by, F( 2.0 ) );
    }
    by             = pick( back, zero - by, by );
    vec3x<F> out   = v * by;
    uint32   large = exact ? bits_of( above( q, F( 0.02 * 0.02 ) ) ) : 0;
    for( uint32 i = 0; large != 0; ++i, large >>= 1 ) {
      if( ( large & 1 ) != 0 ) {
        const vec3 one = rotation_delta(
          quat( lane( r.x, i ), lane( r.y, i ), lane( r.z, i ), lane( r.w, i ) ),
          quat( lane( r0.x, i ), lane( r0.y, i ), lane( r0.z, i ), lane( r0.w, i ) ), true
        );
        set_lane( out.x, i, one.x );
        set_lane( out.y, i, one.y );
        set_lane( out.z, i, one.z );
      }
    }
    return out;
  }

  template <class F>
  STYX_FORCE_INLINE quatx<F> rotation_step( const quatx<F> &q, const vec3x<F> &w, bool exact ) {
    const F one( 1.0 ), half( 0.5 );
    const F a2   = dot( w, w );
    F       sine = half, cosine = one;
    if( exact ) {
      const F x = F( 0.25 ) * a2;
      sine      = mul_take( x, F( 1.0 / 5040 ), F( 1.0 / 120 ) );
      sine      = mul_take( x, sine, F( 1.0 / 6 ) );
      sine      = half * mul_take( x, sine, one );
      cosine    = mul_take( x, F( 1.0 / 720 ), F( 1.0 / 24 ) );
      cosine    = mul_take( x, cosine, half );
      cosine    = mul_take( x, cosine, one );
    }
    const vec3x<F> tv = w * sine, qv = { q.x, q.y, q.z };
    const vec3x<F> v = mul_add( qv, cosine, tv * q.w ) + cross( tv, qv );
    const F  s  = mul_take( tv.x, q.x, mul_take( tv.y, q.y, mul_take( tv.z, q.z, cosine * q.w ) ) );
    const F  by = one / root( mul_add( s, s, dot( v, v ) ) );
    quatx<F> out   = { v.x * by, v.y * by, v.z * by, s * by };
    uint32   large = exact ? bits_of( above( a2, F( 0.04 * 0.04 ) ) ) : 0;
    for( uint32 i = 0; large != 0; ++i, large >>= 1 ) {
      if( ( large & 1 ) != 0 ) {
        const quat single = rotation_step(
          quat( lane( q.x, i ), lane( q.y, i ), lane( q.z, i ), lane( q.w, i ) ),
          vec3( lane( w.x, i ), lane( w.y, i ), lane( w.z, i ) ), 1, true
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
    return wide_move<F>{ b.moved - take_vec3<F>( p.moved ), b.turned, take_vec3<F>( p.turned ) };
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

  template <class F> STYX_FORCE_INLINE wide_sum<F> sum_of( const wide_body<F> &b, bool exact ) {
    const F        zero( 0.0 );
    const vec3x<F> none = { zero, zero, zero };
    wide_sum<F>    sum;
    sum.ll    = sym3x<F>{ b.mass, zero, zero, b.mass, zero, b.mass };
    sum.al[0] = sum.al[1] = sum.al[2] = none;
    sum.aa                            = b.inertia;
    sum.push                          = ( b.moved - b.target ) * b.mass;
    sum.twist = mul( b.inertia, rotation_delta( b.rotation, b.predicted, exact ) );
    for( uint32 i = 0; i < b.count; ++i ) {
      const wide_pair<F> &p     = b.pairs[i];
      const wide_move<F>  m     = move_of( b, p );
      const F             along = dot( p.normal, m.moved );
      F                   k_all = zero, f_all = zero;
      vec3x<F>            lever = none;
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
        continue;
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

  // One Newton step for each body of the groups from `from` to `to`.
  template <class F>
  inline void sweep_groups(
    wide_groups<F> &groups, uint32 from, uint32 to, const wide_stop &stop, bool exact,
    avbd_body_memory *memory
  ) {
    for( uint32 g = from; g < to; ++g ) {
      wide_body<F> &b      = groups.items[g];
      const uint32  active = active_of( b, stop.done );
      if( active == 0 ) {
        continue;
      }
      wide_step<F> dx = solve6( sum_of( b, exact ) );
      if( active != ( 1u << F::width ) - 1 ) {
        const typename F::mask on = mask_of<F>( active );
        dx.move = vec3x<F>{ only( on, dx.move.x ), only( on, dx.move.y ), only( on, dx.move.z ) };
        dx.turn = vec3x<F>{ only( on, dx.turn.x ), only( on, dx.turn.y ), only( on, dx.turn.z ) };
      }
      const F zero( 0.0 );
      b.moved    = b.moved - dx.move;
      b.rotation = rotation_step(
        b.rotation, vec3x<F>{ zero - dx.turn.x, zero - dx.turn.y, zero - dx.turn.z }, exact
      );
      b.turned = rotation_delta( b.rotation, b.started, exact );
      give_vec3( b.moved_at, b.moved );
      give_vec3( b.turned_at, b.turned );
      const F reach =
        mul_add( root( dot( dx.turn, dx.turn ) ), b.bound, root( dot( dx.move, dx.move ) ) );
      const uint32 still = stop.enabled ? bits_of( above( F( stop.at ), reach ) ) : ~0u;
      for( uint32 i = 0; i < F::width; ++i ) {
        if( ( active >> i & 1 ) != 0 ) {
          ++memory[b.index[i]].solves;
          ++memory[b.index[i]].taken;
          if( ( still >> i & 1 ) == 0 ) {
            stop.stirred[stop.group[b.index[i]]] = 1;
          }
        }
      }
    }
  }

  // ---- The dual pass ----

  template <class F>
  STYX_FORCE_INLINE void grow( wide_line<F> &l, const F &c, const typename F::mask &on ) {
    const F by = only( on, size_of( c ) );
    l.own      = lower( mul_add( l.ramp_own, by, l.own ), l.most_own );
    l.other    = lower( mul_add( l.ramp_other, by, l.other ), l.most_other );
  }

  template <class F>
  STYX_FORCE_INLINE void update_pair(
    wide_line<F> *l, const F *c, const F &bound, const typename F::mask &on
  ) {
    const F                f0    = mul_add( lower( l[0].own, l[0].other ), c[0], l[0].lambda );
    const F                f1    = mul_add( lower( l[1].own, l[1].other ), c[1], l[1].lambda );
    const wide_share<F>    held  = held_share( f0, f1, bound );
    const typename F::mask holds = only_not( on, held.past );
    grow( l[0], c[0], holds );
    grow( l[1], c[1], holds );
    l[0].lambda = pick( on, f0 * held.share, l[0].lambda );
    l[1].lambda = pick( on, f1 * held.share, l[1].lambda );
  }

  // update_contact for every pair of every group with a body that isn't done.
  template <class F>
  inline void update_groups( wide_groups<F> &groups, const uint8 *done, const avbd_options &o ) {
    const F zero( 0.0 ), reach( o.rolling_reach ), rolling_share( o.rolling );
    for( uint32 g = 0; g < groups.count; ++g ) {
      wide_body<F> &b      = groups.items[g];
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
          grow( q.line, gap, both( on, pushes ) );
          q.line.lambda = pick( on, lambda, q.line.lambda );
          const F push  = only( pushes, higher( zero - lambda, q.last ) );
          total         = total + push;
          twist         = mul_add( push, q.lever, twist );
          rolling       = mul_add( push, lower( q.lever, reach ), rolling );
        }
        p.bound_t                    = pick( on, p.friction * total, p.bound_t );
        p.bound_w                    = pick( on, p.friction * twist, p.bound_w );
        p.bound_r                    = pick( on, rolling_share * p.friction * rolling, p.bound_r );
        const typename F::mask grips = either( above( p.bound_t, zero ), above( p.bound_w, zero ) );
        const typename F::mask grown = both( on, grips );
        const vec3x<F>         turned = m.turned - m.other;
        F                      v[2], r[2];
        for( int x = 0; x < 2; ++x ) {
          v[x] = p.drag[x].start + dot( p.tangent[x], m.moved ) + dot( p.slide_own[x], m.turned ) +
                 dot( p.slide_other[x], m.other );
          r[x] = p.roll[x].start + dot( p.tangent[x], turned );
        }
        update_pair( p.drag, v, p.bound_t, grown );
        update_pair( p.roll, r, p.bound_r, grown );
        const F w = p.twist.start + dot( p.normal, turned );
        const F f = mul_add( lower( p.twist.own, p.twist.other ), w, p.twist.lambda );
        grow( p.twist, w, both( grown, above( p.bound_w, size_of( f ) ) ) );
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

  // The lines as the bodies see them: side is set where the body is the pair's B. keep is the share
  // of a value below 0 that alpha leaves, above its share of one above 0.
  template <class F>
  STYX_FORCE_INLINE wide_line<F> take_line(
    const avbd_line *const *l, const typename F::mask &side, fp64 below, fp64 over
  ) {
    // avbd_line is two vectors of four: c0, lambda and the stiffnesses; the ramps and the caps
    const fp64 *at[2][F::width];
    for( uint32 i = 0; i < F::width; ++i ) {
      at[0][i] = &l[i]->c0;
      at[1][i] = l[i]->ramp;
    }
    F c0, lambda, k[2], ramp[2], most[2];
    take4( at[0], c0, lambda, k[0], k[1] );
    take4( at[1], ramp[0], ramp[1], most[0], most[1] );
    return wide_line<F>{
      c0 * pick( above( c0, F( 0.0 ) ), F( over ), F( below ) ),
      lambda,
      pick( side, k[1], k[0] ),
      pick( side, k[0], k[1] ),
      pick( side, ramp[1], ramp[0] ),
      pick( side, ramp[0], ramp[1] ),
      pick( side, most[1], most[0] ),
      pick( side, most[0], most[1] )
    };
  }

  static_assert( sizeof( avbd_line ) == 8 * sizeof( fp64 ), "take_line reads it as eight" );

  // The order of a colour's bodies: those with as many pairs together, so their groups have few
  // empty lanes.
  struct wide_rank {
    uint32 body, key;
  };
  struct by_wide_rank {
    uint32 key( const wide_rank &r ) const { return r.key; }
  };

  template <class F>
  inline void fill_group(
    wide_body<F> &g, const wide_rank *ranks, uint32 count, const world &w, const avbd_start &st,
    const step_rows &s, const uint8 *in_lanes, const avbd_options &o, mem::arena_ref scratch
  ) {
    static const avbd_contact nothing = {};
    static const vec3         none( 0, 0, 0 );
    const row_alphas          alpha = alphas_of( o, false );
    alignas( 64 ) vec3        target[F::width];
    const vec3               *v[3][F::width];
    const quat               *q[3][F::width];
    static const quat         level = quat::identity();
    static const mat3         unit  = mat3( 1.0 );
    vec3                     *spare = scratch.push_array<vec3>( 2 ); // what empty lanes write
    const vec3               *rows[3][F::width];
    F                         weight;
    g.count = 0;
    g.used  = ( 1u << count ) - 1;
    for( uint32 i = 0; i < F::width; ++i ) {
      const bool   some = i < count;
      const uint32 at   = some ? ranks[i].body : 0;
      const mat3  &m    = some ? s.inertia[at] : unit;
      g.index[i]        = at;
      g.moved_at[i]     = some ? &st.moved[at] : &spare[0];
      g.turned_at[i]    = some ? &st.turned[at] : &spare[1];
      target[i]         = some ? s.inertial[at] - st.position[at] : none;
      v[0][i]           = &target[i];
      v[1][i]           = some ? &st.moved[at] : &none;
      v[2][i]           = some ? &st.turned[at] : &none;
      q[0][i]           = some ? &s.turn[at] : &level;
      q[1][i]           = some ? &st.rotation[at] : &level;
      q[2][i]           = some ? &w.bodies[at].rotation : &level;
      for( int k = 0; k < 3; ++k ) {
        rows[k][i] = reinterpret_cast<const vec3 *>( &m ) + k;
      }
      set_lane( weight, i, some ? s.weight[at] : 1 );
      set_lane( g.mass, i, some ? s.weight[at] / w.bodies[at].inverse_mass : 1 );
      set_lane( g.bound, i, some ? w.bodies[at].bound : 0 );
      if( some ) {
        g.count = std::max( g.count, s.first_pair[at + 1] - s.first_pair[at] );
      }
    }
    const vec3x<F> x = take_vec3<F>( rows[0] ) * weight, y = take_vec3<F>( rows[1] ) * weight;
    const vec3x<F> z = take_vec3<F>( rows[2] ) * weight;
    g.inertia        = sym3x<F>{ x.x, x.y, x.z, y.y, y.z, z.z };
    g.target         = take_vec3<F>( v[0] );
    g.moved          = take_vec3<F>( v[1] );
    g.turned         = take_vec3<F>( v[2] );
    g.predicted      = take_quat<F>( q[0] );
    g.started        = take_quat<F>( q[1] );
    g.rotation       = take_quat<F>( q[2] );
    g.pairs          = scratch.push_array<wide_pair<F>>( g.count );
    for( uint32 n = 0; n < g.count; ++n ) {
      wide_pair<F>       &p = g.pairs[n];
      const avbd_contact *c[F::width];
      int                 side[F::width];
      F                   sides;
      p.count = 0;
      for( uint32 i = 0; i < F::width; ++i ) {
        c[i]        = &nothing;
        side[i]     = 0;
        p.moved[i]  = &none;
        p.turned[i] = &none;
        p.store[i]  = nullptr;
        if( i < count && n < s.first_pair[g.index[i] + 1] - s.first_pair[g.index[i]] ) {
          avbd_contact &from = s.pairs[s.pair_index[s.first_pair[g.index[i]] + n]];
          side[i]            = from.a == g.index[i] ? 0 : 1;
          const uint32 other = side[i] == 0 ? from.b : from.a;
          c[i]               = &from;
          p.moved[i]         = &st.moved[other];
          p.turned[i]        = &st.turned[other];
          p.count            = std::max( p.count, from.count );
          // both bodies have a copy when both are in lanes; A's is the one stored
          p.store[i] = side[i] == 0 || !in_lanes[other] ? &from : nullptr;
        }
        set_lane( sides, i, side[i] );
        set_lane( p.friction, i, c[i]->friction );
        set_lane( p.bound_t, i, c[i]->bound_t );
        set_lane( p.bound_w, i, c[i]->bound_w );
        set_lane( p.bound_r, i, c[i]->bound_r );
      }
      p.side                      = sides;
      const typename F::mask is_b = above( sides, F( 0.5 ) );
      const F                sign = pick( is_b, F( -1.0 ), F( 1.0 ) );
      const vec3            *own[3][F::width], *other[2][F::width];
      const avbd_line       *l[5][F::width];
      for( uint32 i = 0; i < F::width; ++i ) {
        own[0][i] = &c[i]->normal;
        own[1][i] = &c[i]->tangent[0];
        own[2][i] = &c[i]->tangent[1];
        l[0][i]   = &c[i]->drag[0];
        l[1][i]   = &c[i]->drag[1];
        l[2][i]   = &c[i]->twist;
        l[3][i]   = &c[i]->roll[0];
        l[4][i]   = &c[i]->roll[1];
      }
      p.normal     = take_vec3<F>( own[0] ) * sign;
      p.tangent[0] = take_vec3<F>( own[1] ) * sign;
      p.tangent[1] = take_vec3<F>( own[2] ) * sign;
      for( uint32 i = 0; i < F::width; ++i ) {
        own[0][i]   = &c[i]->slide[0][side[i]];
        own[1][i]   = &c[i]->slide[1][side[i]];
        other[0][i] = &c[i]->slide[0][1 - side[i]];
        other[1][i] = &c[i]->slide[1][1 - side[i]];
      }
      const fp64 slid = 1 - alpha.friction;
      for( int k = 0; k < 2; ++k ) {
        p.slide_own[k]   = take_vec3<F>( own[k] );
        p.slide_other[k] = take_vec3<F>( other[k] );
        p.drag[k]        = take_line<F>( l[k], is_b, slid, slid );
        p.roll[k]        = take_line<F>( l[3 + k], is_b, slid, slid );
      }
      p.twist = take_line<F>( l[2], is_b, slid, slid );
      p.push  = scratch.push_array<wide_push<F>>( p.count );
      for( uint32 k = 0; k < p.count; ++k ) {
        wide_push<F> &to = p.push[k];
        for( uint32 i = 0; i < F::width; ++i ) {
          // past a pair's own points, a point of `nothing`
          const avbd_contact &from = k < c[i]->count ? *c[i] : nothing;
          own[0][i]                = &from.turn[k][side[i]];
          other[0][i]              = &from.turn[k][1 - side[i]];
          l[0][i]                  = &from.push[k];
          set_lane( to.last, i, from.last[k] );
          set_lane( to.lever, i, from.lever[k] );
        }
        to.turn_own   = take_vec3<F>( own[0] );
        to.turn_other = take_vec3<F>( other[0] );
        to.line       = take_line<F>( l[0], is_b, 1 - alpha.contact, 1 );
      }
    }
  }

  template <class F>
  STYX_FORCE_INLINE void give_line(
    avbd_line *const *l, const wide_line<F> &from, const typename F::mask &side
  ) {
    alignas( 64 ) fp64 out[F::width][4];
    fp64              *at[F::width];
    for( uint32 i = 0; i < F::width; ++i ) {
      at[i] = out[i];
    }
    give4(
      at, from.lambda, pick( side, from.other, from.own ), pick( side, from.own, from.other ),
      F( 0.0 )
    );
    for( uint32 i = 0; i < F::width; ++i ) {
      if( l[i] != nullptr ) {
        l[i]->lambda     = out[i][0];
        l[i]->penalty[0] = out[i][1];
        l[i]->penalty[1] = out[i][2];
      }
    }
  }

  // The bodies' poses and the pairs' multipliers, stiffnesses and bounds back, after the last
  // sweep.
  template <class F>
  inline void store_groups( const wide_groups<F> &groups, world &w, const avbd_start &st ) {
    for( uint32 g = 0; g < groups.count; ++g ) {
      const wide_body<F> &b = groups.items[g];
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
      for( uint32 n = 0; n < b.count; ++n ) {
        const wide_pair<F>    &p    = b.pairs[n];
        const typename F::mask is_b = above( p.side, F( 0.5 ) );
        const wide_line<F> *from[5] = { &p.drag[0], &p.drag[1], &p.twist, &p.roll[0], &p.roll[1] };
        avbd_line          *l[5][F::width];
        for( uint32 i = 0; i < F::width; ++i ) {
          avbd_contact *c = p.store[i];
          l[0][i]         = c != nullptr ? &c->drag[0] : nullptr;
          l[1][i]         = c != nullptr ? &c->drag[1] : nullptr;
          l[2][i]         = c != nullptr ? &c->twist : nullptr;
          l[3][i]         = c != nullptr ? &c->roll[0] : nullptr;
          l[4][i]         = c != nullptr ? &c->roll[1] : nullptr;
          if( c != nullptr ) {
            c->bound_t = lane( p.bound_t, i );
            c->bound_w = lane( p.bound_w, i );
            c->bound_r = lane( p.bound_r, i );
          }
        }
        for( int k = 0; k < 5; ++k ) {
          give_line( l[k], *from[k], is_b );
        }
        for( uint32 k = 0; k < p.count; ++k ) {
          for( uint32 i = 0; i < F::width; ++i ) {
            avbd_contact *c = p.store[i];
            l[0][i]         = c != nullptr && k < c->count ? &c->push[k] : nullptr;
          }
          give_line( l[0], p.push[k].line, is_b );
        }
      }
    }
  }

  template <class F>
  inline wide_groups<F> make_groups(
    const wide_rank *ranks, wide_run *runs, const uint32 *rank_from, uint32 run_count,
    const world &w, const avbd_start &st, const step_rows &s, const uint8 *in_lanes,
    const avbd_options &o, mem::arena_ref scratch
  ) {
    wide_groups<F> out;
    out.count = 0;
    for( uint32 r = 0; r < run_count; ++r ) {
      runs[r].group = out.count;
      out.count += ( rank_from[r + 1] - rank_from[r] + F::width - 1 ) / F::width;
      runs[r].group_end = out.count;
    }
    out.items = scratch.push_array<wide_body<F>>( out.count + 1 );
    for( uint32 r = 0; r < run_count; ++r ) {
      for( uint32 g = runs[r].group; g < runs[r].group_end; ++g ) {
        const uint32 at = rank_from[r] + ( g - runs[r].group ) * F::width;
        fill_group(
          out.items[g], ranks + at, std::min( rank_from[r + 1] - at, F::width ), w, st, s, in_lanes,
          o, scratch
        );
      }
    }
    return out;
  }

  // Splits the swept bodies, `order` sorted by `key` (on_static, then the colour), into groups and
  // singles, run by run of one key. A body goes in lanes when nothing but pairs touches it and
  // its colour is its own: the last one is shared by all that found none free.
  inline wide_sweep make_wide_sweep(
    const world &w, const avbd_start &st, const step_rows &s, const uint32 *order, uint32 count,
    const uint32 *key, const uint32 *colour, const avbd_options &o, mem::arena_ref scratch
  ) {
    wide_sweep out;
    out.lanes = o.friction_per_manifold && !o.post_stabilise ? std::min( o.lanes, most_lanes ) : 0;
    if( out.lanes != 8 ) {
      out.lanes = out.lanes >= 4 ? 4 : 0;
    }
    out.runs           = scratch.push_array<wide_run>( count + 1 );
    out.run_count      = 0;
    out.single         = scratch.push_array<uint32>( count + 1 );
    out.in_lanes       = scratch.push_array<uint8>( w.count );
    wide_rank *ranks   = scratch.push_array<wide_rank>( count + 1 );
    uint32    *from    = scratch.push_array<uint32>( count + 2 );
    uint32     singles = 0, ranked = 0;
    for( uint32 i = 0; i < w.count; ++i ) {
      out.in_lanes[i] = 0;
    }
    for( uint32 q = 0; q < count; ) {
      const uint32 k   = key[order[q]];
      wide_run    &run = out.runs[out.run_count];
      run.group = run.group_end = 0;
      run.single                = singles;
      from[out.run_count++]     = ranked;
      for( ; q < count && key[order[q]] == k; ++q ) {
        const uint32 i = order[q];
        if( out.lanes == 0 || s.first[i + 1] > s.first[i] || colour[i] >= 63 ) {
          out.single[singles++] = i;
          continue;
        }
        const uint32 pairs = s.first_pair[i + 1] - s.first_pair[i];
        out.in_lanes[i]    = 1;
        ranks[ranked++]    = wide_rank{ i, 0xffffu - std::min( pairs, 0xffffu ) };
      }
      run.single_end = singles;
      algo::radix_sort(
        ranks + from[out.run_count - 1], ranked - from[out.run_count - 1], by_wide_rank{}, scratch
      );
    }
    from[out.run_count] = ranked;
    out.four            = wide_groups<f64x4>{ nullptr, 0 };
#if defined( VECMATH_HAS_AVX512 )
    out.eight = wide_groups<f64x8>{ nullptr, 0 };
    if( out.lanes == 8 ) {
      out.eight = make_groups<f64x8>(
        ranks, out.runs, from, out.run_count, w, st, s, out.in_lanes, o, scratch
      );
    }
#endif
    if( out.lanes == 4 ) {
      out.four = make_groups<f64x4>(
        ranks, out.runs, from, out.run_count, w, st, s, out.in_lanes, o, scratch
      );
    }
    return out;
  }

  inline void sweep_run(
    wide_sweep &s, const wide_run &run, const wide_stop &stop, const avbd_options &o,
    avbd_body_memory *memory
  ) {
#if defined( VECMATH_HAS_AVX512 )
    if( s.lanes == 8 ) {
      sweep_groups( s.eight, run.group, run.group_end, stop, o.exact_rotation, memory );
    }
#endif
    if( s.lanes == 4 ) {
      sweep_groups( s.four, run.group, run.group_end, stop, o.exact_rotation, memory );
    }
  }

  inline void update_wide( wide_sweep &s, const uint8 *done, const avbd_options &o ) {
#if defined( VECMATH_HAS_AVX512 )
    update_groups( s.eight, done, o );
#endif
    update_groups( s.four, done, o );
  }

  inline void store_wide( const wide_sweep &s, world &w, const avbd_start &st ) {
#if defined( VECMATH_HAS_AVX512 )
    store_groups( s.eight, w, st );
#endif
    store_groups( s.four, w, st );
  }
} // namespace solver
