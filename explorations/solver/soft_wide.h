#pragma once
#include "joints.h"
#include "wide.h"
// The soft step's contacts in lanes (solver plan, step 5's look at SIMD): several pairs solved at
// once, one per lane, as Box2D v3 and Box3D do. Pairs in one group may not share a moving body, so
// the pairs are coloured first and each colour is cut into groups. The arithmetic is soft_step.h's,
// line for line; what differs is the order the pairs are solved in.
//
// soft_step.h holds the step and the rows one pair at a time.

namespace solver {
  template <class F> struct wide_point {
    vec3x<F> anchor_a, anchor_b, turn_a, turn_b, spin_a, spin_b;
    F        base_separation, separation, normal_mass, normal_impulse, given;
    F        max_normal_impulse, relative_velocity, lever;
  };

  // contact_row for several pairs. A lane without a pair is one between a still body, which
  // is in no world, and itself, with every mass 0, so nothing it does moves anything.
  template <class F> struct wide_contact {
    body          *a[F::width], *b[F::width];
    uint32         at_a[F::width], at_b[F::width]; // their places in step_state
    uint32         source[F::width];               // the pair, or no_contact in an empty lane
    uint32         count;                          // the most points of its pairs
    bool           bounces;                        // one of them has restitution
    wide_point<F> *p;
    F              mass_a, mass_b; // inverse
    vec3x<F>       normal;         // from A towards B
    F              friction, restitution;
    F              bias_rate, mass_scale, impulse_scale;
    vec3x<F>       t1, t2;
    vec3x<F>       turn_a[2], turn_b[2], spin_a[2], spin_b[2];
    F              tangent_mass[3]; // the inverse's 00, 01 and 11
    F              friction_impulse[2];
    vec3x<F>       twist_a, twist_b;
    F              twist_mass, twist_impulse;
  };

  template <class F> struct wide_velocities {
    vec3x<F> va, wa, vb, wb;
  };

  template <class F>
  STYX_FORCE_INLINE wide_velocities<F> take_velocities( const wide_contact<F> &r ) {
    const vec3 *p[4][F::width];
    for( uint32 i = 0; i < F::width; ++i ) {
      const body &ba = *r.a[i], &bb = *r.b[i];
      p[0][i] = &ba.velocity;
      p[1][i] = &ba.angular_velocity;
      p[2][i] = &bb.velocity;
      p[3][i] = &bb.angular_velocity;
    }
    return wide_velocities<F>{
      take_vec3<F>( p[0] ), take_vec3<F>( p[1] ), take_vec3<F>( p[2] ), take_vec3<F>( p[3] )
    };
  }

  template <class F>
  STYX_FORCE_INLINE void give_velocities( const wide_contact<F> &r, const wide_velocities<F> &v ) {
    vec3 *p[4][F::width];
    for( uint32 i = 0; i < F::width; ++i ) {
      body &ba = *r.a[i], &bb = *r.b[i];
      p[0][i] = &ba.velocity;
      p[1][i] = &ba.angular_velocity;
      p[2][i] = &bb.velocity;
      p[3][i] = &bb.angular_velocity;
    }
    give_vec3( p[0], v.va );
    give_vec3( p[1], v.wa );
    give_vec3( p[2], v.vb );
    give_vec3( p[3], v.wb );
  }

  template <class F> inline sym3x<F> take_inertia( body *const *b ) {
    const vec3 *rows[3][F::width];
    for( uint32 i = 0; i < F::width; ++i ) {
      for( int k = 0; k < 3; ++k ) {
        rows[k][i] = reinterpret_cast<const vec3 *>( &b[i]->inverse_inertia ) + k;
      }
    }
    const vec3x<F> x = take_vec3<F>( rows[0] ), y = take_vec3<F>( rows[1] );
    const vec3x<F> z = take_vec3<F>( rows[2] );
    return sym3x<F>{ x.x, x.y, x.z, y.y, y.z, z.z };
  }

  // 1 / a where a is above 0, else 0.
  template <class F> STYX_FORCE_INLINE F inverse_or_0( const F &a ) {
    const typename F::mask some = above( a, F( 0.0 ) );
    return only( some, F( 1.0 ) / pick( some, a, F( 1.0 ) ) );
  }

  // prepare_contact for the pairs in r.source, whose bodies, count and points' room are set.
  template <class F>
  inline void prepare_wide(
    const world &w, wide_contact<F> &r, const soft_options &o, const softness &soft,
    const softness &static_soft, fp64 share
  ) {
    const F            zero( 0.0 ), one( 1.0 );
    const vec3         none( 0, 0, 0 );
    const vec3        *at[2][F::width];
    const sym3x<F>     ia = take_inertia<F>( r.a ), ib = take_inertia<F>( r.b );
    alignas( 64 ) vec3 normal[F::width], t1[F::width], t2[F::width], pushed[F::width];
    r.bounces = false;
    for( uint32 i = 0; i < F::width; ++i ) {
      const body &ba = *r.a[i], &bb = *r.b[i];
      at[0][i] = &ba.position;
      at[1][i] = &bb.position;
      set_lane( r.mass_a, i, ba.inverse_mass );
      set_lane( r.mass_b, i, bb.inverse_mass );
      if( r.source[i] == no_contact ) {
        normal[i] = t1[i] = t2[i] = pushed[i] = none;
        set_lane( r.friction, i, 0 );
        set_lane( r.restitution, i, 0 );
        set_lane( r.bias_rate, i, 0 );
        set_lane( r.mass_scale, i, 0 );
        set_lane( r.impulse_scale, i, 0 );
        set_lane( r.twist_impulse, i, 0 );
        continue;
      }
      const contact_pair &c = w.contacts.items[r.source[i]];
      const softness     &s = ba.inverse_mass == 0 || bb.inverse_mass == 0 ? static_soft : soft;
      const fp64          bounce = std::fmax( ba.restitution, bb.restitution );
      normal[i]                  = -c.m.normal;
      t1[i]                      = any_perpendicular( normal[i] );
      t2[i]                      = cross( normal[i], t1[i] );
      pushed[i]                  = o.warm_start ? c.impulse.friction * -share : none;
      r.bounces                  = r.bounces || bounce != 0;
      set_lane( r.friction, i, std::sqrt( ba.friction * bb.friction ) );
      set_lane( r.restitution, i, bounce );
      set_lane( r.bias_rate, i, s.bias_rate );
      set_lane( r.mass_scale, i, s.mass_scale );
      set_lane( r.impulse_scale, i, s.impulse_scale );
      set_lane( r.twist_impulse, i, o.warm_start ? c.impulse.twist * share : 0 );
    }
    const vec3 *list[4][F::width];
    for( uint32 i = 0; i < F::width; ++i ) {
      list[0][i] = &normal[i];
      list[1][i] = &t1[i];
      list[2][i] = &t2[i];
      list[3][i] = &pushed[i];
    }
    const vec3x<F> pa = take_vec3<F>( at[0] ), pb = take_vec3<F>( at[1] );
    const vec3x<F> fi              = take_vec3<F>( list[3] );
    r.normal                       = take_vec3<F>( list[0] );
    r.t1                           = take_vec3<F>( list[1] );
    r.t2                           = take_vec3<F>( list[2] );
    const vec3x<F>           n     = r.normal;
    const F                  sum   = r.mass_a + r.mass_b;
    const wide_velocities<F> v     = take_velocities( r );
    const vec3x<F>           dv    = v.vb - v.va;
    const F                  dvn   = dot( dv, n );
    const fp64               reach = w.contacts.reach;
    vec3x<F>                 centre{ zero, zero, zero };
    F                        weights = zero;
    for( uint32 k = 0; k < r.count; ++k ) {
      wide_point<F> &q = r.p[k];
      F              distance, there;
      for( uint32 i = 0; i < F::width; ++i ) {
        const contact_pair *c =
          r.source[i] == no_contact ? nullptr : &w.contacts.items[r.source[i]];
        const bool has = c != nullptr && k < c->m.count;
        // a lane without this point reads its body's position, an anchor of 0
        list[0][i] = has ? &c->m.points[k].point_a : at[0][i];
        list[1][i] = has ? &c->m.points[k].point_b : at[0][i];
        set_lane( distance, i, has ? c->m.points[k].distance : 0 );
        set_lane( there, i, has ? 1 : 0 );
        set_lane( q.normal_impulse, i, has && o.warm_start ? c->impulse.normal[k] * share : 0 );
      }
      const vec3x<F> p     = ( take_vec3<F>( list[0] ) + take_vec3<F>( list[1] ) ) * F( 0.5 );
      q.anchor_a           = p - pa;
      q.anchor_b           = p - pb;
      q.base_separation    = distance - dot( q.anchor_b - q.anchor_a, n );
      q.turn_a             = cross( q.anchor_a, n );
      q.turn_b             = cross( q.anchor_b, n );
      q.spin_a             = mul( ia, q.turn_a );
      q.spin_b             = mul( ib, q.turn_b );
      const F kn           = sum + dot( q.turn_a, q.spin_a ) + dot( q.turn_b, q.spin_b );
      q.normal_mass        = inverse_or_0( kn ) * there;
      q.max_normal_impulse = zero;
      q.given              = zero;
      q.relative_velocity  = dvn + dot( v.wb, q.turn_b ) - dot( v.wa, q.turn_a );
      q.separation         = distance;
      F weight             = there;
      if( reach > 0 ) {
        weight = there * lower( higher( F( 2.0 ) - distance / F( reach ), zero ), one );
      }
      centre  = mul_add( q.anchor_a, weight, centre );
      weights = weights + weight;
    }
    const typename F::mask some  = above( weights, zero );
    const F                by    = one / pick( some, weights, one );
    const vec3x<F>         first = r.p[0].anchor_a;
    const vec3x<F>         centre_a =
      { pick( some, centre.x * by, first.x ), pick( some, centre.y * by, first.y ),
        pick( some, centre.z * by, first.z ) };
    const vec3x<F> centre_b = centre_a + ( pa - pb );
    for( uint32 k = 0; k < r.count; ++k ) {
      const vec3x<F> d    = r.p[k].anchor_a - centre_a;
      const vec3x<F> flat = mul_take( n, dot( d, n ), d );
      r.p[k].lever        = root( dot( flat, flat ) );
    }
    const vec3x<F> t[2] = { r.t1, r.t2 };
    for( int i = 0; i < 2; ++i ) {
      r.turn_a[i] = cross( centre_a, t[i] );
      r.turn_b[i] = cross( centre_b, t[i] );
      r.spin_a[i] = mul( ia, r.turn_a[i] );
      r.spin_b[i] = mul( ib, r.turn_b[i] );
    }
    const F k00           = sum + dot( r.turn_a[0], r.spin_a[0] ) + dot( r.turn_b[0], r.spin_b[0] );
    const F k01           = dot( r.turn_a[0], r.spin_a[1] ) + dot( r.turn_b[0], r.spin_b[1] );
    const F k11           = sum + dot( r.turn_a[1], r.spin_a[1] ) + dot( r.turn_b[1], r.spin_b[1] );
    const F id            = inverse_or_0( k00 * k11 - k01 * k01 );
    r.tangent_mass[0]     = k11 * id;
    r.tangent_mass[1]     = zero - k01 * id;
    r.tangent_mass[2]     = k00 * id;
    r.friction_impulse[0] = dot( fi, r.t1 );
    r.friction_impulse[1] = dot( fi, r.t2 );
    r.twist_a             = mul( ia, n );
    r.twist_b             = mul( ib, n );
    r.twist_mass          = inverse_or_0( dot( n, r.twist_a ) + dot( n, r.twist_b ) );
  }

  template <class F> inline void warm_start_wide( const wide_contact<F> &r ) {
    wide_velocities<F> v  = take_velocities( r );
    const F            f1 = r.friction_impulse[0], f2 = r.friction_impulse[1];
    F                  push = F( 0.0 );
    vec3x<F>           sa =
      mul_add( r.spin_a[0], f1, mul_add( r.spin_a[1], f2, r.twist_a * r.twist_impulse ) );
    vec3x<F> sb =
      mul_add( r.spin_b[0], f1, mul_add( r.spin_b[1], f2, r.twist_b * r.twist_impulse ) );
    for( uint32 k = 0; k < r.count; ++k ) {
      const wide_point<F> &q = r.p[k];
      push                   = push + q.normal_impulse;
      sa                     = mul_add( q.spin_a, q.normal_impulse, sa );
      sb                     = mul_add( q.spin_b, q.normal_impulse, sb );
    }
    const vec3x<F> p = mul_add( r.normal, push, mul_add( r.t1, f1, r.t2 * f2 ) );
    v.va             = mul_take( p, r.mass_a, v.va );
    v.vb             = mul_add( p, r.mass_b, v.vb );
    v.wa             = v.wa - sa;
    v.wb             = v.wb + sb;
    give_velocities( r, v );
  }

  // update_separations: the normals turned back into each body's start.
  template <class F>
  STYX_FORCE_INLINE void update_wide_separations( const step_state &st, wide_contact<F> &r ) {
    const vec3 *moved[2][F::width];
    const quat *turned[2][F::width];
    for( uint32 i = 0; i < F::width; ++i ) {
      moved[0][i]  = &st.moved[r.at_a[i]];
      moved[1][i]  = &st.moved[r.at_b[i]];
      turned[0][i] = &st.turned[r.at_a[i]];
      turned[1][i] = &st.turned[r.at_b[i]];
    }
    const F        along = dot( take_vec3<F>( moved[1] ) - take_vec3<F>( moved[0] ), r.normal );
    const vec3x<F> na    = rotate_back( r.normal, take_quat<F>( turned[0] ) );
    const vec3x<F> nb    = rotate_back( r.normal, take_quat<F>( turned[1] ) );
    for( uint32 k = 0; k < r.count; ++k ) {
      wide_point<F> &q = r.p[k];
      q.separation     = along + dot( q.anchor_b, nb ) - dot( q.anchor_a, na ) + q.base_separation;
    }
  }

  template <class F>
  STYX_FORCE_INLINE void solve_wide_normals(
    wide_velocities<F> &v, wide_contact<F> &r, fp64 inv_h, fp64 push_out, fp64 slop, bool use_bias
  ) {
    const F  zero( 0.0 ), one( 1.0 ), rate( inv_h ), most( -push_out ), kept( slop );
    const F  mass  = r.mass_a + r.mass_b;
    F        along = dot( v.vb - v.va, r.normal ), push = zero;
    vec3x<F> wa = v.wa, wb = v.wb;
    for( uint32 k = 0; k < r.count; ++k ) {
      wide_point<F>         &q     = r.p[k];
      const F                s     = q.separation + kept;
      const typename F::mask apart = above( s, zero );
      // speculative while apart: close the gap this substep, no more
      F bias = only( apart, s * rate ), mass_scale = one, impulse_scale = zero;
      if( use_bias ) {
        bias          = pick( apart, s * rate, higher( r.bias_rate * s, most ) );
        mass_scale    = pick( apart, one, r.mass_scale );
        impulse_scale = pick( apart, zero, r.impulse_scale );
      }
      const F vn    = along + dot( wb, q.turn_b ) - dot( wa, q.turn_a );
      const F old   = q.normal_impulse;
      const F total = higher(
        mul_take( q.normal_mass * mass_scale, vn + bias, mul_take( impulse_scale, old, old ) ), zero
      );
      const F applied      = total - old;
      q.normal_impulse     = total;
      q.max_normal_impulse = higher( q.max_normal_impulse, applied );
      along                = mul_add( applied, mass, along );
      push                 = push + applied;
      wa                   = mul_take( q.spin_a, applied, wa );
      wb                   = mul_add( q.spin_b, applied, wb );
    }
    v.va = mul_take( r.normal, push * r.mass_a, v.va );
    v.vb = mul_add( r.normal, push * r.mass_b, v.vb );
    v.wa = wa;
    v.wb = wb;
  }

  template <class F>
  STYX_FORCE_INLINE void solve_wide_friction(
    wide_velocities<F> &v, wide_contact<F> &r, bool twist
  ) {
    const F  zero( 0.0 );
    vec3x<F> wa = v.wa, wb = v.wb;
    F        total_normal = zero, total_twist = zero;
    for( uint32 k = 0; k < r.count; ++k ) {
      total_normal = total_normal + r.p[k].normal_impulse;
      total_twist  = mul_add( r.p[k].normal_impulse, r.p[k].lever, total_twist );
    }
    if( twist ) {
      const F most    = r.friction * total_twist;
      const F old     = r.twist_impulse;
      const F next    = mul_take( r.twist_mass, dot( wb - wa, r.normal ), old );
      r.twist_impulse = lower( higher( next, zero - most ), most );
      const F dt      = r.twist_impulse - old;
      wa              = mul_take( r.twist_a, dt, wa );
      wb              = mul_add( r.twist_b, dt, wb );
    }
    const vec3x<F>         dv   = v.vb - v.va;
    const F                v1   = dot( dv, r.t1 ) + dot( wb, r.turn_b[0] ) - dot( wa, r.turn_a[0] );
    const F                v2   = dot( dv, r.t2 ) + dot( wb, r.turn_b[1] ) - dot( wa, r.turn_a[1] );
    const F                old1 = r.friction_impulse[0], old2 = r.friction_impulse[1];
    const F                f1    = old1 - mul_add( r.tangent_mass[0], v1, r.tangent_mass[1] * v2 );
    const F                f2    = old2 - mul_add( r.tangent_mass[1], v1, r.tangent_mass[2] * v2 );
    const F                most  = r.friction * total_normal;
    const F                l2    = mul_add( f1, f1, f2 * f2 );
    const typename F::mask slips = above( l2, most * most );
    const F held          = pick( slips, most / root( pick( slips, l2, F( 1.0 ) ) ), F( 1.0 ) );
    r.friction_impulse[0] = f1 * held;
    r.friction_impulse[1] = f2 * held;
    const F        d1 = r.friction_impulse[0] - old1, d2 = r.friction_impulse[1] - old2;
    const vec3x<F> p = mul_add( r.t1, d1, r.t2 * d2 );
    v.va             = mul_take( p, r.mass_a, v.va );
    v.vb             = mul_add( p, r.mass_b, v.vb );
    v.wa             = mul_take( r.spin_a[0], d1, mul_take( r.spin_a[1], d2, wa ) );
    v.wb             = mul_add( r.spin_b[0], d1, mul_add( r.spin_b[1], d2, wb ) );
  }

  template <class F> inline void solve_wide_restitution( wide_contact<F> &r, fp64 threshold ) {
    const F            zero( 0.0 );
    wide_velocities<F> v     = take_velocities( r );
    const F            mass  = r.mass_a + r.mass_b;
    F                  along = dot( v.vb - v.va, r.normal ), push = zero;
    for( uint32 k = 0; k < r.count; ++k ) {
      wide_point<F>         &q = r.p[k];
      const typename F::mask pushed =
        both( above( q.max_normal_impulse, zero ), above( r.restitution, zero ) );
      const typename F::mask hit  = both( pushed, above( F( -threshold ), q.relative_velocity ) );
      const F                vn   = along + dot( v.wb, q.turn_b ) - dot( v.wa, q.turn_a );
      const F                next = mul_take(
        q.normal_mass, mul_add( r.restitution, q.relative_velocity, vn ), q.normal_impulse
      );
      const F applied      = only( hit, higher( next, zero ) - q.normal_impulse );
      q.normal_impulse     = q.normal_impulse + applied;
      q.max_normal_impulse = higher( q.max_normal_impulse, applied );
      q.given              = q.given + applied;
      along                = mul_add( applied, mass, along );
      push                 = push + applied;
      v.wa                 = mul_take( q.spin_a, applied, v.wa );
      v.wb                 = mul_add( q.spin_b, applied, v.wb );
    }
    v.va = mul_take( r.normal, push * r.mass_a, v.va );
    v.vb = mul_add( r.normal, push * r.mass_b, v.vb );
    give_velocities( r, v );
  }

  // ---- The groups ----

  constexpr uint32 colour_count = 64;

  // The pairs' order in the groups: by colour, then by points, so pairs with as many points end up
  // together; each colour's first entry in from.
  struct coloured_pairs {
    const uint32 *order;
    uint32        from[colour_count + 2]; // the last colour holds what found none free
    uint32        colours;
  };

  // Greedy: each pair takes the lowest colour neither of its moving bodies has. Box2D also solves
  // the pairs with a static body last; tried here, that was no better over many sets of stacks and
  // held a light box under a heavy one less still.
  inline coloured_pairs colour_pairs(
    const world &w, const uint32 *source, uint32 count, mem::arena_ref scratch
  ) {
    coloured_pairs out;
    uint64        *taken = scratch.push_array<uint64>( w.count );
    uint32        *key   = scratch.push_array<uint32>( count + 1 );
    for( uint32 i = 0; i < w.count; ++i ) {
      taken[i] = 0;
    }
    const uint32 sizes = manifold_point_room + 1;
    for( uint32 i = 0; i < count; ++i ) {
      const contact_pair &c      = w.contacts.items[source[i]];
      const bool          fixed  = w.bodies[c.a].inverse_mass == 0;
      const bool          fixed2 = w.bodies[c.b].inverse_mass == 0;
      const uint64        used   = ( fixed ? 0 : taken[c.a] ) | ( fixed2 ? 0 : taken[c.b] );
      uint32              colour = 0;
      if( ~used == 0 ) {
        colour = colour_count;
      } else {
        while( ( used >> colour & 1 ) != 0 ) {
          ++colour;
        }
      }
      if( colour < colour_count ) {
        taken[c.a] |= uint64( 1 ) << colour;
        taken[c.b] |= uint64( 1 ) << colour;
      }
      key[i] = colour * sizes + ( sizes - 1 - c.m.count );
    }
    const algo::key_groups by =
      algo::group_by_key( { key, count }, ( colour_count + 1 ) * sizes, scratch );
    out.order   = by.index.data;
    out.colours = 0;
    for( uint32 c = 0; c <= colour_count + 1; ++c ) {
      out.from[c] = by.first[usize( c ) * sizes];
      out.colours += c > 0 && out.from[c] > out.from[c - 1] ? 1 : 0;
    }
    return out;
  }

  template <class F> struct wide_contacts {
    wide_contact<F> *items;
    uint32           count;
  };

  // The pairs in source as groups, prepared. The empty lanes' body has the place after the last.
  template <class F>
  inline wide_contacts<F> make_wide_contacts(
    world &w, const uint32 *source, uint32 count, const soft_options &o, const softness &soft,
    const softness &static_soft, fp64 share, mem::arena_ref scratch
  ) {
    const coloured_pairs by = colour_pairs( w, source, count, scratch );
    wide_contacts<F>     out;
    out.count = 0;
    for( uint32 c = 0; c < colour_count; ++c ) {
      out.count += ( by.from[c + 1] - by.from[c] + F::width - 1 ) / F::width;
    }
    out.count += by.from[colour_count + 1] - by.from[colour_count]; // alone, one to a group
    out.items               = scratch.push_array<wide_contact<F>>( out.count + 1 );
    body *still             = scratch.push_array<body>( 1 );
    still->position         = vec3( 0, 0, 0 );
    still->velocity         = vec3( 0, 0, 0 );
    still->angular_velocity = vec3( 0, 0, 0 );
    still->inverse_mass     = 0;
    still->inverse_inertia  = mat3( 0.0 );
    uint32 g                = 0;
    for( uint32 c = 0; c <= colour_count; ++c ) {
      const uint32 lanes = c == colour_count ? 1 : F::width;
      for( uint32 k = by.from[c]; k < by.from[c + 1]; k += lanes ) {
        wide_contact<F> &r = out.items[g++];
        r.count            = 0;
        for( uint32 i = 0; i < F::width; ++i ) {
          const bool some = i < lanes && k + i < by.from[c + 1];
          r.source[i]     = some ? source[by.order[k + i]] : no_contact;
          r.at_a[i]       = w.count;
          r.at_b[i]       = w.count;
          r.a[i]          = still;
          r.b[i]          = still;
          if( some ) {
            const contact_pair &c = w.contacts.items[r.source[i]];
            r.at_a[i]             = c.a;
            r.at_b[i]             = c.b;
            r.a[i]                = &w.bodies[c.a];
            r.b[i]                = &w.bodies[c.b];
            r.count               = std::max( r.count, c.m.count );
          }
        }
        r.p = scratch.push_array<wide_point<F>>( r.count );
        prepare_wide( w, r, o, soft, static_soft, share );
      }
    }
    return out;
  }

  template <class F> inline void warm_start_wide( const wide_contacts<F> &rows ) {
    for( uint32 i = 0; i < rows.count; ++i ) {
      warm_start_wide( rows.items[i] );
    }
  }

  // The substep's first pass: the normals with the soft bias.
  template <class F>
  inline void push_wide( wide_contacts<F> &rows, fp64 inv_h, const soft_options &o ) {
    for( uint32 i = 0; i < rows.count; ++i ) {
      wide_contact<F>   &r = rows.items[i];
      wide_velocities<F> v = take_velocities( r );
      solve_wide_normals( v, r, inv_h, o.push_out, o.slop, true );
      give_velocities( r, v );
    }
  }

  // Its second: the normals at the poses now without the bias, then the friction.
  template <class F>
  inline void relax_wide(
    const step_state &st, wide_contacts<F> &rows, fp64 inv_h, const soft_options &o
  ) {
    for( uint32 i = 0; i < rows.count; ++i ) {
      wide_contact<F> &r = rows.items[i];
      update_wide_separations( st, r );
      wide_velocities<F> v = take_velocities( r );
      solve_wide_normals( v, r, inv_h, o.push_out, o.slop, false );
      solve_wide_friction( v, r, o.twist );
      give_velocities( r, v );
      for( uint32 k = 0; k < r.count; ++k ) {
        r.p[k].given = r.p[k].given + r.p[k].normal_impulse;
      }
    }
  }

  template <class F> inline void bounce_wide( wide_contacts<F> &rows, const soft_options &o ) {
    for( uint32 i = 0; i < rows.count; ++i ) {
      if( rows.items[i].bounces ) {
        solve_wide_restitution( rows.items[i], o.restitution_threshold );
      }
    }
  }

  // The impulses back to the world's pairs, times the substeps n.
  template <class F> inline void store_wide( world &w, const wide_contacts<F> &rows, fp64 n ) {
    for( uint32 g = 0; g < rows.count; ++g ) {
      const wide_contact<F> &r = rows.items[g];
      const vec3x<F>         f =
        mul_add( r.t1, r.friction_impulse[0], r.t2 * r.friction_impulse[1] ) * F( -n );
      for( uint32 i = 0; i < F::width; ++i ) {
        if( r.source[i] == no_contact ) {
          continue;
        }
        contact_pair &c = w.contacts.items[r.source[i]];
        for( uint32 k = 0; k < c.m.count; ++k ) {
          c.impulse.normal[k] = lane( r.p[k].normal_impulse, i ) * n;
          c.impulse.given[k]  = lane( r.p[k].given, i );
        }
        c.impulse.friction = vec3( lane( f.x, i ), lane( f.y, i ), lane( f.z, i ) );
        c.impulse.twist    = lane( r.twist_impulse, i ) * n;
        c.impulse.rolling  = vec3( 0, 0, 0 );
      }
    }
  }
} // namespace solver
