#pragma once

#include "../../algo/algo.h"
#include "../../batch/batch.h"
#include "energy_helpers.inl"
#include "hits_helpers.inl"
#include "motion_helpers.inl"
#include "soft_joints_helpers.inl"
#include "threads_helpers.inl"

// The soft step's contacts in lanes: several pairs solved at once, one per lane. Pairs in one group
// may not share a moving body, so the pairs are coloured first, and each colour is cut into groups.
// Everything is a template over the lane type (batch/wide.h).
//
// Several threads can solve one colour's groups at the same time for the same reason, and the
// result doesn't depend on who solves which. A body that doesn't move can be in many of them, so
// nobody writes to it.

namespace styx {
  namespace physics {
    namespace helpers {
      using namespace batch::wide;

      // ---- One contact per lane ----

      // A contact point of each lane. The turns are each anchor x the normal, and the spins that by
      // the body's inverse inertia: the normal's part of a spin, and the spin a unit impulse gives.
      template <class F> struct wide_point {
        vec3x<F> anchor_a, anchor_b, turn_a, turn_b, spin_a, spin_b;
        F        base_separation; // the separation less the anchors' offset along the normal
        F        separation;      // at the bodies' poses now
        F        normal_mass;
        F        normal_impulse;
        F        given;             // the impulses of all substeps so far, and the bounce
        F        most_pushed;       // the largest impulse: above 0 if the point pushed at all
        F        relative_velocity; // along the normal as the step began
        F        lever;             // its distance from the friction centre
      };

      // Rolling resistance: a turn across the normal, held by its impulses along the two tangents
      // up to `share` of the friction's hold.
      template <class F> struct wide_rolling {
        vec3x<F> spin_a[2], spin_b[2]; // what a unit turn about each tangent gives
        F        mass[2], impulse[2], share;
      };

      // The contacts of several pairs, one per lane, held for the step: the points' springs along
      // the normal, and at the friction centre two tangents and the twist. A lane without a pair is
      // one between a still body, which is in no world, and itself, with every mass 0, so nothing
      // it does moves anything.
      template <class F> struct wide_contact {
        body            *a[F::width], *b[F::width];
        uint32           at_a[F::width], at_b[F::width]; // their slots
        uint32           source[F::width];               // the pair, or no_contact in an empty lane
        uint32           count;                          // the most points of its pairs
        bool             bounces;                        // one of them has restitution
        bool             sleeps;                         // one of its bodies does
        bool             hits;  // one of them closed fast as the step began
        uint16           fixed; // a bit for each lane whose A doesn't move, then for each B
        wide_point<F>   *p;
        F                mass_a, mass_b; // inverse
        vec3x<F>         normal;         // from A towards B
        F                friction, restitution;
        F                bias_rate, mass_scale, impulse_scale;
        vec3x<F>         t1, t2;
        vec3x<F>         turn_a[2], turn_b[2], spin_a[2], spin_b[2];
        F                tangent_mass[3]; // the inverse's 00, 01 and 11
        F                friction_impulse[2];
        vec3x<F>         twist_a, twist_b;
        F                twist_mass, twist_impulse;
        wide_rolling<F> *rolling; // nullptr if none of its pairs has it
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

      // The lanes of bodies that don't move are written to `nowhere`.
      template <class F>
      STYX_FORCE_INLINE void give_velocities(
        const wide_contact<F> &r, const wide_velocities<F> &v
      ) {
        vec3 *p[4][F::width];
        vec3  nowhere;
        for( uint32 i = 0; i < F::width; ++i ) {
          body &ba = *r.a[i], &bb = *r.b[i];
          p[0][i] = &ba.velocity;
          p[1][i] = &ba.angular_velocity;
          p[2][i] = &bb.velocity;
          p[3][i] = &bb.angular_velocity;
        }
        if( r.fixed != 0 ) {
          for( uint32 i = 0; i < F::width; ++i ) {
            if( ( r.fixed >> i & 1 ) != 0 ) {
              p[0][i] = p[1][i] = &nowhere;
            }
            if( ( r.fixed >> ( F::width + i ) & 1 ) != 0 ) {
              p[2][i] = p[3][i] = &nowhere;
            }
          }
        }
        give_vec3( p[0], v.va );
        give_vec3( p[1], v.wa );
        give_vec3( p[2], v.vb );
        give_vec3( p[3], v.wb );
      }

      template <class F> inline sym3x<F> take_inertia( const mat3 *const *m ) {
        const vec3 *rows[3][F::width];
        for( uint32 i = 0; i < F::width; ++i ) {
          for( int k = 0; k < 3; ++k ) {
            rows[k][i] = reinterpret_cast<const vec3 *>( m[i] ) + k;
          }
        }
        const vec3x<F> x = take_vec3<F>( rows[0] ), y = take_vec3<F>( rows[1] );
        const vec3x<F> z = take_vec3<F>( rows[2] );
        return sym3x<F>{ x.x, x.y, x.z, y.y, y.z, z.z };
      }

      // What a sleeping body would add to its contacts' inverse masses if it were awake; nothing
      // for the others.
      template <class F> struct wide_sleepers {
        F        mass;
        sym3x<F> inertia;
      };
      template <class F> inline wide_sleepers<F> take_sleepers( body *const *b ) {
        mat3             inertia[F::width];
        const mat3      *at[F::width];
        wide_sleepers<F> s;
        for( uint32 i = 0; i < F::width; ++i ) {
          body awake = *b[i];
          if( awake.asleep ) {
            awake.inverse_inertia_local = awake.awake_inverse_inertia_local;
            inertia[i]                  = world_inverse_inertia( awake );
          } else {
            inertia[i] = mat3( 0.0 );
          }
          at[i] = &inertia[i];
          set_lane( s.mass, i, awake.asleep ? awake.awake_inverse_mass : 0 );
        }
        s.inertia = take_inertia<F>( at );
        return s;
      }

      // Whether a body of the pairs has got another inertia in this substep.
      template <class F>
      inline bool any_weighed( const step_motion &st, const wide_contact<F> &r ) {
        uint32 any = 0;
        for( uint32 i = 0; i < F::width; ++i ) {
          any |= st.weighed[r.at_a[i]] | st.weighed[r.at_b[i]];
        }
        return any != 0;
      }

      // The part of the rows that the bodies' inertias in the world decide: the spins that a unit
      // impulse gives, and the masses. A point that a lane doesn't have keeps a normal_mass of 0.
      template <class F> inline void weigh_rows( wide_contact<F> &r ) {
        const F     zero( 0.0 );
        const mat3 *inertia[2][F::width];
        for( uint32 i = 0; i < F::width; ++i ) {
          inertia[0][i] = &r.a[i]->inverse_inertia;
          inertia[1][i] = &r.b[i]->inverse_inertia;
        }
        const sym3x<F> ia = take_inertia<F>( inertia[0] ), ib = take_inertia<F>( inertia[1] );
        const F        sum = r.mass_a + r.mass_b;
        for( uint32 k = 0; k < r.count; ++k ) {
          wide_point<F> &q = r.p[k];
          q.spin_a         = mul( ia, q.turn_a );
          q.spin_b         = mul( ib, q.turn_b );
          const F kn       = sum + dot( q.turn_a, q.spin_a ) + dot( q.turn_b, q.spin_b );
          q.normal_mass    = pick( above( q.normal_mass, zero ), inverse_or_0( kn ), zero );
        }
        if( r.sleeps ) {
          // The normals' masses with the sleepers' own. What lies pressed into a light body rests
          // on a weak spring; as strong as for a body that nothing moves, it would shoot out.
          const wide_sleepers<F> sa = take_sleepers<F>( r.a ), sb = take_sleepers<F>( r.b );
          for( uint32 k = 0; k < r.count; ++k ) {
            wide_point<F> &q = r.p[k];
            const F still    = sa.mass + sb.mass + dot( q.turn_a, mul( sa.inertia, q.turn_a ) ) +
                               dot( q.turn_b, mul( sb.inertia, q.turn_b ) );
            const F was      = inverse_or_0( q.normal_mass ); // 0 where the lane has no point
            q.normal_mass    = pick( above( was, zero ), inverse_or_0( was + still ), zero );
          }
        }
        for( int i = 0; i < 2; ++i ) {
          r.spin_a[i] = mul( ia, r.turn_a[i] );
          r.spin_b[i] = mul( ib, r.turn_b[i] );
        }
        const F k00       = sum + dot( r.turn_a[0], r.spin_a[0] ) + dot( r.turn_b[0], r.spin_b[0] );
        const F k01       = dot( r.turn_a[0], r.spin_a[1] ) + dot( r.turn_b[0], r.spin_b[1] );
        const F k11       = sum + dot( r.turn_a[1], r.spin_a[1] ) + dot( r.turn_b[1], r.spin_b[1] );
        const F id        = inverse_or_0( k00 * k11 - k01 * k01 );
        r.tangent_mass[0] = k11 * id;
        r.tangent_mass[1] = zero - k01 * id;
        r.tangent_mass[2] = k00 * id;
        r.twist_a         = mul( ia, r.normal );
        r.twist_b         = mul( ib, r.normal );
        r.twist_mass      = inverse_or_0( dot( r.normal, r.twist_a ) + dot( r.normal, r.twist_b ) );
        if( r.rolling != nullptr ) {
          wide_rolling<F> &roll = *r.rolling;
          const vec3x<F>   t[2] = { r.t1, r.t2 };
          for( int i = 0; i < 2; ++i ) {
            roll.spin_a[i] = mul( ia, t[i] );
            roll.spin_b[i] = mul( ib, t[i] );
            roll.mass[i] =
              inverse_or_0( dot( t[i], roll.spin_a[i] ) + dot( t[i], roll.spin_b[i] ) );
          }
        }
      }

      // Fills in the rows of the pairs in r.source; their bodies, count and room are set.
      template <class F>
      inline void prepare_wide(
        const world &w, wide_contact<F> &r, const softness &soft, const softness &static_soft,
        fp64 share
      ) {
        const F     zero( 0.0 ), one( 1.0 );
        const vec3  none( 0, 0, 0 );
        const vec3 *at[2][F::width];
        r.sleeps = false;
        alignas( 64 ) vec3 normal[F::width], t1[F::width], t2[F::width], pushed[F::width];
        r.bounces = false;
        for( uint32 i = 0; i < F::width; ++i ) {
          const body &ba = *r.a[i], &bb = *r.b[i];
          r.sleeps = r.sleeps || ba.asleep || bb.asleep;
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
          const contact_impulse &gave = w.contacts.impulses[r.source[i]];
          // one that sleeps keeps its spring, or it would push what touches it away; its mass,
          // which the spring's strength goes by, comes below
          const softness &s      = is_static( ba ) || is_static( bb ) ? static_soft : soft;
          const fp64      bounce = std::fmax( ba.restitution, bb.restitution );
          normal[i]              = -w.contacts.manifolds[r.source[i]].normal;
          t1[i]                  = any_perpendicular( normal[i] );
          t2[i]                  = cross( normal[i], t1[i] );
          pushed[i]              = gave.friction * -share;
          r.bounces              = r.bounces || bounce != 0;
          set_lane( r.friction, i, std::sqrt( ba.friction * bb.friction ) );
          set_lane( r.restitution, i, bounce );
          set_lane( r.bias_rate, i, s.bias_rate );
          set_lane( r.mass_scale, i, s.mass_scale );
          set_lane( r.impulse_scale, i, s.impulse_scale );
          set_lane( r.twist_impulse, i, gave.twist * share );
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
        const wide_velocities<F> v     = take_velocities( r );
        const vec3x<F>           dv    = v.vb - v.va;
        const F                  dvn   = dot( dv, n );
        const fp64               reach = w.contacts.reach;
        vec3x<F>                 centre{ zero, zero, zero }, other{ zero, zero, zero };
        F                        weights = zero;
        for( uint32 k = 0; k < r.count; ++k ) {
          wide_point<F> &q = r.p[k];
          F              distance, there;
          for( uint32 i = 0; i < F::width; ++i ) {
            const uint32 at_c = r.source[i];
            const bool   has  = at_c != no_contact && k < w.contacts.keys[at_c].count;
            const geometric::manifold_point *p =
              has ? &w.contacts.manifolds[at_c].points[k] : nullptr;
            // a lane without this point reads its body's position, an anchor of 0
            list[0][i] = has ? &p->point_a : at[0][i];
            list[1][i] = has ? &p->point_b : at[0][i];
            set_lane( distance, i, has ? p->distance : 0 );
            set_lane( there, i, has ? 1 : 0 );
            set_lane( q.normal_impulse, i, has ? w.contacts.impulses[at_c].normal[k] * share : 0 );
          }
          // at mid-gap, on each body: one place, unless the pair has yet to meet
          const vec3x<F> half = n * ( distance * F( 0.5 ) );
          q.anchor_a          = take_vec3<F>( list[0] ) - half - pa;
          q.anchor_b          = take_vec3<F>( list[1] ) + half - pb;
          q.base_separation   = distance - dot( q.anchor_b - q.anchor_a, n );
          q.turn_a            = cross( q.anchor_a, n );
          q.turn_b            = cross( q.anchor_b, n );
          q.normal_mass       = there; // whether the lane has it, for weigh_rows
          q.most_pushed       = zero;
          q.given             = zero;
          q.relative_velocity = dvn + dot( v.wb, q.turn_b ) - dot( v.wa, q.turn_a );
          q.separation        = distance;
          F weight            = there;
          if( reach > 0 ) {
            weight = there * lower( higher( F( 2.0 ) - distance / F( reach ), zero ), one );
          }
          centre  = mul_add( q.anchor_a, weight, centre );
          other   = mul_add( q.anchor_b, weight, other );
          weights = weights + weight;
        }
        const typename F::mask some = above( weights, zero );
        const F                by   = one / pick( some, weights, one );
        // all the group's contacts may be empty: the caller can take their points away
        const vec3x<F> nowhere{ zero, zero, zero };
        const vec3x<F> first   = r.count > 0 ? r.p[0].anchor_a : nowhere;
        const vec3x<F> first_b = r.count > 0 ? r.p[0].anchor_b : nowhere;
        const vec3x<F> centre_a =
          { pick( some, centre.x * by, first.x ), pick( some, centre.y * by, first.y ),
            pick( some, centre.z * by, first.z ) };
        const vec3x<F> centre_b =
          { pick( some, other.x * by, first_b.x ), pick( some, other.y * by, first_b.y ),
            pick( some, other.z * by, first_b.z ) };
        for( uint32 k = 0; k < r.count; ++k ) {
          const vec3x<F> d    = r.p[k].anchor_a - centre_a;
          const vec3x<F> flat = mul_take( n, dot( d, n ), d );
          r.p[k].lever        = root( dot( flat, flat ) );
        }
        const vec3x<F> t[2] = { r.t1, r.t2 };
        for( int i = 0; i < 2; ++i ) {
          r.turn_a[i] = cross( centre_a, t[i] );
          r.turn_b[i] = cross( centre_b, t[i] );
        }
        r.friction_impulse[0] = dot( fi, r.t1 );
        r.friction_impulse[1] = dot( fi, r.t2 );
        if( r.rolling != nullptr ) {
          wide_rolling<F> &roll = *r.rolling;
          for( uint32 i = 0; i < F::width; ++i ) {
            const bool has = r.source[i] != no_contact;
            pushed[i]      = has ? w.contacts.impulses[r.source[i]].rolling * -share : none;
            list[3][i]     = &pushed[i];
            set_lane( roll.share, i, std::fmax( r.a[i]->rolling, r.b[i]->rolling ) );
          }
          const vec3x<F> turn = take_vec3<F>( list[3] );
          for( int i = 0; i < 2; ++i ) {
            roll.impulse[i] = dot( turn, t[i] );
          }
        }
        weigh_rows( r );
      }

      // Gives the bodies what the last substep ended with.
      template <class F> inline void warm_start( const wide_contact<F> &r ) {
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
        if( r.rolling != nullptr ) {
          const wide_rolling<F> &roll = *r.rolling;
          for( int i = 0; i < 2; ++i ) {
            sa = mul_add( roll.spin_a[i], roll.impulse[i], sa );
            sb = mul_add( roll.spin_b[i], roll.impulse[i], sb );
          }
        }
        const vec3x<F> p = mul_add( r.normal, push, mul_add( r.t1, f1, r.t2 * f2 ) );
        v.va             = mul_take( p, r.mass_a, v.va );
        v.vb             = mul_add( p, r.mass_b, v.vb );
        v.wa             = v.wa - sa;
        v.wb             = v.wb + sb;
        give_velocities( r, v );
      }

      // The points' separations at the poses now: the normals turned back into each body's start,
      // in place of every anchor forward.
      template <class F>
      STYX_FORCE_INLINE void update_separations( const step_motion &st, wide_contact<F> &r ) {
        const vec3 *moved[2][F::width];
        const quat *turned[2][F::width];
        for( uint32 i = 0; i < F::width; ++i ) {
          moved[0][i]  = &st.moved[r.at_a[i]];
          moved[1][i]  = &st.moved[r.at_b[i]];
          turned[0][i] = &st.surface[r.at_a[i]];
          turned[1][i] = &st.surface[r.at_b[i]];
        }
        const F        along = dot( take_vec3<F>( moved[1] ) - take_vec3<F>( moved[0] ), r.normal );
        const vec3x<F> na    = rotate_back( r.normal, take_quat<F>( turned[0] ) );
        const vec3x<F> nb    = rotate_back( r.normal, take_quat<F>( turned[1] ) );
        for( uint32 k = 0; k < r.count; ++k ) {
          wide_point<F> &q = r.p[k];
          q.separation = along + dot( q.anchor_b, nb ) - dot( q.anchor_a, na ) + q.base_separation;
        }
      }

      // The normals, with the springs' push (use_bias) or only what keeps points still apart from
      // passing through. The points share the normal, so the speed along it is one number and the
      // push one sum.
      template <class F>
      STYX_FORCE_INLINE void solve_normals(
        wide_velocities<F> &v, wide_contact<F> &r, fp64 inv_h, fp64 push_out, bool use_bias
      ) {
        const F  zero( 0.0 ), one( 1.0 ), rate( inv_h ), most( -push_out );
        const F  mass  = r.mass_a + r.mass_b;
        F        along = dot( v.vb - v.va, r.normal ), push = zero;
        vec3x<F> wa = v.wa, wb = v.wb;
        for( uint32 k = 0; k < r.count; ++k ) {
          wide_point<F>         &q     = r.p[k];
          const F                s     = q.separation;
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
            mul_take( q.normal_mass * mass_scale, vn + bias, mul_take( impulse_scale, old, old ) ),
            zero
          );
          const F applied  = total - old;
          q.normal_impulse = total;
          q.most_pushed    = higher( q.most_pushed, applied );
          along            = mul_add( applied, mass, along );
          push             = push + applied;
          wa               = mul_take( q.spin_a, applied, wa );
          wb               = mul_add( q.spin_b, applied, wb );
        }
        v.va = mul_take( r.normal, push * r.mass_a, v.va );
        v.vb = mul_add( r.normal, push * r.mass_b, v.vb );
        v.wa = wa;
        v.wb = wb;
      }

      // The twist, the rolling and the friction at the centre, each held by the normal impulses.
      template <class F>
      STYX_FORCE_INLINE void solve_friction( wide_velocities<F> &v, wide_contact<F> &r ) {
        const F  zero( 0.0 );
        vec3x<F> wa = v.wa, wb = v.wb;
        F        total_normal = zero, total_twist = zero;
        for( uint32 k = 0; k < r.count; ++k ) {
          total_normal = total_normal + r.p[k].normal_impulse;
          total_twist  = mul_add( r.p[k].normal_impulse, r.p[k].lever, total_twist );
        }
        {
          const F most    = r.friction * total_twist;
          const F old     = r.twist_impulse;
          const F next    = mul_take( r.twist_mass, dot( wb - wa, r.normal ), old );
          r.twist_impulse = lower( higher( next, zero - most ), most );
          const F dt      = r.twist_impulse - old;
          wa              = mul_take( r.twist_a, dt, wa );
          wb              = mul_add( r.twist_b, dt, wb );
        }
        if( r.rolling != nullptr ) {
          F total_turn = zero;
          for( uint32 k = 0; k < r.count; ++k ) {
            const F lever = lower( r.p[k].lever, F( rolling_reach ) );
            total_turn    = mul_add( r.p[k].normal_impulse, lever, total_turn );
          }
          wide_rolling<F>       &roll = *r.rolling;
          const vec3x<F>         dw   = wb - wa;
          const F                old1 = roll.impulse[0], old2 = roll.impulse[1];
          const F                n1   = mul_take( roll.mass[0], dot( dw, r.t1 ), old1 );
          const F                n2   = mul_take( roll.mass[1], dot( dw, r.t2 ), old2 );
          const F                most = roll.share * r.friction * total_turn;
          const F                l2   = mul_add( n1, n1, n2 * n2 );
          const typename F::mask over = above( l2, most * most );
          const F held    = pick( over, most / root( pick( over, l2, F( 1.0 ) ) ), F( 1.0 ) );
          roll.impulse[0] = n1 * held;
          roll.impulse[1] = n2 * held;
          const F d1 = roll.impulse[0] - old1, d2 = roll.impulse[1] - old2;
          wa = mul_take( roll.spin_a[0], d1, mul_take( roll.spin_a[1], d2, wa ) );
          wb = mul_add( roll.spin_b[0], d1, mul_add( roll.spin_b[1], d2, wb ) );
        }
        const vec3x<F> dv   = v.vb - v.va;
        const F        v1   = dot( dv, r.t1 ) + dot( wb, r.turn_b[0] ) - dot( wa, r.turn_a[0] );
        const F        v2   = dot( dv, r.t2 ) + dot( wb, r.turn_b[1] ) - dot( wa, r.turn_a[1] );
        const F        old1 = r.friction_impulse[0], old2 = r.friction_impulse[1];
        const F        f1   = old1 - mul_add( r.tangent_mass[0], v1, r.tangent_mass[1] * v2 );
        const F        f2   = old2 - mul_add( r.tangent_mass[1], v1, r.tangent_mass[2] * v2 );
        const F        most = r.friction * total_normal;
        const F        l2   = mul_add( f1, f1, f2 * f2 );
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

      // The bounce of the points that pushed and came in faster than the threshold.
      template <class F> inline void solve_restitution( wide_contact<F> &r, fp64 threshold ) {
        const F            zero( 0.0 );
        wide_velocities<F> v     = take_velocities( r );
        const F            mass  = r.mass_a + r.mass_b;
        F                  along = dot( v.vb - v.va, r.normal ), push = zero;
        for( uint32 k = 0; k < r.count; ++k ) {
          wide_point<F>         &q = r.p[k];
          const typename F::mask pushed =
            both( above( q.most_pushed, zero ), above( r.restitution, zero ) );
          const typename F::mask hit =
            both( pushed, above( F( -threshold ), q.relative_velocity ) );
          const F vn   = along + dot( v.wb, q.turn_b ) - dot( v.wa, q.turn_a );
          const F next = mul_take(
            q.normal_mass, mul_add( r.restitution, q.relative_velocity, vn ), q.normal_impulse
          );
          const F applied  = only( hit, higher( next, zero ) - q.normal_impulse );
          q.normal_impulse = q.normal_impulse + applied;
          q.most_pushed    = higher( q.most_pushed, applied );
          q.given          = q.given + applied;
          along            = mul_add( applied, mass, along );
          push             = push + applied;
          v.wa             = mul_take( q.spin_a, applied, v.wa );
          v.wb             = mul_add( q.spin_b, applied, v.wb );
        }
        v.va = mul_take( r.normal, push * r.mass_a, v.va );
        v.vb = mul_add( r.normal, push * r.mass_b, v.vb );
        give_velocities( r, v );
      }

      // ---- The groups ----

      constexpr uint32 colour_count = 64;

      // The pairs' order in the groups: by colour, then by points, so pairs with as many points end
      // up together; each colour's first entry in from.
      struct coloured_pairs {
        const uint32 *order;
        uint32        from[colour_count + 2]; // the last colour holds what found none free
        uint32        colours;
      };

      // Greedy: each pair takes the lowest colour that neither of its moving bodies has.
      inline coloured_pairs colour_pairs(
        const world &w, const uint32 *source, uint32 count, mem::arena_ref scratch
      ) {
        coloured_pairs out;
        uint64        *taken = scratch.push_array<uint64>( w.body_count );
        uint32        *key   = scratch.push_array<uint32>( count + 1 );
        for( uint32 nth = 0; nth < w.active.count; ++nth ) {
          const uint32 i = w.active.slots[nth];
          taken[i]       = 0;
        }
        const uint32 sizes = geometric::manifold_point_room + 1;
        for( uint32 i = 0; i < count; ++i ) {
          const contact_key &c      = w.contacts.keys[source[i]];
          const bool         fixed  = w.bodies[c.a].inverse_mass == 0;
          const bool         fixed2 = w.bodies[c.b].inverse_mass == 0;
          const uint64       used   = ( fixed ? 0 : taken[c.a] ) | ( fixed2 ? 0 : taken[c.b] );
          uint32             colour = 0;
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
          key[i] = colour * sizes + ( sizes - 1 - c.count );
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
        uint32           from[colour_count + 2]; // each colour's first group, as the pairs'
      };

      // Whether a point of one of the pairs closed faster than `speed`, m/s, as the step began.
      template <class F> inline bool closes_faster( const wide_contact<F> &r, fp64 speed ) {
        for( uint32 k = 0; k < r.count; ++k ) {
          if( bits_of( above( F( -speed ), r.p[k].relative_velocity ) ) != 0 ) {
            return true;
          }
        }
        return false;
      }

      // The contacts with a body to move as groups, for prepare_wide to fill in.
      template <class F>
      inline wide_contacts<F> group_contacts( world &w, mem::arena_ref scratch ) {
        uint32 *source = scratch.push_array<uint32>( w.contacts.count + 1 );
        uint32  count  = 0;
        for( uint32 i = 0; i < w.contacts.count; ++i ) {
          const contact_key &c = w.contacts.keys[i];
          if( w.bodies[c.a].inverse_mass != 0 || w.bodies[c.b].inverse_mass != 0 ) {
            source[count++] = i;
          }
        }
        const coloured_pairs by = colour_pairs( w, source, count, scratch );
        wide_contacts<F>     out;
        out.count = 0;
        for( uint32 c = 0; c < colour_count; ++c ) {
          out.count += ( by.from[c + 1] - by.from[c] + F::width - 1 ) / F::width;
        }
        out.count += by.from[colour_count + 1] - by.from[colour_count]; // alone, one to a group
        out.items   = scratch.push_array<wide_contact<F>>( out.count + 1 );
        body *still = scratch.push_array<body>( 1 ); // the empty lanes'
        *still      = free_body( 0 );
        uint32 g    = 0;
        for( uint32 c = 0; c <= colour_count; ++c ) {
          const uint32 lanes = c == colour_count ? 1 : F::width;
          out.from[c]        = g;
          for( uint32 k = by.from[c]; k < by.from[c + 1]; k += lanes ) {
            wide_contact<F> &r = out.items[g++];
            r.count            = 0;
            r.fixed            = 0;
            bool rolls         = false;
            for( uint32 i = 0; i < F::width; ++i ) {
              const bool some = i < lanes && k + i < by.from[c + 1];
              r.source[i]     = some ? source[by.order[k + i]] : no_contact;
              r.at_a[i]       = w.body_count;
              r.at_b[i]       = w.body_count;
              r.a[i]          = still;
              r.b[i]          = still;
              if( some ) {
                const contact_key &pair = w.contacts.keys[r.source[i]];
                r.at_a[i]               = pair.a;
                r.at_b[i]               = pair.b;
                r.a[i]                  = &w.bodies[pair.a];
                r.b[i]                  = &w.bodies[pair.b];
                r.count                 = pair.count > r.count ? pair.count : r.count;
                rolls                   = rolls || r.a[i]->rolling > 0 || r.b[i]->rolling > 0;
              }
              const uint32 still_a = r.a[i]->inverse_mass == 0 ? 1 : 0;
              const uint32 still_b = r.b[i]->inverse_mass == 0 ? 1 : 0;
              r.fixed              = uint16( r.fixed | still_a << i | still_b << ( F::width + i ) );
            }
            r.p       = scratch.push_array<wide_point<F>>( r.count );
            r.rolling = rolls ? scratch.push_array<wide_rolling<F>>( 1 ) : nullptr;
          }
        }
        out.from[colour_count + 1] = g;
        return out;
      }

      // ---- The step ----

      // What the parts of a step do to the bodies, the joints and the groups of contacts.
      enum soft_pass : uint8 {
        pass_begin,       // bodies: the inertia, and the pose they start from
        pass_velocity,    // gravity
        pass_pose,        // go on by their velocities
        pass_warm_joints, // what the last substep ended with
        pass_push_joints,
        pass_relax_joints,
        pass_prepare, // contacts: the rows
        pass_warm,    // what the last substep ended with
        pass_push,    // the normals with the soft bias
        pass_relax,   // without it, at the poses now, and the friction
        pass_bounce,  // restitution
        pass_store    // the impulses back to the world
      };

      template <class F> struct soft_work {
        world              *w;
        const soft_options *o;
        thr::worker        *threads;
        fp64                h, inv_h, share;
        softness            soft, static_soft, joint_soft;
        step_motion         motion;
        wide_contacts<F>    contacts;
        soft_joints         joints;
      };

      // At the poses now the normals without the bias, then the friction, and where a body hit
      // another the normals again (soft_tuning's impact_speed).
      template <class F> inline void relax_contact( const soft_work<F> &s, wide_contact<F> &r ) {
        const fp64 push_out = s.o->tuning.push_out;
        update_separations( s.motion, r );
        if( any_weighed( s.motion, r ) ) {
          weigh_rows( r );
        }
        wide_velocities<F> v = take_velocities( r );
        solve_normals( v, r, s.inv_h, push_out, false );
        solve_friction( v, r );
        if( r.hits ) {
          solve_normals( v, r, s.inv_h, push_out, false );
        }
        give_velocities( r, v );
        for( uint32 k = 0; k < r.count; ++k ) {
          r.p[k].given = r.p[k].given + r.p[k].normal_impulse;
        }
      }

      // The impulses back to the world's pairs, times the substeps n.
      template <class F> inline void store_contact( world &w, const wide_contact<F> &r, fp64 n ) {
        const vec3x<F> f =
          mul_add( r.t1, r.friction_impulse[0], r.t2 * r.friction_impulse[1] ) * F( -n );
        vec3x<F> turn{ F( 0.0 ), F( 0.0 ), F( 0.0 ) };
        if( r.rolling != nullptr ) {
          turn = mul_add( r.t1, r.rolling->impulse[0], r.t2 * r.rolling->impulse[1] ) * F( -n );
        }
        for( uint32 i = 0; i < F::width; ++i ) {
          if( r.source[i] == no_contact ) {
            continue;
          }
          contact_impulse &gave = w.contacts.impulses[r.source[i]];
          contact_blow    &blow = w.contacts.blows[r.source[i]];
          for( uint32 k = 0; k < w.contacts.keys[r.source[i]].count; ++k ) {
            gave.normal[k] = lane( r.p[k].normal_impulse, i ) * n;
            blow.given[k]  = lane( r.p[k].given, i );
          }
          gave.friction = vec3( lane( f.x, i ), lane( f.y, i ), lane( f.z, i ) );
          gave.twist    = lane( r.twist_impulse, i ) * n;
          gave.rolling  = vec3( lane( turn.x, i ), lane( turn.y, i ), lane( turn.z, i ) );
        }
      }

      // One pass over the active slots, the joints or the groups, from `from` up to `to`.
      template <class F>
      inline void do_pass( const soft_work<F> &s, soft_pass pass, uint32 from, uint32 to ) {
        world           &w = *s.w;
        wide_contact<F> *r = s.contacts.items;
        switch( pass ) {
          case pass_begin: {
            update_inertia( w, from, to );
            begin_motion( w, s.motion, from, to );
          } break;
          case pass_velocity: {
            integrate_velocities( w, s.h, from, to );
          } break;
          case pass_pose: {
            integrate_poses( w, s.h, from, to );
            weigh_turned( w, s.motion, from, to );
            update_motion( w, s.motion, from, to );
          } break;
          case pass_warm_joints: {
            for( uint32 i = from; i < to; ++i ) {
              warm_start_joint( w, s.joints.rows[i] );
            }
          } break;
          case pass_push_joints: {
            for( uint32 i = from; i < to; ++i ) {
              push_joint( w, s.joints.rows[i], s.joint_soft, s.inv_h );
            }
          } break;
          case pass_relax_joints: {
            for( uint32 i = from; i < to; ++i ) {
              relax_joint( w, s.motion, s.joints.rows[i], s.joint_soft, s.inv_h );
            }
          } break;
          case pass_prepare: {
            for( uint32 i = from; i < to; ++i ) {
              prepare_wide( w, r[i], s.soft, s.static_soft, s.share );
              r[i].hits = closes_faster( r[i], s.o->tuning.impact_speed );
            }
          } break;
          case pass_warm: {
            for( uint32 i = from; i < to; ++i ) {
              warm_start( r[i] );
            }
          } break;
          case pass_push: {
            for( uint32 i = from; i < to; ++i ) {
              wide_velocities<F> v = take_velocities( r[i] );
              solve_normals( v, r[i], s.inv_h, s.o->tuning.push_out, true );
              give_velocities( r[i], v );
            }
          } break;
          case pass_relax: {
            for( uint32 i = from; i < to; ++i ) {
              relax_contact( s, r[i] );
            }
          } break;
          case pass_bounce: {
            for( uint32 i = from; i < to; ++i ) {
              if( r[i].bounces ) {
                solve_restitution( r[i], w.restitution_threshold );
              }
            }
          } break;
          case pass_store: {
            for( uint32 i = from; i < to; ++i ) {
              store_contact( w, r[i], s.o->substeps );
            }
          } break;
        }
      }

      // What a thread should have at least: some tenths of a microsecond of work.
      constexpr uint32 least_joints = 4, least_groups = 4;

      template <class F> inline void each_body( const soft_work<F> &s, soft_pass pass ) {
        run_pass( s, pass, 0, s.w->active.count, least_bodies );
      }

      // One round after another.
      template <class F> inline void each_joint( const soft_work<F> &s, soft_pass pass ) {
        for( uint32 k = 0; k < s.joints.rounds; ++k ) {
          run_pass( s, pass, s.joints.from[k], s.joints.from[k + 1], least_joints );
        }
      }

      // One colour after another. What found none free goes one by one.
      template <class F> inline void each_colour( const soft_work<F> &s, soft_pass pass ) {
        const uint32 *from = s.contacts.from;
        for( uint32 c = 0; c < colour_count && from[c] < from[colour_count]; ++c ) {
          run_pass( s, pass, from[c], from[c + 1], least_groups );
        }
        do_pass( s, pass, from[colour_count], from[colour_count + 1] );
      }

      template <class F>
      inline void soft_step_in_lanes(
        world &w, fp64 dt, const soft_options &o, mem::arena_ref scratch, thr::worker *threads
      ) {
        const usize  mark = scratch.pos();
        const uint32 n    = o.substeps;
        const fp64   h = dt / n, inv_h = 1 / h;
        const fp64   hertz = o.tuning.contact_rate * inv_h;
        list_touched( w, scratch );
#if STYX_PHYSICS_ENERGY_TOLD
        const energy_start *energy = note_energy( w, dt, scratch );
#endif
        soft_work<F> s;
        s.w       = &w;
        s.o       = &o;
        s.threads = threads;
        s.h       = h;
        s.inv_h   = inv_h;
        // The rows hold the impulses of one substep, which the next one starts from, and the world
        // those of the whole step.
        s.share       = 1.0 / n;
        s.soft        = make_soft( hertz, o.tuning.contact_damping, h );
        s.static_soft = make_soft( 2 * hertz, o.tuning.contact_damping / 2, h );
        s.contacts    = group_contacts<F>( w, scratch );
        s.motion      = make_motion( w, scratch );
        each_body( s, pass_begin );
        run_pass( s, pass_prepare, 0, s.contacts.count, least_groups );
        const bool shared = threads != nullptr && threads->of->threads > 1;
        s.joint_soft      = make_soft( o.tuning.joint_rate * inv_h, o.tuning.joint_damping, h );
        s.joints          = make_soft_joints( w, s.motion, h, s.share, shared, scratch );
        for( uint32 i = 0; i < n; ++i ) {
          each_body( s, pass_velocity );
          each_joint( s, pass_warm_joints );
          each_colour( s, pass_warm );
          each_joint( s, pass_push_joints );
          each_colour( s, pass_push );
          each_body( s, pass_pose );
          each_joint( s, pass_relax_joints );
          each_colour( s, pass_relax );
        }
        for( uint32 i = 0; i < o.tuning.restitution_passes; ++i ) {
          each_colour( s, pass_bounce );
        }
        run_pass( s, pass_store, 0, s.contacts.count, least_groups );
        store_joints( w, s.joints, n );
#if STYX_PHYSICS_ENERGY_TOLD
        check_energy( w, energy, dt, false, nullptr, scratch );
#endif
        fill_hits( w, threads );
        scratch.pop( scratch.pos() - mark );
      }
    } // namespace helpers
  } // namespace physics
} // namespace styx
