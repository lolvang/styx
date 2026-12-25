#pragma once
#include "joints.h"
// The soft step, as Box3D has it (Box2D v3's carried to 3D; solver plan, step 2, decision 0.6):
// per step, prepare the rows with anchors, normals and tangents fixed for the step, then
// substeps of integrating velocities, warm starting, one biased pass on normals, integrating
// poses and one relax pass on normals, twist and friction; then restitution and storing the
// impulses. Contacts are springs, joints too (decision 0.7, Box3D's spherical joint).

namespace solver {
  struct soft_options {
    uint32 substeps        = 4;
    fp64   contact_hertz   = 30;
    fp64   contact_damping = 10;
    fp64   push_out        = 3; // m/s, the most a soft contact pushes apart
    fp64   joint_hertz     = 60;
    fp64   joint_damping   = 2;
    // 0: the frequencies above, capped at 1/8 (contacts) and 1/4 (joints) of the substep rate,
    // so they are tuned for 4 substeps at 60 Hz. Else the contacts' frequency is this share of
    // the substep rate and the joints' twice it, whatever the substeps (1/8 keeps 4 substeps'
    // stiffness per substep).
    fp64   hertz_share            = 0;
    fp64   restitution_threshold  = 1; // m/s
    uint32 restitution_iterations = 2;
    bool   warm_start             = true;
    // The overlap a contact keeps: 0 with speculative contacts (they are solved to touching);
    // without them, Box2D v2's slop, so resting shapes stay overlapping and keep their contact.
    bool twist = true; // the twist row; off for an experiment
    // rolling resistance: a torque across the normal bounded by this times mu times the points'
    // normal impulses by their distance from the friction centre (as the twist's); 0 off
    fp64 rolling = 0;
    fp64 slop    = 0;
    // how many pairs are solved at once, in SIMD lanes (soft_wide.h): 0 for one at a time in the
    // order they were found, 1 for one at a time in the lanes' order, 4, or 8 at AVX-512. With
    // rolling, which has no lanes, one at a time unless this is 1
    uint32 lanes = 4;
  };

  // A spring as Box2D makes it from a frequency and a damping ratio for a substep of h.
  struct softness {
    fp64 bias_rate;
    fp64 mass_scale;
    fp64 impulse_scale;
  };

  inline softness make_soft( fp64 hertz, fp64 zeta, fp64 h ) {
    if( hertz == 0 ) {
      return softness{ 0, 1, 0 };
    }
    const fp64 omega = 2 * 3.14159265358979323846 * hertz;
    const fp64 a1    = 2 * zeta + h * omega;
    const fp64 a2    = h * omega * a1;
    const fp64 a3    = 1 / ( 1 + a2 );
    return softness{ omega / a1, a2 * a3, a3 };
  }

  // Per body over the step: its pose at the start, and how far it moved and turned since. The rows
  // read the latter, brought up to date once per substep.
  struct step_state {
    vec3 *start_position;
    quat *start_rotation;
    vec3 *moved;
    quat *turned;
  };
} // namespace solver

#include "soft_wide.h"

namespace solver {
  struct row_point {
    vec3 anchor_a, anchor_b; // from each centre of mass to the point, world, at prepare
    vec3 turn_a, turn_b;     // each anchor x the normal, and that by the body's inverse inertia:
    vec3 spin_a, spin_b;     // the normal's part of the spin, and the spin a unit impulse gives
    fp64 base_separation;    // the separation less the anchors' offset along the normal
    fp64 separation;         // at the bodies' poses now (update_separations)
    fp64 normal_mass;
    fp64 normal_impulse;
    fp64 given;              // the impulses of all substeps so far, and the bounce
    fp64 max_normal_impulse; // for restitution: whether the point pushed
    fp64 relative_velocity;  // along the normal at prepare, for restitution
    fp64 lever;              // its distance from the friction centre, for twist
  };

  struct contact_row {
    uint32    a, b;
    vec3      normal; // from A towards B
    uint32    count;
    row_point p[manifold_point_room];
    fp64      friction, restitution;
    softness  soft;
    // friction at the centre, Box3D's: its tangents, and as a point's per tangent
    vec3 t1, t2;
    vec3 turn_a[2], turn_b[2], spin_a[2], spin_b[2];
    fp64 tangent_mass[2][2]; // the inverse of the 2x2 effective mass
    fp64 friction_impulse[2];
    vec3 twist_a, twist_b; // the spin a unit twist gives
    fp64 twist_mass, twist_impulse;
    fp64 rolling_mass[2];
    vec3 rolling_impulse;
  };

  // A hinge's current angular rows: the two alignment rows' axes (b x p, for B's spin less A's)
  // and values (p . b), and the limit's axis; per axis the spins a unit impulse gives, and mass.
  struct hinge_rows {
    vec3 axis[2];
    fp64 value[2];
    vec3 normal;
    fp64 angle; // 0 without a limit
    vec3 spin_a[3], spin_b[3];
    fp64 mass[3];
  };

  // A symmetric 3 x 3 matrix.
  struct sym3 {
    fp64 xx, xy, xz, yy, yz, zz;
  };

  struct joint_row {
    uint32 a, b;
    vec3   frame_a, frame_b; // anchors from the centres of mass, world, at prepare
    vec3   delta_centre;     // B's centre less A's at prepare
    vec3   impulse;
    // at the bodies' poses now (update_joint): the anchors, the gap and the inverse of the
    // effective mass, and a hinge's rows
    vec3        arm_a, arm_b, gap;
    sym3        mass;
    hinge_rows *rows;
    // a hinge's rows: its joint, the alignment impulses (x, y) and the limits'
    const joint *source;
    vec3         hinge_impulse;
    fp64         lower_impulse, upper_impulse;
    softness     spring; // a soft joint's, at its own frequency
  };

  inline void apply_impulse( body &a, body &b, const vec3 &ra, const vec3 &rb, const vec3 &p ) {
    a.velocity         = a.velocity - p * a.inverse_mass;
    a.angular_velocity = a.angular_velocity - a.inverse_inertia * cross( ra, p );
    b.velocity         = b.velocity + p * b.inverse_mass;
    b.angular_velocity = b.angular_velocity + b.inverse_inertia * cross( rb, p );
  }

  inline vec3 velocity_at( const body &b, const vec3 &r ) {
    return b.velocity + cross( b.angular_velocity, r );
  }

  // B's speed less A's along n at a point, with its anchors' turns.
  inline fp64 speed_along(
    const body &ba, const body &bb, const vec3 &n, const vec3 &turn_a, const vec3 &turn_b
  ) {
    return dot( bb.velocity - ba.velocity, n ) + dot( bb.angular_velocity, turn_b ) -
           dot( ba.angular_velocity, turn_a );
  }

  inline contact_row prepare_contact(
    const world &w, const contact_pair &c, const soft_options &o, const softness &soft,
    const softness &static_soft, fp64 share
  ) {
    const body &ba    = w.bodies[c.a];
    const body &bb    = w.bodies[c.b];
    const fp64  reach = w.contacts.reach;
    contact_row r;
    r.a           = c.a;
    r.b           = c.b;
    r.normal      = -c.m.normal;
    r.count       = c.m.count;
    r.friction    = std::sqrt( ba.friction * bb.friction );
    r.restitution = std::fmax( ba.restitution, bb.restitution );
    r.soft        = ( ba.inverse_mass == 0 || bb.inverse_mass == 0 ) ? static_soft : soft;
    const vec3 n  = r.normal;
    vec3       centre( 0, 0, 0 );
    fp64       weights = 0;
    for( uint32 k = 0; k < r.count; ++k ) {
      const manifold_point &mp = c.m.points[k];
      const vec3            p  = ( mp.point_a + mp.point_b ) * 0.5;
      row_point            &q  = r.p[k];
      q.anchor_a               = p - ba.position;
      q.anchor_b               = p - bb.position;
      q.base_separation        = mp.distance - dot( q.anchor_b - q.anchor_a, n );
      q.turn_a                 = cross( q.anchor_a, n );
      q.turn_b                 = cross( q.anchor_b, n );
      q.spin_a                 = ba.inverse_inertia * q.turn_a;
      q.spin_b                 = bb.inverse_inertia * q.turn_b;
      const fp64 k_n =
        ba.inverse_mass + bb.inverse_mass + dot( q.turn_a, q.spin_a ) + dot( q.turn_b, q.spin_b );
      q.normal_mass        = k_n > 0 ? 1 / k_n : 0;
      q.normal_impulse     = o.warm_start ? c.impulse.normal[k] * share : 0;
      q.max_normal_impulse = 0;
      q.given              = 0;
      q.relative_velocity  = speed_along( ba, bb, n, q.turn_a, q.turn_b );
      q.separation         = mp.distance;
      // Box3D's weight: points far into the speculative band count less
      const fp64 wt = reach > 0 ? std::fmin( std::fmax( 2 - mp.distance / reach, 0.0 ), 1.0 ) : 1;
      centre        = centre + q.anchor_a * wt;
      weights += wt;
    }
    const vec3 centre_a = weights > 0 ? centre / weights : r.p[0].anchor_a;
    const vec3 centre_b = centre_a + ( ba.position - bb.position );
    for( uint32 k = 0; k < r.count; ++k ) {
      const vec3 d = r.p[k].anchor_a - centre_a;
      r.p[k].lever = len( d - n * dot( d, n ) );
    }
    r.t1            = any_perpendicular( n );
    r.t2            = cross( n, r.t1 );
    const vec3 t[2] = { r.t1, r.t2 };
    for( int i = 0; i < 2; ++i ) {
      r.turn_a[i] = cross( centre_a, t[i] );
      r.turn_b[i] = cross( centre_b, t[i] );
      r.spin_a[i] = ba.inverse_inertia * r.turn_a[i];
      r.spin_b[i] = bb.inverse_inertia * r.turn_b[i];
    }
    fp64 kk[2][2];
    for( int i = 0; i < 2; ++i ) {
      for( int j = 0; j < 2; ++j ) {
        kk[i][j] = ( i == j ? ba.inverse_mass + bb.inverse_mass : 0 ) +
                   dot( r.turn_a[i], r.spin_a[j] ) + dot( r.turn_b[i], r.spin_b[j] );
      }
    }
    const fp64 det        = kk[0][0] * kk[1][1] - kk[0][1] * kk[1][0];
    const fp64 id         = det != 0 ? 1 / det : 0;
    r.tangent_mass[0][0]  = kk[1][1] * id;
    r.tangent_mass[0][1]  = -kk[0][1] * id;
    r.tangent_mass[1][0]  = -kk[1][0] * id;
    r.tangent_mass[1][1]  = kk[0][0] * id;
    const vec3 fi         = o.warm_start ? c.impulse.friction * -share : vec3( 0, 0, 0 );
    r.friction_impulse[0] = dot( fi, r.t1 );
    r.friction_impulse[1] = dot( fi, r.t2 );
    r.twist_a             = ba.inverse_inertia * n;
    r.twist_b             = bb.inverse_inertia * n;
    const fp64 kt         = dot( n, r.twist_a ) + dot( n, r.twist_b );
    r.twist_mass          = kt > 0 ? 1 / kt : 0;
    r.twist_impulse       = o.warm_start ? c.impulse.twist * share : 0;
    for( int i = 0; i < 2; ++i ) {
      r.rolling_mass[i] = 0;
      if( o.rolling > 0 ) {
        const fp64 kr =
          dot( t[i], ba.inverse_inertia * t[i] ) + dot( t[i], bb.inverse_inertia * t[i] );
        r.rolling_mass[i] = kr > 0 ? 1 / kr : 0;
      }
    }
    r.rolling_impulse =
      o.warm_start && o.rolling > 0 ? c.impulse.rolling * -share : vec3( 0, 0, 0 );
    return r;
  }

  inline void warm_start_contact( world &w, const contact_row &r, fp64 rolling ) {
    body      &ba = w.bodies[r.a];
    body      &bb = w.bodies[r.b];
    const fp64 f1 = r.friction_impulse[0], f2 = r.friction_impulse[1];
    fp64       push   = 0;
    vec3       spin_a = r.spin_a[0] * f1 + r.spin_a[1] * f2 + r.twist_a * r.twist_impulse;
    vec3       spin_b = r.spin_b[0] * f1 + r.spin_b[1] * f2 + r.twist_b * r.twist_impulse;
    for( uint32 k = 0; k < r.count; ++k ) {
      const row_point &q = r.p[k];
      push += q.normal_impulse;
      spin_a = spin_a + q.spin_a * q.normal_impulse;
      spin_b = spin_b + q.spin_b * q.normal_impulse;
    }
    if( rolling > 0 ) {
      spin_a = spin_a + ba.inverse_inertia * r.rolling_impulse;
      spin_b = spin_b + bb.inverse_inertia * r.rolling_impulse;
    }
    const vec3 p        = r.normal * push + r.t1 * f1 + r.t2 * f2;
    ba.velocity         = ba.velocity - p * ba.inverse_mass;
    bb.velocity         = bb.velocity + p * bb.inverse_mass;
    ba.angular_velocity = ba.angular_velocity - spin_a;
    bb.angular_velocity = bb.angular_velocity + spin_b;
  }

  // The points' separations at the bodies' poses now. The normal is turned back into each body's
  // start instead of every anchor forward.
  inline void update_separations( const step_state &st, contact_row &r ) {
    const fp64 along = dot( st.moved[r.b] - st.moved[r.a], r.normal );
    const vec3 na    = rotate( r.normal, conj( st.turned[r.a] ) );
    const vec3 nb    = rotate( r.normal, conj( st.turned[r.b] ) );
    for( uint32 k = 0; k < r.count; ++k ) {
      row_point &q = r.p[k];
      q.separation = along + dot( q.anchor_b, nb ) - dot( q.anchor_a, na ) + q.base_separation;
    }
  }

  // The normals, with the soft bias (use_bias) or only the speculative one. The points share the
  // normal, so the speed along it is one number and the push on the velocities one sum.
  inline void solve_normals(
    world &w, contact_row &r, fp64 inv_h, fp64 push_out, fp64 slop, bool use_bias
  ) {
    body      &ba    = w.bodies[r.a];
    body      &bb    = w.bodies[r.b];
    const fp64 mass  = ba.inverse_mass + bb.inverse_mass;
    fp64       along = dot( bb.velocity - ba.velocity, r.normal ), push = 0;
    vec3       wa = ba.angular_velocity, wb = bb.angular_velocity;
    for( uint32 k = 0; k < r.count; ++k ) {
      row_point &q    = r.p[k];
      const fp64 s    = q.separation + slop;
      fp64       bias = 0, mass_scale = 1, impulse_scale = 0;
      if( s > 0 ) {
        bias = s * inv_h; // speculative: close the gap this substep, no more
      } else if( use_bias ) {
        bias          = std::fmax( r.soft.bias_rate * s, -push_out );
        mass_scale    = r.soft.mass_scale;
        impulse_scale = r.soft.impulse_scale;
      }
      const fp64 vn = along + ( dot( wb, q.turn_b ) - dot( wa, q.turn_a ) );
      const fp64 impulse =
        -q.normal_mass * mass_scale * ( vn + bias ) - impulse_scale * q.normal_impulse;
      const fp64 total     = std::fmax( q.normal_impulse + impulse, 0.0 );
      const fp64 applied   = total - q.normal_impulse;
      q.normal_impulse     = total;
      q.max_normal_impulse = std::fmax( q.max_normal_impulse, applied );
      along += applied * mass;
      push += applied;
      wa = wa - q.spin_a * applied;
      wb = wb + q.spin_b * applied;
    }
    ba.velocity         = ba.velocity - r.normal * ( push * ba.inverse_mass );
    bb.velocity         = bb.velocity + r.normal * ( push * bb.inverse_mass );
    ba.angular_velocity = wa;
    bb.angular_velocity = wb;
  }

  // Twist, then friction at the centre, each bounded by the normal impulses.
  inline void solve_friction( world &w, contact_row &r, bool twist, fp64 rolling ) {
    body &ba = w.bodies[r.a];
    body &bb = w.bodies[r.b];
    vec3  wa = ba.angular_velocity, wb = bb.angular_velocity;
    fp64  total_normal = 0, total_twist = 0;
    for( uint32 k = 0; k < r.count; ++k ) {
      total_normal += r.p[k].normal_impulse;
      total_twist += r.p[k].normal_impulse * r.p[k].lever;
    }
    if( twist ) {
      const fp64 wn   = dot( wb - wa, r.normal );
      const fp64 most = r.friction * total_twist;
      const fp64 old  = r.twist_impulse;
      r.twist_impulse = std::fmin( std::fmax( old - r.twist_mass * wn, -most ), most );
      const fp64 dt   = r.twist_impulse - old;
      wa              = wa - r.twist_a * dt;
      wb              = wb + r.twist_b * dt;
    }
    if( rolling > 0 ) {
      const vec3 dw   = wb - wa;
      const vec3 old  = r.rolling_impulse;
      vec3       next = old - r.t1 * ( r.rolling_mass[0] * dot( dw, r.t1 ) ) -
                        r.t2 * ( r.rolling_mass[1] * dot( dw, r.t2 ) );
      const fp64 most = rolling * r.friction * total_twist;
      const fp64 l    = len( next );
      if( l > most ) {
        next = next * ( most / l );
      }
      r.rolling_impulse = next;
      const vec3 dr     = next - old;
      wa                = wa - ba.inverse_inertia * dr;
      wb                = wb + bb.inverse_inertia * dr;
    }
    {
      const vec3 dv   = bb.velocity - ba.velocity;
      const fp64 v1   = dot( dv, r.t1 ) + ( dot( wb, r.turn_b[0] ) - dot( wa, r.turn_a[0] ) );
      const fp64 v2   = dot( dv, r.t2 ) + ( dot( wb, r.turn_b[1] ) - dot( wa, r.turn_a[1] ) );
      const fp64 old1 = r.friction_impulse[0], old2 = r.friction_impulse[1];
      fp64       f1   = old1 - ( r.tangent_mass[0][0] * v1 + r.tangent_mass[0][1] * v2 );
      fp64       f2   = old2 - ( r.tangent_mass[1][0] * v1 + r.tangent_mass[1][1] * v2 );
      const fp64 most = r.friction * total_normal;
      const fp64 l    = std::sqrt( f1 * f1 + f2 * f2 );
      if( l > most ) {
        f1 = f1 / l * most;
        f2 = f2 / l * most;
      }
      r.friction_impulse[0] = f1;
      r.friction_impulse[1] = f2;
      const fp64 d1 = f1 - old1, d2 = f2 - old2;
      const vec3 p        = r.t1 * d1 + r.t2 * d2;
      ba.velocity         = ba.velocity - p * ba.inverse_mass;
      bb.velocity         = bb.velocity + p * bb.inverse_mass;
      ba.angular_velocity = wa - ( r.spin_a[0] * d1 + r.spin_a[1] * d2 );
      bb.angular_velocity = wb + ( r.spin_b[0] * d1 + r.spin_b[1] * d2 );
    }
  }

  inline void solve_restitution( world &w, contact_row &r, fp64 threshold ) {
    if( r.restitution == 0 ) {
      return;
    }
    body &ba = w.bodies[r.a];
    body &bb = w.bodies[r.b];
    for( uint32 k = 0; k < r.count; ++k ) {
      row_point &q = r.p[k];
      if( q.relative_velocity > -threshold || q.max_normal_impulse == 0 ) {
        continue;
      }
      const fp64 vn        = speed_along( ba, bb, r.normal, q.turn_a, q.turn_b );
      const fp64 impulse   = -q.normal_mass * ( vn + r.restitution * q.relative_velocity );
      const fp64 total     = std::fmax( q.normal_impulse + impulse, 0.0 );
      const fp64 applied   = total - q.normal_impulse;
      q.normal_impulse     = total;
      q.max_normal_impulse = std::fmax( q.max_normal_impulse, applied );
      q.given += applied;
      apply_impulse( ba, bb, q.anchor_a, q.anchor_b, r.normal * applied );
    }
  }

  inline joint_row prepare_joint(
    const world &w, const joint &j, const soft_options &o, fp64 share
  ) {
    const body &ba = w.bodies[j.a];
    const body &bb = w.bodies[j.b];
    joint_row   r;
    r.a             = j.a;
    r.b             = j.b;
    r.frame_a       = rotate( j.local_a, ba.rotation );
    r.frame_b       = rotate( j.local_b, bb.rotation );
    r.delta_centre  = bb.position - ba.position;
    r.impulse       = o.warm_start ? j.impulse.force * -share : vec3( 0, 0, 0 );
    r.source        = &j;
    r.hinge_impulse = o.warm_start && j.hinge ?
                        vec3( j.impulse.align[0], j.impulse.align[1], 0 ) * -share :
                        vec3( 0, 0, 0 );
    r.lower_impulse = o.warm_start && j.limit ? std::fmax( -j.impulse.limit * share, 0.0 ) : 0;
    r.upper_impulse = o.warm_start && j.limit ? std::fmax( j.impulse.limit * share, 0.0 ) : 0;
    return r;
  }

  inline hinge_rows hinge_rows_of( const world &w, const joint &j ) {
    hinge_rows  r;
    const body &ba = w.bodies[j.a];
    const body &bb = w.bodies[j.b];
    const vec3  b  = rotate( j.axis_b, bb.rotation );
    for( int i = 0; i < 2; ++i ) {
      const vec3 p = rotate( j.perp_a[i], ba.rotation );
      r.axis[i]    = cross( b, p );
      r.value[i]   = dot( p, b );
    }
    r.normal = rotate( j.axis_a, ba.rotation );
    r.angle  = j.limit ? hinge_angle( w, j ) : 0;
    for( int i = 0; i < 3; ++i ) {
      const vec3 &ax = i < 2 ? r.axis[i] : r.normal;
      r.spin_a[i]    = ba.inverse_inertia * ax;
      r.spin_b[i]    = bb.inverse_inertia * ax;
      const fp64 k   = dot( ax, r.spin_a[i] ) + dot( ax, r.spin_b[i] );
      r.mass[i]      = k > 0 ? 1 / k : 0;
    }
    return r;
  }

  // A hinge's alignment rows and limits, soft as the joint (use_bias) or not, the limits
  // speculative while short of their bound.
  inline void solve_hinge(
    world &w, joint_row &r, const softness &soft, fp64 inv_h, bool use_bias
  ) {
    const joint      &j          = *r.source;
    body             &ba         = w.bodies[r.a];
    body             &bb         = w.bodies[r.b];
    const hinge_rows &h          = *r.rows;
    fp64              mass_scale = 1, impulse_scale = 0, rate = 0;
    if( use_bias ) {
      mass_scale    = soft.mass_scale;
      impulse_scale = soft.impulse_scale;
      rate          = soft.bias_rate;
    }
    fp64 *carried[2] = { &r.hinge_impulse.x, &r.hinge_impulse.y };
    for( int i = 0; i < 2; ++i ) {
      const vec3 &ax   = h.axis[i];
      const fp64  cdot = dot( bb.angular_velocity - ba.angular_velocity, ax );
      const fp64  dl   = h.mass[i] > 0 ? -( cdot + rate * h.value[i] ) * h.mass[i] * mass_scale -
                                           impulse_scale * *carried[i] :
                                         0;
      *carried[i] += dl;
      ba.angular_velocity = ba.angular_velocity - h.spin_a[i] * dl;
      bb.angular_velocity = bb.angular_velocity + h.spin_b[i] * dl;
    }
    if( !j.limit ) {
      return;
    }
    for( int side = 0; side < 2; ++side ) {
      const fp64 sign = side == 0 ? 1 : -1;
      const fp64 c    = side == 0 ? h.angle - j.lower : j.upper - h.angle;
      fp64      &held = side == 0 ? r.lower_impulse : r.upper_impulse;
      fp64       bias = 0, ms = 1, is = 0;
      if( c > 0 ) {
        bias = c * inv_h;
      } else if( use_bias ) {
        bias = rate * c;
        ms   = mass_scale;
        is   = impulse_scale;
      }
      const fp64 cdot     = sign * dot( bb.angular_velocity - ba.angular_velocity, h.normal );
      const fp64 dl       = h.mass[2] > 0 ? -( cdot + bias ) * h.mass[2] * ms - is * held : 0;
      const fp64 total    = std::fmax( held + dl, 0.0 );
      const fp64 turn     = sign * ( total - held );
      ba.angular_velocity = ba.angular_velocity - h.spin_a[2] * turn;
      bb.angular_velocity = bb.angular_velocity + h.spin_b[2] * turn;
      held                = total;
    }
  }

  // Adds to k what a unit force at the arm r from a body with this inverse inertia moves the point
  // by its turning: the columns are r x (inertia (e x r)) for each axis e.
  inline void add_arm( sym3 &k, const mat3 &inertia, const vec3 &r ) {
    const vec3 x( 0, r.z, -r.y ), y( -r.z, 0, r.x ), z( r.y, -r.x, 0 ); // r x each axis
    const vec3 ix = inertia * x, iy = inertia * y, iz = inertia * z;
    k.xx += dot( x, ix );
    k.xy += dot( x, iy );
    k.xz += dot( x, iz );
    k.yy += dot( y, iy );
    k.yz += dot( y, iz );
    k.zz += dot( z, iz );
  }

  inline sym3 inverse( const sym3 &k ) {
    const fp64 a = k.yy * k.zz - k.yz * k.yz, b = k.xz * k.yz - k.xy * k.zz;
    const fp64 c = k.xy * k.yz - k.xz * k.yy, d = 1 / ( k.xx * a + k.xy * b + k.xz * c );
    return sym3{
      a * d,
      b * d,
      c * d,
      ( k.xx * k.zz - k.xz * k.xz ) * d,
      ( k.xy * k.xz - k.xx * k.yz ) * d,
      ( k.xx * k.yy - k.xy * k.xy ) * d
    };
  }

  inline vec3 mul( const sym3 &m, const vec3 &v ) {
    return vec3(
      m.xx * v.x + m.xy * v.y + m.xz * v.z, m.xy * v.x + m.yy * v.y + m.yz * v.z,
      m.xz * v.x + m.yz * v.y + m.zz * v.z
    );
  }

  // What the joint's rows read of the bodies' poses. A substep's relax pass and the next one's
  // warm start and biased pass see the same poses, so this runs once for them.
  inline void update_joint( const world &w, const step_state &st, joint_row &r ) {
    const body &ba = w.bodies[r.a];
    const body &bb = w.bodies[r.b];
    const fp64  m  = ba.inverse_mass + bb.inverse_mass;
    r.arm_a        = rotate( r.frame_a, st.turned[r.a] );
    r.arm_b        = rotate( r.frame_b, st.turned[r.b] );
    r.gap          = ( st.moved[r.b] - st.moved[r.a] ) + ( r.arm_b - r.arm_a ) + r.delta_centre;
    sym3 k         = { m, 0, 0, m, 0, m };
    add_arm( k, ba.inverse_inertia, r.arm_a );
    add_arm( k, bb.inverse_inertia, r.arm_b );
    r.mass = inverse( k );
    if( r.rows != nullptr ) {
      *r.rows = hinge_rows_of( w, *r.source );
    }
  }

  inline void warm_start_joint( world &w, const joint_row &r ) {
    body &ba = w.bodies[r.a];
    body &bb = w.bodies[r.b];
    apply_impulse( ba, bb, r.arm_a, r.arm_b, r.impulse );
    if( r.rows != nullptr ) {
      const hinge_rows &h = *r.rows;
      const fp64 l[3] = { r.hinge_impulse.x, r.hinge_impulse.y, r.lower_impulse - r.upper_impulse };
      for( int i = 0; i < 3; ++i ) {
        ba.angular_velocity = ba.angular_velocity - h.spin_a[i] * l[i];
        bb.angular_velocity = bb.angular_velocity + h.spin_b[i] * l[i];
      }
    }
  }

  // A spring (hertz above 0) is soft at its own frequency, and solved in the biased pass only:
  // the relax pass must not remove its stretch, and solving it there as well (Box2D's spring
  // joints do) doubles the soft constraint's damping (an undamped 1 Hz spring keeps 85% of its
  // swing per period against 92%, implicit Euler's at the substep).
  inline void solve_joint( world &w, joint_row &r, const softness &joint_soft, bool use_bias_in ) {
    const bool      is_spring = r.source->hertz > 0;
    const softness &soft      = is_spring ? r.spring : joint_soft;
    const bool      use_bias  = use_bias_in || is_spring;
    if( is_spring && !use_bias_in ) {
      return;
    }
    body &ba = w.bodies[r.a];
    body &bb = w.bodies[r.b];
    vec3  bias( 0, 0, 0 );
    fp64  mass_scale = 1, impulse_scale = 0;
    if( use_bias ) {
      bias          = r.gap * soft.bias_rate;
      mass_scale    = soft.mass_scale;
      impulse_scale = soft.impulse_scale;
    }
    const vec3 cdot    = velocity_at( bb, r.arm_b ) - velocity_at( ba, r.arm_a );
    const vec3 b       = mul( r.mass, cdot + bias );
    const vec3 impulse = -b * mass_scale - r.impulse * impulse_scale;
    r.impulse          = r.impulse + impulse;
    apply_impulse( ba, bb, r.arm_a, r.arm_b, impulse );
  }

  // The step's contacts, one at a time or in lanes; only the kind `lanes` says is filled.
  struct soft_contacts {
    uint32               lanes;
    contact_row         *rows;
    uint32              *source; // each row's pair
    uint32               count;
    wide_contacts<f64x4> four;
#if defined( VECMATH_HAS_AVX512 )
    wide_contacts<f64x8> eight;
#endif
  };

  // Only rows with a body to move (not between statics or asleep bodies, sleep.h).
  inline soft_contacts prepare_contacts(
    world &w, const soft_options &o, const softness &soft, const softness &static_soft, fp64 share,
    mem::arena_ref scratch
  ) {
    const contact_set &cs = w.contacts;
    soft_contacts      out;
    out.lanes  = o.rolling > 0 && o.lanes != 1 ? 0 : std::min( o.lanes, most_lanes );
    out.source = scratch.push_array<uint32>( cs.count + 1 );
    out.count  = 0;
    out.rows   = nullptr;
    for( uint32 c = 0; c < cs.count; ++c ) {
      if( !both_fixed( w, cs.items[c].a, cs.items[c].b ) ) {
        out.source[out.count++] = c;
      }
    }
    if( out.lanes == 1 ) {
      const coloured_pairs by      = colour_pairs( w, out.source, out.count, scratch );
      uint32              *ordered = scratch.push_array<uint32>( out.count + 1 );
      for( uint32 i = 0; i < out.count; ++i ) {
        ordered[i] = out.source[by.order[i]];
      }
      out.source = ordered;
      out.lanes  = 0;
    }
    switch( out.lanes ) {
      case 0: {
        out.rows = scratch.push_array<contact_row>( out.count + 1 );
        for( uint32 i = 0; i < out.count; ++i ) {
          out.rows[i] = prepare_contact( w, cs.items[out.source[i]], o, soft, static_soft, share );
        }
      } break;
#if defined( VECMATH_HAS_AVX512 )
      case 8: {
        out.eight = make_wide_contacts<f64x8>(
          w, out.source, out.count, o, soft, static_soft, share, scratch
        );
      } break;
#endif
      default: {
        out.lanes = 4;
        out.four  = make_wide_contacts<f64x4>(
          w, out.source, out.count, o, soft, static_soft, share, scratch
        );
      } break;
    }
    return out;
  }

  inline void warm_start_contacts( world &w, const soft_contacts &c, const soft_options &o ) {
    switch( c.lanes ) {
      case 0: {
        for( uint32 i = 0; i < c.count; ++i ) {
          warm_start_contact( w, c.rows[i], o.rolling );
        }
      } break;
#if defined( VECMATH_HAS_AVX512 )
      case 8: {
        warm_start_wide( c.eight );
      } break;
#endif
      default: {
        warm_start_wide( c.four );
      } break;
    }
  }

  // The substep's first pass: the normals with the soft bias.
  inline void push_contacts( world &w, soft_contacts &c, fp64 inv_h, const soft_options &o ) {
    switch( c.lanes ) {
      case 0: {
        for( uint32 i = 0; i < c.count; ++i ) {
          solve_normals( w, c.rows[i], inv_h, o.push_out, o.slop, true );
        }
      } break;
#if defined( VECMATH_HAS_AVX512 )
      case 8: {
        push_wide( c.eight, inv_h, o );
      } break;
#endif
      default: {
        push_wide( c.four, inv_h, o );
      } break;
    }
  }

  // Its second: the normals at the poses now without the bias, then the friction.
  inline void relax_contacts(
    world &w, const step_state &st, soft_contacts &c, fp64 inv_h, const soft_options &o
  ) {
    switch( c.lanes ) {
      case 0: {
        for( uint32 i = 0; i < c.count; ++i ) {
          contact_row &r = c.rows[i];
          update_separations( st, r );
          solve_normals( w, r, inv_h, o.push_out, o.slop, false );
          solve_friction( w, r, o.twist, o.rolling );
          for( uint32 k = 0; k < r.count; ++k ) {
            r.p[k].given += r.p[k].normal_impulse;
          }
        }
      } break;
#if defined( VECMATH_HAS_AVX512 )
      case 8: {
        relax_wide( st, c.eight, inv_h, o );
      } break;
#endif
      default: {
        relax_wide( st, c.four, inv_h, o );
      } break;
    }
  }

  inline void bounce_contacts( world &w, soft_contacts &c, const soft_options &o ) {
    switch( c.lanes ) {
      case 0: {
        for( uint32 i = 0; i < c.count; ++i ) {
          solve_restitution( w, c.rows[i], o.restitution_threshold );
        }
      } break;
#if defined( VECMATH_HAS_AVX512 )
      case 8: {
        bounce_wide( c.eight, o );
      } break;
#endif
      default: {
        bounce_wide( c.four, o );
      } break;
    }
  }

  // The impulses back to the world's pairs, times the substeps n.
  inline void store_contacts( world &w, const soft_contacts &c, fp64 n ) {
    switch( c.lanes ) {
      case 0: {
        for( uint32 i = 0; i < c.count; ++i ) {
          const contact_row &r  = c.rows[i];
          contact_impulse   &to = w.contacts.items[c.source[i]].impulse;
          for( uint32 k = 0; k < r.count; ++k ) {
            to.normal[k] = r.p[k].normal_impulse * n;
            to.given[k]  = r.p[k].given;
          }
          to.friction = ( r.t1 * r.friction_impulse[0] + r.t2 * r.friction_impulse[1] ) * -n;
          to.twist    = r.twist_impulse * n;
          to.rolling  = r.rolling_impulse * -n;
        }
      } break;
#if defined( VECMATH_HAS_AVX512 )
      case 8: {
        store_wide( w, c.eight, n );
      } break;
#endif
      default: {
        store_wide( w, c.four, n );
      } break;
    }
  }

  // One step of dt over the world, its contacts and joints; the contacts' and joints' impulses
  // are stored back for the next step. Rows and deltas in scratch, given back after.
  inline void soft_step( world &w, fp64 dt, const soft_options &o, mem::arena_ref scratch ) {
    joint_set   &js   = w.joints;
    const usize  mark = scratch.pos();
    const uint32 n    = o.substeps;
    const fp64   h = dt / n, inv_h = 1 / h;
    // a row holds the impulse of one substep, its warm start; the world the whole step's
    const fp64 share = 1.0 / n;
    update_inertia( w );
    fp64 contact_hertz = std::fmin( o.contact_hertz, 0.125 * inv_h );
    fp64 joint_hertz   = std::fmin( o.joint_hertz, 0.25 * inv_h );
    if( o.hertz_share > 0 ) {
      contact_hertz = o.hertz_share * inv_h;
      joint_hertz   = 2 * o.hertz_share * inv_h;
    }
    const softness soft        = make_soft( contact_hertz, o.contact_damping, h );
    const softness static_soft = make_soft( 2 * contact_hertz, o.contact_damping / 2, h );
    const softness joint_soft  = make_soft( joint_hertz, o.joint_damping, h );
    joint_row     *jrows       = scratch.push_array<joint_row>( js.count + 1 );
    // only rows with a body to move; jsource maps each back to its joint
    soft_contacts contacts = prepare_contacts( w, o, soft, static_soft, share, scratch );
    uint32       *jsource  = scratch.push_array<uint32>( js.count + 1 );
    uint32        jc       = 0;
    for( uint32 c = 0; c < js.count; ++c ) {
      if( both_fixed( w, js.items[c].a, js.items[c].b ) ) {
        continue;
      }
      jsource[jc]      = c;
      jrows[jc]        = prepare_joint( w, js.items[c], o, share );
      jrows[jc].spring = make_soft( js.items[c].hertz, js.items[c].damping_ratio, h );
      jrows[jc].rows   = js.items[c].hinge ? scratch.push_array<hinge_rows>( 1 ) : nullptr;
      ++jc;
    }
    step_state st;
    st.start_position = scratch.push_array<vec3>( w.count );
    st.start_rotation = scratch.push_array<quat>( w.count );
    // one more than the bodies: the empty lanes' (soft_wide.h), which never moves
    st.moved           = scratch.push_array<vec3>( w.count + 1 );
    st.turned          = scratch.push_array<quat>( w.count + 1 );
    st.moved[w.count]  = vec3( 0, 0, 0 );
    st.turned[w.count] = quat::identity();
    for( uint32 i = 0; i < w.count; ++i ) {
      st.start_position[i] = w.bodies[i].position;
      st.start_rotation[i] = w.bodies[i].rotation;
      st.moved[i]          = vec3( 0, 0, 0 );
      st.turned[i]         = quat::identity();
    }
    for( uint32 i = 0; i < jc; ++i ) {
      update_joint( w, st, jrows[i] );
    }
    for( uint32 s = 0; s < n; ++s ) {
      integrate_velocities( w, h );
      for( uint32 i = 0; i < jc; ++i ) {
        warm_start_joint( w, jrows[i] );
      }
      warm_start_contacts( w, contacts, o );
      for( uint32 i = 0; i < jc; ++i ) {
        solve_joint( w, jrows[i], joint_soft, true );
        if( jrows[i].source->hinge ) {
          solve_hinge( w, jrows[i], joint_soft, inv_h, true );
        }
      }
      push_contacts( w, contacts, inv_h, o );
      integrate_poses( w, h );
      for( uint32 i = 0; i < w.count; ++i ) {
        const body &b = w.bodies[i];
        if( b.inverse_mass > 0 ) {
          st.moved[i]  = b.position - st.start_position[i];
          st.turned[i] = b.rotation * conj( st.start_rotation[i] );
        }
      }
      for( uint32 i = 0; i < jc; ++i ) {
        update_joint( w, st, jrows[i] );
        solve_joint( w, jrows[i], joint_soft, false );
        if( jrows[i].source->hinge ) {
          solve_hinge( w, jrows[i], joint_soft, inv_h, false );
        }
      }
      relax_contacts( w, st, contacts, inv_h, o );
    }
    for( uint32 it = 0; it < o.restitution_iterations; ++it ) {
      bounce_contacts( w, contacts, o );
    }
    store_contacts( w, contacts, n );
    for( uint32 i = 0; i < jc; ++i ) {
      const joint_row &r  = jrows[i];
      joint_impulse   &to = js.items[jsource[i]].impulse;
      to.force            = r.impulse * -fp64( n );
      to.align[0]         = r.hinge_impulse.x * -fp64( n );
      to.align[1]         = r.hinge_impulse.y * -fp64( n );
      to.limit            = ( r.upper_impulse - r.lower_impulse ) * n;
    }
    scratch.pop( scratch.pos() - mark );
  }
} // namespace solver
