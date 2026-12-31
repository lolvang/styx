#pragma once

// Operations on vec3, quat and quatf that are the same at every level, written with the level's
// own. The angles go through styx's atan2 and sin_cos, not the C library's, whose last bits differ
// between compilers and machines.

namespace styx {
  inline bool is_finite( const vec3 &v ) {
    return std::isfinite( v.x ) && std::isfinite( v.y ) && std::isfinite( v.z );
  }

  inline vec3 clamp_len( const vec3 &v, fp64 most ) {
    const fp64 l2 = dot( v, v );
    return l2 > most * most ? v * ( most / std::sqrt( l2 ) ) : v;
  }

  inline vec3 rotate_between( const vec3 &v, const vec3 &from, const vec3 &to ) {
    const vec3 both = from + to;
    const fp64 d    = 1 + dot( from, to );
    return d > 1e-9 ? v - both * ( dot( v, to ) / d ) : v;
  }

  inline quat nlerp( const quat &a, const quat &b, fp64 along ) {
    const fp64 side = dot( a, b ) < 0 ? -1 : 1; // -b is the same turn as b
    return norm( a * ( 1 - along ) + b * ( side * along ) );
  }

  inline quatf nlerp( const quatf &a, const quatf &b, fp32 along ) {
    const fp32 side = dot( a, b ) < 0 ? -1.0f : 1.0f;
    return norm( a * ( 1 - along ) + b * ( side * along ) );
  }

  inline vec3 rotation_delta( const quat &r, const quat &r0 ) {
    const quat d    = r * conj( r0 );
    const fp64 sign = d.w < 0 ? -1 : 1;
    const vec3 v    = vec3( d.x, d.y, d.z ) * sign;
    const fp64 q    = dot( v, v );
    if( q < 0.02 * 0.02 ) {
      // 2 asin( |v| ) / |v| by its series, to 1e-15: a step turns a body by little
      return v * ( 2 + q * ( 1.0 / 3 + q * ( 3.0 / 20 + q * ( 5.0 / 56 + q * ( 35.0 / 576 ) ) ) ) );
    }
    const fp64 sn = std::sqrt( q );
    return v * ( 2 * atan2( sn, d.w * sign ) / sn );
  }

  inline quat rotation_step( const quat &q, const vec3 &w, fp64 h ) {
    const fp64 a2 = dot( w, w ) * h * h;
    if( a2 < 0.04 * 0.04 ) {
      // sine and cosine of the half angle by their series, to 1e-15
      const fp64 x    = 0.25 * a2;
      const fp64 sine = 0.5 * h * ( 1 - x * ( 1.0 / 6 - x * ( 1.0 / 120 - x * ( 1.0 / 5040 ) ) ) );
      const fp64 cosine = 1 - x * ( 0.5 - x * ( 1.0 / 24 - x * ( 1.0 / 720 ) ) );
      const quat turn   = quat( w * sine, cosine ) * q;
      // both of unit length, so one Newton step from 1 normalises to 1e-15 without a root
      const fp64 off =
        1 - ( turn.x * turn.x + turn.y * turn.y + turn.z * turn.z + turn.w * turn.w );
      return std::fabs( off ) < 1e-8 ? turn * ( 1 + 0.5 * off ) : norm( turn );
    }
    const fp64         a    = std::sqrt( a2 );
    const sincos_res64 half = sin_cos( 0.5 * a );
    return norm( quat( w * ( half.sin / ( a / h ) ), half.cos ) * q );
  }
} // namespace styx
