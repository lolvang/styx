#include "vecmath.h"

#pragma once

namespace styx {
  namespace vecmath {
    struct vec3f;

    struct quatf : public vec_union_f {
      quatf() {}
      quatf( fp32 x, fp32 y, fp32 z, fp32 w );
      quatf( const vec3f &v, fp32 s );
      explicit quatf( fp32 s );
      quatf( const __m128 &d );
      quatf( const __m256d &d );

      quatf &operator=( const quatf &o );
      quatf &operator=( const __m128 &o );
      quatf &operator=( const __m256d &o );
      quatf &operator+=( const quatf &o );
      quatf &operator-=( const quatf &o );
      quatf &operator*=( const quatf &o );
      quatf &operator*=( fp32 o );
      quatf &operator/=( const quatf &o );
      quatf &operator/=( fp32 o );

      __m128  to128() const;
      __m256d to256d() const;

      fp32 operator()( uint32 n );

      // generator functions
      static quatf identity();
      static quatf rotation( const vec3f &unit_axel, fp32 radians );
      static quatf rotation_x( fp32 radians );
      static quatf rotation_y( fp32 radians );
      static quatf rotation_z( fp32 radians );
    };

    // Comparison operators
    bool operator==( const quatf &a, const quatf &b );
    bool operator!=( const quatf &a, const quatf &b );
    bool close( const quatf &a, const quatf &b );

    // Unary operators
    inline quatf operator+( const quatf &v ) { return v; };
    quatf        operator-( const quatf &v );

    // Binary operators
    quatf operator+( const quatf &a, const quatf &b );
    quatf operator-( const quatf &a, const quatf &b );
    quatf operator*( const quatf &a, const quatf &b );
    quatf operator*( const quatf &a, fp32 b );
    quatf operator*( fp32 a, const quatf &b );
    quatf operator/( const quatf &a, fp32 b );

    // operations functions
    fp32  dot( const quatf &a, const quatf &b );
    fp32  len( const quatf &a );
    fp32  len_sqr( const quatf &a );
    quatf norm( const quatf &a );
    quatf clamp( const quatf &a, const quatf &min, const quatf &max );
    quatf emin( const quatf &a, const quatf &b );
    quatf emax( const quatf &a, const quatf &b );
    quatf conj( const quatf &a );
    vec3f rotate( const vec3f &v, const quatf &r );
    quatf sgn( const quatf &a ); // for n in range(4) ret(n) == 1 iff a(n)>=0 else -1
  }                              // namespace vecmath
} // namespace styx
