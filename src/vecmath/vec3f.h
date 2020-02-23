#include "vecmath.h"

#pragma once

namespace styx {
  namespace vecmath {
    struct vec3f : public vec_union_f {
      vec3f() {}
      vec3f( fp32 x, fp32 y, fp32 z );
      explicit vec3f( fp32 s );
      vec3f( const __m128 &d );
      vec3f( const __m256d &d );

      vec3f &operator=( const vec3f &o );
      vec3f &operator=( const __m128 &o );
      vec3f &operator=( const __m256d &o );
      vec3f &operator+=( const vec3f &o );
      vec3f &operator+=( const fp32 s );
      vec3f &operator-=( const vec3f &o );
      vec3f &operator-=( const fp32 s );
      vec3f &operator*=( const vec3f &o );
      vec3f &operator*=( fp32 o );
      vec3f &operator/=( const vec3f &o );
      vec3f &operator/=( fp32 o );

      __m128  to128() const;
      __m256d to256d() const;

      fp32 operator()( uint32 n );
    };

    // Comparison operators
    bool operator==( const vec3f &a, const vec3f &b );
    bool operator!=( const vec3f &a, const vec3f &b );
    bool close( const vec3f &a, const vec3f &b );

    // Unary operators
    inline vec3f operator+( const vec3f &v ) { return v; };
    vec3f        operator-( const vec3f &v );

    // Binary operators
    vec3f operator+( const vec3f &a, const vec3f &b );
    vec3f operator+( const vec3f &v, const fp32 s );
    vec3f operator+( const fp32 s, const vec3f &v );
    vec3f operator-( const vec3f &a, const vec3f &b );
    vec3f operator-( const vec3f &v, const fp32 s );
    vec3f operator-( const fp32 s, const vec3f &v );
    vec3f operator*( const vec3f &a, const vec3f &b );
    vec3f operator*( const vec3f &v, const fp32 s );
    vec3f operator*( const fp32 s, const vec3f &v );
    vec3f operator/( const vec3f &a, const vec3f &b );
    vec3f operator/( const vec3f &v, const fp32 s );
    vec3f operator/( const fp32 s, const vec3f &v );

    fp32  dot( const vec3f &a, const vec3f &b );
    vec3f cross( const vec3f &a, const vec3f &b );
    fp32  len( const vec3f &a );
    fp32  len_sqr( const vec3f &a );
    vec3f norm( const vec3f &v );
    vec3f clamp( const vec3f &a, const vec3f &min, const vec3f &max );
    vec3f emin( const vec3f &a, const vec3f &b );
    vec3f emax( const vec3f &a, const vec3f &b );
    vec3f sgn( const vec3f &a ); // for n in range(3) ret(n) == 1 iff a(n)>=0 else -1

  } // namespace vecmath
} // namespace styx
