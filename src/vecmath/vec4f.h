#include "vecmath.h"

#pragma once

namespace styx {
  namespace vecmath {
    struct vec4f : public vec_union_f {
      vec4f() {}
      vec4f( fp32 x, fp32 y, fp32 z, fp32 w );
      explicit vec4f( fp32 s );
      vec4f( const __m128 &d );
      vec4f( const __m256d &d );

      vec4f &operator=( const vec4f &o );
      vec4f &operator=( const __m128 &o );
      vec4f &operator=( const __m256d &o );
      vec4f &operator+=( const vec4f &o );
      vec4f &operator+=( const fp32 s );
      vec4f &operator-=( const vec4f &o );
      vec4f &operator-=( const fp32 s );
      vec4f &operator*=( const vec4f &o );
      vec4f &operator*=( fp32 o );
      vec4f &operator/=( const vec4f &o );
      vec4f &operator/=( fp32 o );

      __m128  to128() const;
      __m256d to256d() const;

      fp32 operator()( uint32 n );
    };

    // Comparison operators
    bool operator==( const vec4f &a, const vec4f &b );
    bool operator!=( const vec4f &a, const vec4f &b );
    bool close( const vec3f &a, const vec3f &b );

    // Unary operators
    inline vec4f operator+( const vec4f &v ) { return v; };
    vec4f        operator-( const vec4f &v );

    // Binary operators
    vec4f operator+( const vec4f &a, const vec4f &b );
    vec4f operator+( const vec4f &v, const fp32 s );
    vec4f operator+( const fp32 s, const vec4f &v );
    vec4f operator-( const vec4f &a, const vec4f &b );
    vec4f operator-( const vec4f &v, const fp32 s );
    vec4f operator-( const fp32 s, const vec4f &v );
    vec4f operator*( const vec4f &a, const vec4f &b );
    vec4f operator*( const vec4f &v, const fp32 s );
    vec4f operator*( const fp32 s, const vec4f &v );
    vec4f operator/( const vec4f &a, const vec4f &b );
    vec4f operator/( const vec4f &v, const fp32 s );
    vec4f operator/( const fp32 s, const vec4f &v );

    fp32  dot( const vec4f &a, const vec4f &b );
    fp32  len( const vec4f &a );
    fp32  len_sqr( const vec4f &a );
    vec4f norm( const vec4f &v );
    vec4f clamp( const vec4f &a, const vec4f &min, const vec4f &max );
    vec4f emin( const vec4f &a, const vec4f &b );
    vec4f emax( const vec4f &a, const vec4f &b );
    vec4f sgn( const vec4f &a ); // for n in range(4) ret(n) == 1 iff a(n)>=0 else -1

  } // namespace vecmath
} // namespace styx
