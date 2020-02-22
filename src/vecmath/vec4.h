#include "vecmath.h"

#pragma once

namespace styx {
  namespace vecmath {
    struct vec4 : public vec_union {
      vec4() {}
      vec4( fp64 x, fp64 y, fp64 z, fp64 w );
      explicit vec4( fp64 v );
      vec4( const __m128 &d );
      vec4( const __m256d &d );

      vec4 &operator=( const vec4 &o );
      vec4 &operator=( const __m128 &o );
      vec4 &operator=( const __m256d &o );
      vec4 &operator+=( const vec4 &o );
      vec4 &operator+=( const fp64 v );
      vec4 &operator-=( const vec4 &o );
      vec4 &operator-=( const fp64 v );
      vec4 &operator*=( const vec4 &o );
      vec4 &operator*=( fp64 o );
      vec4 &operator/=( const vec4 &o );
      vec4 &operator/=( fp64 o );

      __m128  to128() const;
      __m256d to256d() const;

      fp64 operator()( uint32 n );

      /*
      fp64 x() const;
      fp64 y() const;
      fp64 z() const;
      fp64 w() const;

      void x( fp64 s );
      void y( fp64 s );
      void z( fp64 s );
      void w( fp64 s );
      */
    };

    // Comparison operators
    bool operator==( const vec4 &a, const vec4 &b );
    bool operator!=( const vec4 &a, const vec4 &b );
    bool close( const vec3f &a, const vec3f &b );

    // Unary operators
    inline vec4 operator+( const vec4 &v ) { return v; };
    vec4        operator-( const vec4 &v );

    // Binary operators
    vec4 operator+( const vec4 &a, const vec4 &b );
    vec4 operator+( const vec4 &v, const fp64 s );
    vec4 operator+( const fp64 s, const vec4 &v );
    vec4 operator-( const vec4 &a, const vec4 &b );
    vec4 operator-( const vec4 &v, const fp64 s );
    vec4 operator-( const fp64 s, const vec4 &v );
    vec4 operator*( const vec4 &a, const vec4 &b );
    vec4 operator*( const vec4 &v, const fp64 s );
    vec4 operator*( const fp64 s, const vec4 &v );
    vec4 operator/( const vec4 &a, const vec4 &b );
    vec4 operator/( const vec4 &v, const fp64 s );
    vec4 operator/( const fp64 s, const vec4 &v );

    fp64 dot( const vec4 &a, const vec4 &b );
    fp64 len( const vec4 &a );
    fp64 len_sqr( const vec4 &a );
    vec4 norm( const vec4 &v );
    vec4 clamp( const vec4 &a, const vec4 &min, const vec4 &max );
    vec4 emin( const vec4 &a, const vec4 &b );
    vec4 emax( const vec4 &a, const vec4 &b );
    vec4 sgn( const vec4 &a ); // for n in range(4) ret(n) == 1 iff a(n)>=0 else -1

  } // namespace vecmath
} // namespace styx