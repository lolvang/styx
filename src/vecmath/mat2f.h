#pragma once
#include "vecmath.h"
namespace styx {
  namespace vecmath {
    struct mat2f {
      vec_union_f _r[2];

      mat2f() {}
      explicit mat2f( fp32 s );

      mat2f( fp32 m00, fp32 m01, fp32 m10, fp32 m11 );

      mat2f( const vec2f &r0, const vec2f &r1 );
      mat2f( const __m128 &r0, const __m128 &r1 );
      mat2f( const __m256d &r0, const __m256d &r1 );

      mat2f &operator=( const mat2f &o );
      mat2f &operator+=( const mat2f &o );
      mat2f &operator-=( const mat2f &o );
      mat2f &operator*=( const mat2f &o );
      mat2f &operator*=( fp32 o );
      mat2f &operator/=( fp32 o );

      vec2f &operator()( uint32 n ); // row as vec
      fp32 & operator()( uint32 row, uint32 col );

      static mat2f identity();
    };

    bool operator==( const mat2f &a, const mat2f &b );
    bool operator!=( const mat2f &a, const mat2f &b );
    bool close( const mat2f &a, const mat2f &b );

    mat2f operator+( const mat2f &a, const mat2f &b ); // element-wise add
    mat2f operator-( const mat2f &a, const mat2f &b ); // element-wise subtract
    mat2f operator*( const mat2f &a, const mat2f &b ); // matrix multiplication
    vec2  operator*( const vec2 &v, const mat2f &m );  // row-vector * matrix mul
    vec2  operator*( const mat2f &m, const vec2 &v );  // matrix * columnt vector mul
    mat2f operator*( const mat2f &m, const fp32 v );   // elemtwise multiplication by scalar
    mat2f operator*( const fp32 v, const mat2f &m );   // elemtwise multiplication by scalar
    mat2f operator/( const mat2f &m, const fp32 &s );  // elementwise division by scalar

    mat2f transpose( const mat2f &m );
    fp32  determinant( const mat2f &m );
    mat2f inverse( const mat2f &m );
    mat2f per_elem_mul( const mat2f &a, const mat2f &b );

  } // namespace vecmath
} // namespace styx
