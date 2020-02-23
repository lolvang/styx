#pragma once
#include "vecmath.h"
namespace styx {
  namespace vecmath {
    struct mat3f {
      vec_union_f _r[3];

      mat3f() {}
      explicit mat3f( fp32 s );
      // clang-format off
      mat3f(
        fp32 m00, fp32 m01, fp32 m02,
        fp32 m10, fp32 m11, fp32 m12,
        fp32 m20, fp32 m21, fp32 m22
      );
      // clang-format on
      mat3f( const vec3f &r0, const vec3f &r1, const vec3f &r2 );
      mat3f( const __m128 &r0, const __m128 &r1, const __m128 &r2 );
      mat3f( const __m256d &r0, const __m256d &r1, const __m256d &r2 );

      mat3f &operator=( const mat3f &o );
      mat3f &operator+=( const mat3f &o );
      mat3f &operator-=( const mat3f &o );
      mat3f &operator*=( const mat3f &o );
      mat3f &operator*=( fp32 o );
      mat3f &operator/=( fp32 o );

      vec3f &operator()( uint32 n ); // row as vec3
      fp32 & operator()( uint32 row, uint32 col );

      static mat3f identity();
    };

    bool operator==( const mat3f &a, const mat3f &b );
    bool operator!=( const mat3f &a, const mat3f &b );
    bool close( const mat3f &a, const mat3f &b );

    mat3f operator+( const mat3f &a, const mat3f &b ); // element-wise add
    mat3f operator-( const mat3f &a, const mat3f &b ); // element-wise subtract
    mat3f operator*( const mat3f &a, const mat3f &b ); // matrix multiplication
    vec3f operator*( const vec3f &v, const mat3f &m ); // row-vector * matrix mul
    mat3f operator*( const mat3f &m, const fp32 v );   // elemtwise multiplication by scalar
    mat3f operator*( const fp32 v, const mat3f &m );   // elemtwise multiplication by scalar
    vec3f operator*( const mat3f &m, const vec3f &v ); // matrix * columnt vector mul

    mat3f operator/( const mat3f &m, const fp32 &s ); // elementwise division by scalar

    mat3f transpose( const mat3f &m );
    fp32  determinant( const mat3f &m );
    mat3f inverse( const mat3f &m );
    mat3f per_elem_mul( const mat3f &a, const mat3f &b );

  } // namespace vecmath
} // namespace styx
