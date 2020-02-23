#pragma once
#include "vecmath.h"
namespace styx {
  namespace vecmath {
    struct mat3 {
      vec_union _r[3];

      mat3() {}
      explicit mat3( fp64 s );
      // clang-format off
      mat3(
        fp64 m00, fp64 m01, fp64 m02,
        fp64 m10, fp64 m11, fp64 m12,
        fp64 m20, fp64 m21, fp64 m22
      );
      // clang-format on
      mat3( const vec3 &r0, const vec3 &r1, const vec3 &r2 );
      mat3( const __m128 &r0, const __m128 &r1, const __m128 &r2 );
      mat3( const __m256d &r0, const __m256d &r1, const __m256d &r2 );

      mat3 &operator=( const mat3 &o );
      mat3 &operator+=( const mat3 &o );
      mat3 &operator-=( const mat3 &o );
      mat3 &operator*=( const mat3 &o );
      mat3 &operator*=( fp64 o );
      mat3 &operator/=( fp64 o );

      vec3 &operator()( uint32 n ); // row as vec3
      fp64 &operator()( uint32 row, uint32 col );

      static mat3 identity();
    };

    bool operator==( const mat3 &a, const mat3 &b );
    bool operator!=( const mat3 &a, const mat3 &b );
    bool close( const mat3 &a, const mat3 &b );

    mat3 operator+( const mat3 &a, const mat3 &b ); // element-wise add
    mat3 operator-( const mat3 &a, const mat3 &b ); // element-wise subtract
    mat3 operator*( const mat3 &a, const mat3 &b ); // matrix multiplication
    vec3 operator*( const vec3 &v, const mat3 &m ); // row-vector * matrix mul
    vec3 operator*( const mat3 &m, const vec3 &v ); // matrix * columnt vector mul
    mat3 operator*( const mat3 &m, const fp64 v );  // elemtwise multiplication by scalar
    mat3 operator*( const fp64 v, const mat3 &m );  // elemtwise multiplication by scalar
    mat3 operator/( const mat3 &m, const fp64 &s ); // elementwise division by scalar

    mat3 transpose( const mat3 &m );
    fp64 determinant( const mat3 &m );
    mat3 inverse( const mat3 &m );
    mat3 per_elem_mul( const mat3 &a, const mat3 &b );

  } // namespace vecmath
} // namespace styx
