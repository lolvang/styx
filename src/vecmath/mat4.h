#pragma once

namespace styx {

  // 64-byte aligned on every level, so each pair of rows fills one cache line: MSVC merges row
  // operations into 64-byte ones at v4, which cost twice as much on matrices 32 bytes off
  // (explorations/mat4_align).
  struct alignas( 64 ) mat4 {
    vec_union _r[4];

    mat4() { VECMATH_CHECK_ALIGN( mat4 ); }
    explicit mat4( fp64 s );
    // clang-format off
    mat4(
      fp64 m00, fp64 m01, fp64 m02, fp64 m03,
      fp64 m10, fp64 m11, fp64 m12, fp64 m13,
      fp64 m20, fp64 m21, fp64 m22, fp64 m23,
      fp64 m30, fp64 m31, fp64 m32, fp64 m33
    );
    // clang-format on
    mat4( const vec4 &r0, const vec4 &r1, const vec4 &r2, const vec4 &r3 );
    mat4( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 );
    explicit mat4(
      const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3
    );

    explicit mat4( const mat4f &m ); // change of precision

    mat4 &operator=( const mat4 &o );
    mat4 &operator+=( const mat4 &o );
    mat4 &operator-=( const mat4 &o );
    mat4 &operator*=( const mat4 &o );
    mat4 &operator*=( fp64 o );
    mat4 &operator/=( fp64 o );

    vec4 operator()( uint32 n ) const;               // row n, by value
    void set( uint32 row, uint32 col, fp64 v );      // element ( row, col ) = v
    fp64 operator()( uint32 row, uint32 col ) const; // element, by value

    static mat4 identity();
  };

  bool operator==( const mat4 &a, const mat4 &b );
  bool operator!=( const mat4 &a, const mat4 &b );
  bool close( const mat4 &a, const mat4 &b );

  mat4 operator+( const mat4 &m );
  mat4 operator-( const mat4 &m );

  mat4 operator+( const mat4 &a, const mat4 &b ); // Element-wise add
  mat4 operator-( const mat4 &a, const mat4 &b ); // Element-wise subtract
  mat4 operator*( const mat4 &a, const mat4 &b ); // Matrix multiplication
  vec4 operator*( const vec4 &v, const mat4 &m ); // row vector *matrix mul
  vec4 operator*( const mat4 &m, const vec4 &v ); // matrix * column vector mul
  mat4 operator*( const mat4 &m, const fp64 v );  // elemtwise multiplication by scalar
  mat4 operator*( const fp64 v, const mat4 &m );  // elemtwise multiplication by scalar
  mat4 operator/( const mat4 &m, const fp64 &s ); // elementwise division by scalar

  mat4 transpose( const mat4 &m );
  fp64 determinant( const mat4 &m );
  mat4 inverse( const mat4 &m );
  mat4 per_elem_mul( const mat4 &a, const mat4 &b );

} // namespace styx
