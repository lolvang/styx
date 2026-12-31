#pragma once

namespace styx {

  // 64-byte aligned at every level, so a matrix starts on a cache line (explorations/wide_aligned);
  // 128 bytes with the padding, which nothing reads or writes.
  struct alignas( 64 ) mat3 {
    vec_union _r[3];
    fp64      _pad[4]; // unused, makes the padding explicit (MSVC warns about implicit padding)

    mat3() { VECMATH_CHECK_ALIGN( mat3 ); }
    explicit mat3( fp64 s );
    // clang-format off
      mat3(
        fp64 m00, fp64 m01, fp64 m02,
        fp64 m10, fp64 m11, fp64 m12,
        fp64 m20, fp64 m21, fp64 m22
      );
    // clang-format on
    mat3( const vec3 &r0, const vec3 &r1, const vec3 &r2 );
#if defined( VECMATH_HAS_SSE2 )
    mat3( const __m128 &r0, const __m128 &r1, const __m128 &r2 );
#elif defined( VECMATH_HAS_NEON )
    mat3( const float32x4_t &r0, const float32x4_t &r1, const float32x4_t &r2 );
#endif
    explicit mat3( const vec_union &r0, const vec_union &r1, const vec_union &r2 );

    explicit mat3( const mat3f &m ); // change of precision
    // The rotation matrix of q: m * v turns v as rotate( v, q ) does (up to rounding). q must have
    // length 1; for another length the matrix is the rotation scaled by |q|^2, as rotate's result.
    explicit mat3( const quat &q );

    mat3( const mat3 &o ) = default; // declared, as the assignment below is (it checks the
                                     // alignment), so the copy isn't deprecated
    mat3 &operator=( const mat3 &o );
    mat3 &operator+=( const mat3 &o );
    mat3 &operator-=( const mat3 &o );
    mat3 &operator*=( const mat3 &o );
    mat3 &operator*=( fp64 o );
    mat3 &operator/=( fp64 o );

    vec3 operator()( uint32 n ) const;               // row n, by value
    void set( uint32 row, uint32 col, fp64 v );      // element ( row, col ) = v
    fp64 operator()( uint32 row, uint32 col ) const; // element, by value

    static mat3 identity();
  };

  bool operator==( const mat3 &a, const mat3 &b );
  bool operator!=( const mat3 &a, const mat3 &b );
  bool close( const mat3 &a, const mat3 &b );

  mat3 operator-( const mat3 &m );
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

} // namespace styx
