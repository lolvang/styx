#pragma once

namespace styx {

  // 64-byte aligned at every level, as mat4f: each matrix sits in one cache line, and the avx code
  // reads and writes it with aligned accesses: rows 0 and 1 in 32 bytes below v4, all 64 bytes
  // with one zmm at v4 (explorations/wide_aligned). 64 bytes with the padding, which the v4 code
  // keeps at +0.
  struct alignas( 64 ) mat3f {
    vec_union_f _r[3];
    fp32        _pad[4]; // unused, makes the padding explicit (MSVC warns about implicit padding)

    mat3f() { VECMATH_CHECK_ALIGN( mat3f ); }
    mat3f( const mat3f &o ); // the avx code copies it as its other writers store it
    explicit mat3f( fp32 s );
    // clang-format off
      mat3f(
        fp32 m00, fp32 m01, fp32 m02,
        fp32 m10, fp32 m11, fp32 m12,
        fp32 m20, fp32 m21, fp32 m22
      );
    // clang-format on
    mat3f( const vec3f &r0, const vec3f &r1, const vec3f &r2 );
#if defined( VECMATH_HAS_SSE2 )
    mat3f( const __m128 &r0, const __m128 &r1, const __m128 &r2 );
#elif defined( VECMATH_HAS_NEON )
    mat3f( const float32x4_t &r0, const float32x4_t &r1, const float32x4_t &r2 );
#endif
    explicit mat3f( const vec_union &r0, const vec_union &r1, const vec_union &r2 );

    explicit mat3f( const mat3 &m ); // change of precision
    // The rotation matrix of q: m * v turns v as rotate( v, q ) does (up to rounding). q must have
    // length 1; for another length the matrix is the rotation scaled by |q|^2, as rotate's result.
    explicit mat3f( const quatf &q );

    mat3f &operator=( const mat3f &o );
    mat3f &operator+=( const mat3f &o );
    mat3f &operator-=( const mat3f &o );
    mat3f &operator*=( const mat3f &o );
    mat3f &operator*=( fp32 o );
    mat3f &operator/=( fp32 o );

    vec3f operator()( uint32 n ) const;               // row n, by value
    void  set( uint32 row, uint32 col, fp32 v );      // element ( row, col ) = v
    fp32  operator()( uint32 row, uint32 col ) const; // element, by value

    static mat3f identity();
  };

  bool operator==( const mat3f &a, const mat3f &b );
  bool operator!=( const mat3f &a, const mat3f &b );
  bool close( const mat3f &a, const mat3f &b );

  mat3f operator-( const mat3f &m );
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


} // namespace styx
