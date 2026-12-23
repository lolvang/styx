#pragma once

namespace styx {

  // The whole matrix in 32 bytes, [ m00 m01 m10 m11 ], at every level: one ymm from the avx level,
  // a row per 128-bit half at the sse levels. 32-byte aligned, so it never crosses a cache line.
  // Rows and elements are handed out by value, so they need no storage of their own.
  struct alignas( 32 ) mat2 {
    vec_union _m; // a[2 * row + col]; h[k] = row k

    mat2() { VECMATH_CHECK_ALIGN( mat2 ); }
    explicit mat2( fp64 s );

    mat2( fp64 m00, fp64 m01, fp64 m10, fp64 m11 );

    mat2( const vec2 &r0, const vec2 &r1 );
#if defined( VECMATH_HAS_SSE2 )
    mat2( const __m128 &r0, const __m128 &r1 );
#elif defined( VECMATH_HAS_NEON )
    mat2( const float32x4_t &r0, const float32x4_t &r1 );
#endif
    explicit mat2( const vec_union &r0, const vec_union &r1 );

    explicit mat2( const mat2f &m ); // change of precision

    mat2( const mat2 &o ) = default; // declared, as the assignment below is (it checks the
                                     // alignment), so the copy isn't deprecated
    mat2 &operator=( const mat2 &o );
    mat2 &operator+=( const mat2 &o );
    mat2 &operator-=( const mat2 &o );
    mat2 &operator*=( const mat2 &o );
    mat2 &operator*=( fp64 o );
    mat2 &operator/=( fp64 o );

    vec2 operator()( uint32 n ) const;               // row n, by value
    void set( uint32 row, uint32 col, fp64 v );      // element ( row, col ) = v
    fp64 operator()( uint32 row, uint32 col ) const; // element, by value

    static mat2 identity();
  };

  bool operator==( const mat2 &a, const mat2 &b );
  bool operator!=( const mat2 &a, const mat2 &b );
  bool close( const mat2 &a, const mat2 &b );

  mat2 operator+( const mat2 &a, const mat2 &b ); // element-wise add
  mat2 operator-( const mat2 &a, const mat2 &b ); // element-wise subtract
  mat2 operator*( const mat2 &a, const mat2 &b ); // matrix multiplication
  vec2 operator*( const vec2 &v, const mat2 &m ); // row-vector * matrix mul
  vec2 operator*( const mat2 &m, const vec2 &v ); // matrix * columnt vector mul
  mat2 operator*( const mat2 &m, const fp64 v );  // elemtwise multiplication by scalar
  mat2 operator*( const fp64 v, const mat2 &m );  // elemtwise multiplication by scalar
  mat2 operator/( const mat2 &m, const fp64 &s ); // elementwise division by scalar

  mat2 transpose( const mat2 &m );
  fp64 determinant( const mat2 &m );
  mat2 inverse( const mat2 &m );
  mat2 per_elem_mul( const mat2 &a, const mat2 &b );

} // namespace styx
