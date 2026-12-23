#pragma once

namespace styx {

  // The whole matrix in one register, [ m00 m01 m10 m11 ], at every level: 16 bytes, no padding.
  // Rows and elements are handed out by value, so they need no storage of their own.
  struct alignas( 16 ) mat2f {
    vec_union_f _m; // a[2 * row + col]

    mat2f() { VECMATH_CHECK_ALIGN( mat2f ); }
    explicit mat2f( fp32 s );

    mat2f( fp32 m00, fp32 m01, fp32 m10, fp32 m11 );

    mat2f( const vec2f &r0, const vec2f &r1 );
#if defined( VECMATH_HAS_SSE2 )
    mat2f( const __m128 &r0, const __m128 &r1 );
#elif defined( VECMATH_HAS_NEON )
    mat2f( const float32x4_t &r0, const float32x4_t &r1 );
#endif
    explicit mat2f( const vec_union &r0, const vec_union &r1 );

    explicit mat2f( const mat2 &m ); // change of precision

    mat2f( const mat2f &o ) = default; // declared, as the assignment below is (it checks the
                                       // alignment), so the copy isn't deprecated
    mat2f &operator=( const mat2f &o );
    mat2f &operator+=( const mat2f &o );
    mat2f &operator-=( const mat2f &o );
    mat2f &operator*=( const mat2f &o );
    mat2f &operator*=( fp32 o );
    mat2f &operator/=( fp32 o );

    vec2f operator()( uint32 n ) const;               // row n, by value
    void  set( uint32 row, uint32 col, fp32 v );      // element ( row, col ) = v
    fp32  operator()( uint32 row, uint32 col ) const; // element, by value

    static mat2f identity();
  };

  bool operator==( const mat2f &a, const mat2f &b );
  bool operator!=( const mat2f &a, const mat2f &b );
  bool close( const mat2f &a, const mat2f &b );

  mat2f operator+( const mat2f &a, const mat2f &b ); // element-wise add
  mat2f operator-( const mat2f &a, const mat2f &b ); // element-wise subtract
  mat2f operator*( const mat2f &a, const mat2f &b ); // matrix multiplication
  vec2f operator*( const vec2f &v, const mat2f &m ); // row-vector * matrix mul
  vec2f operator*( const mat2f &m, const vec2f &v ); // matrix * column vector mul
  mat2f operator*( const mat2f &m, const fp32 v );   // elemtwise multiplication by scalar
  mat2f operator*( const fp32 v, const mat2f &m );   // elemtwise multiplication by scalar
  mat2f operator/( const mat2f &m, const fp32 &s );  // elementwise division by scalar

  mat2f transpose( const mat2f &m );
  fp32  determinant( const mat2f &m );
  mat2f inverse( const mat2f &m );
  mat2f per_elem_mul( const mat2f &a, const mat2f &b );


} // namespace styx
