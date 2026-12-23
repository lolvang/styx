#pragma once

namespace styx {

  // 64-byte aligned on every level, so one matrix never crosses a cache line: a 64-byte load or
  // store of one that does costs about as much again (explorations/mat4f_avx).
  struct alignas( 64 ) mat4f {
    vec_union_f _r[4];

    mat4f() { VECMATH_CHECK_ALIGN( mat4f ); }
    mat4f( const mat4f &o ); // the avx code copies it as its other writers store it
    explicit mat4f( fp32 s );
    // clang-format off
      mat4f(
        fp32 m00, fp32 m01, fp32 m02, fp32 m03,
        fp32 m10, fp32 m11, fp32 m12, fp32 m13,
        fp32 m20, fp32 m21, fp32 m22, fp32 m23,
        fp32 m30, fp32 m31, fp32 m32, fp32 m33
      );
    // clang-format on
    mat4f( const vec4f &r0, const vec4f &r1, const vec4f &r2, const vec4f &r3 );
#if defined( VECMATH_HAS_SSE2 )
    mat4f( const __m128 &r0, const __m128 &r1, const __m128 &r2, const __m128 &r3 );
#elif defined( VECMATH_HAS_NEON )
    mat4f(
      const float32x4_t &r0, const float32x4_t &r1, const float32x4_t &r2, const float32x4_t &r3
    );
#endif
    explicit mat4f(
      const vec_union &r0, const vec_union &r1, const vec_union &r2, const vec_union &r3
    );

    explicit mat4f( const mat4 &m ); // change of precision
    // The rotation matrix of q in the upper 3x3, the rest of the identity: m * v turns v as rotate(
    // v, q ) does (up to rounding). q must have length 1; for another length the matrix is the
    // rotation scaled by |q|^2, as rotate's result.
    explicit mat4f( const quatf &q );
    // Rotation by q, then translation by t: m * vec4( p, 1 ) is rotate( p, q ) + t (up to
    // rounding), the local-to-world transform of an object at t turned by q. q must have length 1,
    // as above.
    mat4f( const quatf &q, const vec3f &t );

    mat4f &operator=( const mat4f &o );
    mat4f &operator+=( const mat4f &o );
    mat4f &operator-=( const mat4f &o );
    mat4f &operator*=( const mat4f &o );
    mat4f &operator*=( fp32 o );
    mat4f &operator/=( fp32 o );

    vec4f operator()( uint32 n ) const;               // row n, by value
    void  set( uint32 row, uint32 col, fp32 v );      // element ( row, col ) = v
    fp32  operator()( uint32 row, uint32 col ) const; // element, by value

    static mat4f identity();
  };

  bool operator==( const mat4f &a, const mat4f &b );
  bool operator!=( const mat4f &a, const mat4f &b );
  bool close( const mat4f &a, const mat4f &b );

  mat4f operator+( const mat4f &m );
  mat4f operator-( const mat4f &m );

  mat4f operator+( const mat4f &a, const mat4f &b ); // Element-wise add
  mat4f operator-( const mat4f &a, const mat4f &b ); // Element-wise subtract
  mat4f operator*( const mat4f &a, const mat4f &b ); // Matrix multiplication
  vec4f operator*( const vec4f &v, const mat4f &m ); // row vector *matric mul
  vec4f operator*( const mat4f &m, const vec4f &v ); // matric * column vector mul
  mat4f operator*( const mat4f &m, const fp32 v );   // elemtwise multiplication by scalar
  mat4f operator*( const fp32 v, const mat4f &m );   // elemtwise multiplication by scalar
  mat4f operator/( const mat4f &m, const fp32 &s );  // Element-wise divide by scalar

  mat4f transpose( const mat4f &m );
  fp32  determinant( const mat4f &m );
  mat4f inverse( const mat4f &m );
  mat4f per_elem_mul( const mat4f &a, const mat4f &b );

} // namespace styx
