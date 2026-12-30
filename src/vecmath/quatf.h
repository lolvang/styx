#pragma once

namespace styx {

  struct vec3f;

  struct quatf : public vec_union_f {
    quatf() { VECMATH_CHECK_ALIGN( quatf ); }
    quatf( fp32 x, fp32 y, fp32 z, fp32 w );
    quatf( const vec3f &v, fp32 s );
    explicit quatf( fp32 s );
#if defined( VECMATH_HAS_SSE2 )
    explicit quatf( const __m128 &d );
#elif defined( VECMATH_HAS_NEON )
    explicit quatf( const float32x4_t &d );
#endif
    explicit quatf( const vec_union &d );
    explicit quatf( const vec_union_f &d );

    quatf( const quatf &o ) = default; // declared, as the assignment below is (it checks the
                                       // alignment), so the copy isn't deprecated
    quatf &operator=( const quatf &o );
#if defined( VECMATH_HAS_SSE2 )
    quatf &operator=( const __m128 &o );
#elif defined( VECMATH_HAS_NEON )
    quatf &operator=( const float32x4_t &o );
#endif
    quatf &operator+=( const quatf &o );
    quatf &operator-=( const quatf &o );
    quatf &operator*=( const quatf &o );
    quatf &operator*=( fp32 o );
    quatf &operator/=( const quatf &o );
    quatf &operator/=( fp32 o );

    vec_union_f to128() const;
    vec_union   to256d() const;

    fp32 operator()( uint32 n ) const;

    // generator functions
    static quatf identity();
    static quatf rotation( const vec3f &unit_axel, fp32 radians );
    static quatf rotation_x( fp32 radians );
    static quatf rotation_y( fp32 radians );
    static quatf rotation_z( fp32 radians );
  };

  // Comparison operators
  bool operator==( const quatf &a, const quatf &b );
  bool operator!=( const quatf &a, const quatf &b );
  bool close( const quatf &a, const quatf &b );

  // Unary operators
  inline quatf operator+( const quatf &v ) { return v; };
  quatf        operator-( const quatf &v );

  // Binary operators
  quatf operator+( const quatf &a, const quatf &b );
  quatf operator-( const quatf &a, const quatf &b );
  quatf operator*( const quatf &a, const quatf &b );
  quatf operator*( const quatf &a, fp32 b );
  quatf operator*( fp32 a, const quatf &b );
  quatf operator/( const quatf &a, fp32 b );

  // operations functions
  fp32  dot( const quatf &a, const quatf &b );
  fp32  len( const quatf &a );
  fp32  len_sqr( const quatf &a );
  quatf norm( const quatf &a );
  quatf clamp( const quatf &a, const quatf &min, const quatf &max );
  quatf emin( const quatf &a, const quatf &b );
  quatf emax( const quatf &a, const quatf &b );
  quatf conj( const quatf &a );
  // v turned by r: r * quat( v, 0 ) * conj( r ), the vector part. r must have length 1: a longer
  // or shorter r turns v the same way but also scales it by |r|^2. Quaternions updated by repeated
  // products drift from length 1; renormalise them (norm) now and then.
  vec3f rotate( const vec3f &v, const quatf &r );
  // v turned by r with two cross products, with u = r's vector part:
  //   t = 2 cross( u, v ), result v + r.r t + cross( u, t )
  // About 1.3x faster than rotate and less accurate: about 1.35x rotate's error on average, up to
  // 2x (explorations/quat_rotate). r must have length 1, more strictly than for rotate: for
  // |r|^2 = 1 + d the result is R v + d ( R v - v ), a blend of v and the turned v R v instead of
  // a scaled rotation.
  vec3f rotate_fast( const vec3f &v, const quatf &r );
  // `along` the way from a to b, 0 to 1, the shorter way about: a blend of the numbers, brought
  // back to length 1. Both must have length 1. The turn keeps its axis but not quite its speed: up
  // to 0.03 degrees off an even one when a and b are 30 degrees apart, 0.9 at 90 and 8 at 180.
  quatf nlerp( const quatf &a, const quatf &b, fp32 along );
  quatf sgn( const quatf &a ); // for n in range(4) ret(n) == 1 iff a(n)>=0 else -1

} // namespace styx
