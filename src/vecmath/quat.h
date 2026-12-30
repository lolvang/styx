#pragma once

namespace styx {

  struct vec3;

  struct quat : public vec_union {
    quat() { VECMATH_CHECK_ALIGN( quat ); }
    quat( fp64 x, fp64 y, fp64 z, fp64 w );
    quat( const vec3 &v, fp64 s );
    explicit quat( fp64 s );
#if defined( VECMATH_HAS_SSE2 )
    explicit quat( const __m128 &d );
#elif defined( VECMATH_HAS_NEON )
    explicit quat( const float32x4_t &d );
#endif
    explicit quat( const vec_union &d );
    explicit quat( const vec_union_f &d );
#if defined( VECMATH_HAS_AVX )
    explicit quat( const __m256d &d );
#endif

    quat( const quat &o ) = default; // declared, as the assignment below is (it checks the
                                     // alignment), so the copy isn't deprecated
    quat &operator=( const quat &o );
#if defined( VECMATH_HAS_SSE2 )
    quat &operator=( const __m128 &o );
#elif defined( VECMATH_HAS_NEON )
    quat &operator=( const float32x4_t &o );
#endif
#if defined( VECMATH_HAS_AVX )
    quat &operator=( const __m256d &o );
#endif
    quat &operator+=( const quat &o );
    quat &operator-=( const quat &o );
    quat &operator*=( const quat &o );
    quat &operator*=( fp64 o );
    quat &operator/=( const quat &o );
    quat &operator/=( fp64 o );

    vec_union_f to128() const;
    vec_union   to256d() const;

    fp64 operator()( uint32 n ) const;

    // generator functions
    static quat identity();
    static quat rotation( const vec3 &unit_axel, fp64 radians );
    static quat rotation_x( fp64 radians );
    static quat rotation_y( fp64 radians );
    static quat rotation_z( fp64 radians );
  };

  // Comparison operators
  bool operator==( const quat &a, const quat &b );
  bool operator!=( const quat &a, const quat &b );
  bool close( const quat &a, const quat &b );

  // Unary operators
  inline quat operator+( const quat &v ) { return v; };
  quat        operator-( const quat &v );

  // Binary operators
  quat operator+( const quat &a, const quat &b );
  quat operator-( const quat &a, const quat &b );
  quat operator*( const quat &a, const quat &b );
  quat operator*( const quat &a, fp64 b );
  quat operator*( fp64 a, const quat &b );
  quat operator/( const quat &a, fp64 b );

  // operations functions
  fp64 dot( const quat &a, const quat &b );
  fp64 len( const quat &a );
  fp64 len_sqr( const quat &a );
  quat norm( const quat &a );
  quat clamp( const quat &a, const quat &min, const quat &max );
  quat emin( const quat &a, const quat &b );
  quat emax( const quat &a, const quat &b );
  quat conj( const quat &a );
  // v turned by r: r * quat( v, 0 ) * conj( r ), the vector part. r must have length 1: a longer
  // or shorter r turns v the same way but also scales it by |r|^2. Quaternions updated by repeated
  // products drift from length 1; renormalise them (norm) now and then.
  vec3 rotate( const vec3 &v, const quat &r );
  // v turned by r with two cross products, with u = r's vector part:
  //   t = 2 cross( u, v ), result v + r.r t + cross( u, t )
  // About 1.3x faster than rotate and less accurate: about 1.35x rotate's error on average, up to
  // 2x (explorations/quat_rotate). r must have length 1, more strictly than for rotate: for
  // |r|^2 = 1 + d the result is R v + d ( R v - v ), a blend of v and the turned v R v instead of
  // a scaled rotation.
  vec3 rotate_fast( const vec3 &v, const quat &r );
  // v turned the shortest way from the direction `from` to `to`, both of length 1, for a v at right
  // angles to `from`. v as it is when the two are opposite, where no way is the shortest.
  vec3 rotate_between( const vec3 &v, const vec3 &from, const vec3 &to );
  // The rotation from r0 to r as a vector, the shorter way: its axis times its angle. Both must
  // have length 1. rotation_step( r0, rotation_delta( r, r0 ), 1 ) is r, or -r, the same turn.
  vec3 rotation_delta( const quat &r, const quat &r0 );
  // q turned by the angular velocity w over the time h: by the angle |w| h about w. q must have
  // length 1, and so has the result.
  quat rotation_step( const quat &q, const vec3 &w, fp64 h );
  // `along` the way from a to b, 0 to 1, the shorter way about: a blend of the numbers, brought
  // back to length 1. Both must have length 1. The turn keeps its axis but not quite its speed: up
  // to 0.03 degrees off an even one when a and b are 30 degrees apart, 0.9 at 90 and 8 at 180.
  quat nlerp( const quat &a, const quat &b, fp64 along );
  quat sgn( const quat &a ); // for n in range(4) ret(n) == 1 iff a(n)>=0 else -1


} // namespace styx
