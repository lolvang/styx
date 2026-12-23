#pragma once

namespace styx {

  struct vec2f : public vec_union_f {
    vec2f() { VECMATH_CHECK_ALIGN( vec2f ); }
    vec2f( fp32 x, fp32 y );
    explicit vec2f( fp32 s );
#if defined( VECMATH_HAS_SSE2 )
    explicit vec2f( const __m128 &d );
#elif defined( VECMATH_HAS_NEON )
    explicit vec2f( const float32x4_t &d );
#endif
    explicit vec2f( const vec_union &d );
    explicit vec2f( const vec_union_f &d );

    vec2f( const vec2f &o ) = default; // declared, as the assignment below is (it checks the
                                       // alignment), so the copy isn't deprecated
    vec2f &operator=( const vec2f &o );
#if defined( VECMATH_HAS_SSE2 )
    vec2f &operator=( const __m128 &o );
#elif defined( VECMATH_HAS_NEON )
    vec2f &operator=( const float32x4_t &o );
#endif
    vec2f &operator+=( const vec2f &o );
    vec2f &operator+=( const fp32 s );
    vec2f &operator-=( const vec2f &o );
    vec2f &operator-=( const fp32 s );
    vec2f &operator*=( const vec2f &o );
    vec2f &operator*=( fp32 o );
    vec2f &operator/=( const vec2f &o );
    vec2f &operator/=( fp32 o );

    vec_union_f to128() const;
    vec_union   to256d() const;

    fp32 operator()( uint32 n ) const;
  };

  // Comparison operators
  bool operator==( const vec2f &a, const vec2f &b );
  bool operator!=( const vec2f &a, const vec2f &b );
  bool close( const vec2f &a, const vec2f &b );

  // Unary operators
  inline vec2f operator+( const vec2f &v ) { return v; };
  vec2f        operator-( const vec2f &v );

  // Binary operators
  vec2f operator+( const vec2f &a, const vec2f &b );
  vec2f operator+( const vec2f &v, const fp32 s );
  vec2f operator+( const fp32 s, const vec2f &v );
  vec2f operator-( const vec2f &a, const vec2f &b );
  vec2f operator-( const vec2f &v, const fp32 s );
  vec2f operator-( const fp32 s, const vec2f &v );
  vec2f operator*( const vec2f &a, const vec2f &b );
  vec2f operator*( const vec2f &v, const fp32 s );
  vec2f operator*( const fp32 s, const vec2f &v );
  vec2f operator/( const vec2f &a, const vec2f &b );
  vec2f operator/( const vec2f &v, const fp32 s );
  vec2f operator/( const fp32 s, const vec2f &v );

  fp32  dot( const vec2f &a, const vec2f &b );
  fp32  len( const vec2f &a );
  fp32  len_sqr( const vec2f &a );
  vec2f norm( const vec2f &v );
  vec2f clamp( const vec2f &a, const vec2f &min, const vec2f &max );
  vec2f emin( const vec2f &a, const vec2f &b );
  vec2f emax( const vec2f &a, const vec2f &b );
  vec2f rot_90( const vec2f &a );
  vec2f rot_n90( const vec2f &a );
  vec2f sgn( const vec2f &a ); // for n in range(2) ret[n] == 1 iff a[n]>=0 else -1


} // namespace styx
