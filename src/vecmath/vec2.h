#pragma once

namespace styx {

  struct vec2 : public vec_union {
    vec2() { VECMATH_CHECK_ALIGN( vec2 ); }
    vec2( fp64 x, fp64 y );
    explicit vec2( fp64 s );
#if defined( VECMATH_HAS_SSE2 )
    explicit vec2( const __m128 &d );
#elif defined( VECMATH_HAS_NEON )
    explicit vec2( const float32x4_t &d );
#endif
    explicit vec2( const vec_union &d );
    explicit vec2( const vec_union_f &d );
#if defined( VECMATH_HAS_AVX )
    explicit vec2( const __m256d &d );
#endif

    vec2( const vec2 &o ) = default; // declared, as the assignment below is (it checks the
                                     // alignment), so the copy isn't deprecated
    vec2 &operator=( const vec2 &o );
#if defined( VECMATH_HAS_SSE2 )
    vec2 &operator=( const __m128 &o );
#elif defined( VECMATH_HAS_NEON )
    vec2 &operator=( const float32x4_t &o );
#endif
#if defined( VECMATH_HAS_AVX )
    vec2 &operator=( const __m256d &o );
#endif
    vec2 &operator+=( const vec2 &o );
    vec2 &operator+=( const fp64 s );
    vec2 &operator-=( const vec2 &o );
    vec2 &operator-=( const fp64 s );
    vec2 &operator*=( const vec2 &o );
    vec2 &operator*=( fp64 o );
    vec2 &operator/=( const vec2 &o );
    vec2 &operator/=( fp64 o );

    vec_union_f to128() const;
    vec_union   to256d() const;

    fp64 operator()( uint32 n ) const;
  };

  // Comparison operators
  bool operator==( const vec2 &a, const vec2 &b );
  bool operator!=( const vec2 &a, const vec2 &b );
  bool close( const vec2 &a, const vec2 &b );

  // Unary operators
  inline vec2 operator+( const vec2 &v ) { return v; };
  vec2        operator-( const vec2 &v );

  // Binary operators
  vec2 operator+( const vec2 &a, const vec2 &b );
  vec2 operator+( const vec2 &v, const fp64 s );
  vec2 operator+( const fp64 s, const vec2 &v );
  vec2 operator-( const vec2 &a, const vec2 &b );
  vec2 operator-( const vec2 &v, const fp64 s );
  vec2 operator-( const fp64 s, const vec2 &v );
  vec2 operator*( const vec2 &a, const vec2 &b );
  vec2 operator*( const vec2 &v, const fp64 s );
  vec2 operator*( const fp64 s, const vec2 &v );
  vec2 operator/( const vec2 &a, const vec2 &b );
  vec2 operator/( const vec2 &v, const fp64 s );
  vec2 operator/( const fp64 s, const vec2 &v );

  fp64 dot( const vec2 &a, const vec2 &b );
  fp64 len( const vec2 &a );
  fp64 len_sqr( const vec2 &a );
  vec2 norm( const vec2 &v );
  vec2 clamp( const vec2 &a, const vec2 &min, const vec2 &max );
  vec2 emin( const vec2 &a, const vec2 &b );
  vec2 emax( const vec2 &a, const vec2 &b );
  vec2 rot_90( const vec2 &a );
  vec2 rot_n90( const vec2 &a );
  vec2 sgn( const vec2 &a ); // for n in range(2) ret[n] == 1 iff a[n]>=0 else -1


} // namespace styx
