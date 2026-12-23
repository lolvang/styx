#pragma once

namespace styx {

  struct vec3;

  struct vec4 : public vec_union {
    vec4() { VECMATH_CHECK_ALIGN( vec4 ); }
    vec4( fp64 x, fp64 y, fp64 z, fp64 w );
    vec4( const vec3 &v, fp64 w ); // ( v.x, v.y, v.z, w )
    explicit vec4( fp64 v );
#if defined( VECMATH_HAS_SSE2 )
    explicit vec4( const __m128 &d );
#elif defined( VECMATH_HAS_NEON )
    explicit vec4( const float32x4_t &d );
#endif
    explicit vec4( const vec_union &d );
    explicit vec4( const vec_union_f &d );
#if defined( VECMATH_HAS_AVX )
    explicit vec4( const __m256d &d );
#endif

    vec4( const vec4 &o ) = default; // declared, as the assignment below is (it checks the
                                     // alignment), so the copy isn't deprecated
    vec4 &operator=( const vec4 &o );
#if defined( VECMATH_HAS_SSE2 )
    vec4 &operator=( const __m128 &o );
#elif defined( VECMATH_HAS_NEON )
    vec4 &operator=( const float32x4_t &o );
#endif
#if defined( VECMATH_HAS_AVX )
    vec4 &operator=( const __m256d &o );
#endif
    vec4 &operator+=( const vec4 &o );
    vec4 &operator+=( const fp64 v );
    vec4 &operator-=( const vec4 &o );
    vec4 &operator-=( const fp64 v );
    vec4 &operator*=( const vec4 &o );
    vec4 &operator*=( fp64 o );
    vec4 &operator/=( const vec4 &o );
    vec4 &operator/=( fp64 o );

    vec_union_f to128() const;
    vec_union   to256d() const;

    fp64 operator()( uint32 n ) const;
  };

  // Comparison operators
  bool operator==( const vec4 &a, const vec4 &b );
  bool operator!=( const vec4 &a, const vec4 &b );
  bool close( const vec4 &a, const vec4 &b );

  // Unary operators
  inline vec4 operator+( const vec4 &v ) { return v; };
  vec4        operator-( const vec4 &v );

  // Binary operators
  vec4 operator+( const vec4 &a, const vec4 &b );
  vec4 operator+( const vec4 &v, const fp64 s );
  vec4 operator+( const fp64 s, const vec4 &v );
  vec4 operator-( const vec4 &a, const vec4 &b );
  vec4 operator-( const vec4 &v, const fp64 s );
  vec4 operator-( const fp64 s, const vec4 &v );
  vec4 operator*( const vec4 &a, const vec4 &b );
  vec4 operator*( const vec4 &v, const fp64 s );
  vec4 operator*( const fp64 s, const vec4 &v );
  vec4 operator/( const vec4 &a, const vec4 &b );
  vec4 operator/( const vec4 &v, const fp64 s );
  vec4 operator/( const fp64 s, const vec4 &v );

  fp64 dot( const vec4 &a, const vec4 &b );
  fp64 len( const vec4 &a );
  fp64 len_sqr( const vec4 &a );
  vec4 norm( const vec4 &v );
  vec4 clamp( const vec4 &a, const vec4 &min, const vec4 &max );
  vec4 emin( const vec4 &a, const vec4 &b );
  vec4 emax( const vec4 &a, const vec4 &b );
  vec4 sgn( const vec4 &a ); // for n in range(4) ret(n) == 1 iff a(n)>=0 else -1


} // namespace styx
