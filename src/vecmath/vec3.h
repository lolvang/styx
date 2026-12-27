#pragma once

namespace styx {
  struct vec3f;

  struct vec3 : public vec_union {
    vec3() { VECMATH_CHECK_ALIGN( vec3 ); }
    vec3( fp64 x, fp64 y, fp64 z );
    explicit vec3( fp64 v );
#if defined( VECMATH_HAS_SSE2 )
    explicit vec3( const __m128 &d );
#elif defined( VECMATH_HAS_NEON )
    explicit vec3( const float32x4_t &d );
#endif
    explicit vec3( const vec_union &d );
    explicit vec3( const vec_union_f &d );
#if defined( VECMATH_HAS_AVX )
    explicit vec3( const __m256d &d );
#endif

    vec3( const vec3 &o ) = default; // declared, as the assignment below is (it checks the
                                     // alignment), so the copy isn't deprecated
    vec3 &operator=( const vec3 &o );
#if defined( VECMATH_HAS_SSE2 )
    vec3 &operator=( const __m128 &o );
#elif defined( VECMATH_HAS_NEON )
    vec3 &operator=( const float32x4_t &o );
#endif
#if defined( VECMATH_HAS_AVX )
    vec3 &operator=( const __m256d &o );
#endif
    vec3 &operator+=( const vec3 &o );
    vec3 &operator+=( const fp64 v );
    vec3 &operator-=( const vec3 &o );
    vec3 &operator-=( const fp64 v );
    vec3 &operator*=( const vec3 &o );
    vec3 &operator*=( fp64 o );
    vec3 &operator/=( const vec3 &o );
    vec3 &operator/=( fp64 o );

    vec_union_f to128() const;
    vec_union   to256d() const;

    fp64 operator()( uint32 n ) const;
  };

  // Comparison operators
  bool operator==( const vec3 &a, const vec3 &b );
  bool operator!=( const vec3 &a, const vec3 &b );
  bool close( const vec3 &a, const vec3 &b );

  // Unary operators
  inline vec3 operator+( const vec3 &v ) { return v; };
  vec3        operator-( const vec3 &v );

  // Binary operators
  vec3 operator+( const vec3 &a, const vec3 &b );
  vec3 operator+( const vec3 &v, const fp64 s );
  vec3 operator+( const fp64 s, const vec3 &v );
  vec3 operator-( const vec3 &a, const vec3 &b );
  vec3 operator-( const vec3 &v, const fp64 s );
  vec3 operator-( const fp64 s, const vec3 &v );
  vec3 operator*( const vec3 &a, const vec3 &b );
  vec3 operator*( const vec3 &v, const fp64 s );
  vec3 operator*( const fp64 s, const vec3 &v );
  vec3 operator/( const vec3 &a, const vec3 &b );
  vec3 operator/( const vec3 &v, const fp64 s );
  vec3 operator/( const fp64 s, const vec3 &v );

  fp64 dot( const vec3 &a, const vec3 &b );
  vec3 cross( const vec3 &a, const vec3 &b );
  fp64 len( const vec3 &a );
  fp64 len_sqr( const vec3 &a );
  vec3 norm( const vec3 &v );
  vec3 clamp( const vec3 &a, const vec3 &min, const vec3 &max );
  vec3 emin( const vec3 &a, const vec3 &b );
  vec3 emax( const vec3 &a, const vec3 &b );
  vec3 sgn( const vec3 &a ); // for n in range(3) ret(n) == 1 iff a(n)>=0 else -1
  // Whether a(n) <= b(n) for all n. Not when one of them isn't a number.
  bool all_at_most( const vec3 &a, const vec3 &b );
  // To floats, never above a: one or two floats below the closest where that is above, or about
  // 1e-37 below it for a number so close to 0 that this is more.
  vec3f float_below( const vec3 &a );
  // Whether no a(n) is an infinity or NaN.
  bool is_finite( const vec3 &a );
  // a, shortened to the length `most` if it is longer.
  vec3 clamp_len( const vec3 &a, fp64 most );


} // namespace styx
