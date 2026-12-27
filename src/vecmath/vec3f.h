#pragma once

namespace styx {

  struct vec3f : public vec_union_f {
    vec3f() { VECMATH_CHECK_ALIGN( vec3f ); }
    vec3f( fp32 x, fp32 y, fp32 z );
    explicit vec3f( fp32 s );
#if defined( VECMATH_HAS_SSE2 )
    explicit vec3f( const __m128 &d );
#elif defined( VECMATH_HAS_NEON )
    explicit vec3f( const float32x4_t &d );
#endif
    explicit vec3f( const vec_union &d );
    explicit vec3f( const vec_union_f &d );

    vec3f( const vec3f &o ) = default; // declared, as the assignment below is (it checks the
                                       // alignment), so the copy isn't deprecated
    vec3f &operator=( const vec3f &o );
#if defined( VECMATH_HAS_SSE2 )
    vec3f &operator=( const __m128 &o );
#elif defined( VECMATH_HAS_NEON )
    vec3f &operator=( const float32x4_t &o );
#endif
    vec3f &operator+=( const vec3f &o );
    vec3f &operator+=( const fp32 s );
    vec3f &operator-=( const vec3f &o );
    vec3f &operator-=( const fp32 s );
    vec3f &operator*=( const vec3f &o );
    vec3f &operator*=( fp32 o );
    vec3f &operator/=( const vec3f &o );
    vec3f &operator/=( fp32 o );

    vec_union_f to128() const;
    vec_union   to256d() const;

    fp32 operator()( uint32 n ) const;
  };

  // Comparison operators
  bool operator==( const vec3f &a, const vec3f &b );
  bool operator!=( const vec3f &a, const vec3f &b );
  bool close( const vec3f &a, const vec3f &b );

  // Unary operators
  inline vec3f operator+( const vec3f &v ) { return v; };
  vec3f        operator-( const vec3f &v );

  // Binary operators
  vec3f operator+( const vec3f &a, const vec3f &b );
  vec3f operator+( const vec3f &v, const fp32 s );
  vec3f operator+( const fp32 s, const vec3f &v );
  vec3f operator-( const vec3f &a, const vec3f &b );
  vec3f operator-( const vec3f &v, const fp32 s );
  vec3f operator-( const fp32 s, const vec3f &v );
  vec3f operator*( const vec3f &a, const vec3f &b );
  vec3f operator*( const vec3f &v, const fp32 s );
  vec3f operator*( const fp32 s, const vec3f &v );
  vec3f operator/( const vec3f &a, const vec3f &b );
  vec3f operator/( const vec3f &v, const fp32 s );
  vec3f operator/( const fp32 s, const vec3f &v );

  fp32  dot( const vec3f &a, const vec3f &b );
  vec3f cross( const vec3f &a, const vec3f &b );
  fp32  len( const vec3f &a );
  fp32  len_sqr( const vec3f &a );
  vec3f norm( const vec3f &v );
  vec3f clamp( const vec3f &a, const vec3f &min, const vec3f &max );
  vec3f emin( const vec3f &a, const vec3f &b );
  vec3f emax( const vec3f &a, const vec3f &b );
  vec3f sgn( const vec3f &a ); // for n in range(3) ret(n) == 1 iff a(n)>=0 else -1
  // Whether a(n) <= b(n) for all n. Not when one of them isn't a number.
  bool all_at_most( const vec3f &a, const vec3f &b );


} // namespace styx
