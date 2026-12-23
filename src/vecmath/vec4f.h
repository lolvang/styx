#pragma once

namespace styx {

  struct vec3f;

  struct vec4f : public vec_union_f {
    vec4f() { VECMATH_CHECK_ALIGN( vec4f ); }
    vec4f( fp32 x, fp32 y, fp32 z, fp32 w );
    vec4f( const vec3f &v, fp32 w ); // ( v.x, v.y, v.z, w )
    explicit vec4f( fp32 s );
#if defined( VECMATH_HAS_SSE2 )
    explicit vec4f( const __m128 &d );
#elif defined( VECMATH_HAS_NEON )
    explicit vec4f( const float32x4_t &d );
#endif
    explicit vec4f( const vec_union &d );
    explicit vec4f( const vec_union_f &d );

    vec4f( const vec4f &o ) = default; // declared, as the assignment below is (it checks the
                                       // alignment), so the copy isn't deprecated
    vec4f &operator=( const vec4f &o );
#if defined( VECMATH_HAS_SSE2 )
    vec4f &operator=( const __m128 &o );
#elif defined( VECMATH_HAS_NEON )
    vec4f &operator=( const float32x4_t &o );
#endif
    vec4f &operator+=( const vec4f &o );
    vec4f &operator+=( const fp32 s );
    vec4f &operator-=( const vec4f &o );
    vec4f &operator-=( const fp32 s );
    vec4f &operator*=( const vec4f &o );
    vec4f &operator*=( fp32 o );
    vec4f &operator/=( const vec4f &o );
    vec4f &operator/=( fp32 o );

    vec_union_f to128() const;
    vec_union   to256d() const;

    fp32 operator()( uint32 n ) const;
  };

  // Comparison operators
  bool operator==( const vec4f &a, const vec4f &b );
  bool operator!=( const vec4f &a, const vec4f &b );
  bool close( const vec4f &a, const vec4f &b );

  // Unary operators
  inline vec4f operator+( const vec4f &v ) { return v; };
  vec4f        operator-( const vec4f &v );

  // Binary operators
  vec4f operator+( const vec4f &a, const vec4f &b );
  vec4f operator+( const vec4f &v, const fp32 s );
  vec4f operator+( const fp32 s, const vec4f &v );
  vec4f operator-( const vec4f &a, const vec4f &b );
  vec4f operator-( const vec4f &v, const fp32 s );
  vec4f operator-( const fp32 s, const vec4f &v );
  vec4f operator*( const vec4f &a, const vec4f &b );
  vec4f operator*( const vec4f &v, const fp32 s );
  vec4f operator*( const fp32 s, const vec4f &v );
  vec4f operator/( const vec4f &a, const vec4f &b );
  vec4f operator/( const vec4f &v, const fp32 s );
  vec4f operator/( const fp32 s, const vec4f &v );

  fp32  dot( const vec4f &a, const vec4f &b );
  fp32  len( const vec4f &a );
  fp32  len_sqr( const vec4f &a );
  vec4f norm( const vec4f &v );
  vec4f clamp( const vec4f &a, const vec4f &min, const vec4f &max );
  vec4f emin( const vec4f &a, const vec4f &b );
  vec4f emax( const vec4f &a, const vec4f &b );
  vec4f sgn( const vec4f &a ); // for n in range(4) ret(n) == 1 iff a(n)>=0 else -1


} // namespace styx
