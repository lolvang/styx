#pragma once

#include <math.h>

#ifndef max_define
#define max_define( a, b ) ( ( ( a ) > ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef min_define
#define min_define( a, b ) ( ( ( a ) < ( b ) ) ? ( a ) : ( b ) )
#endif

namespace styx {


  inline vec2::vec2( fp64 x, fp64 y ) {
    this->x = x;
    this->y = y;
    this->z = 0;
    this->w = 0;
  }
  inline vec2::vec2( fp64 o ) {
    x = o;
    y = o;
    z = 0;
    w = 0;
  }
  inline vec2::vec2( const __m128 &d ) {
    x = (fp64)lane( d, 0 );
    y = (fp64)lane( d, 1 );
    z = 0;
    w = 0;
  }
  inline vec2::vec2( const vec_union &d ) {
    vec_union::operator=( d );
    z = 0;
    w = 0;
  }

  inline vec2 &vec2::operator=( const vec2 &o ) {
    VECMATH_CHECK_ALIGN( vec2 );
    vec_union::operator=( o ); // all four lanes: z and w are 0 in o
    return *this;
  }
  inline vec2 &vec2::operator=( const __m128 &o ) {
    x = (fp64)lane( o, 0 );
    y = (fp64)lane( o, 1 );
    z = 0;
    w = 0;
    return *this;
  }
  inline vec2 &vec2::operator+=( const vec2 &o ) {
    x += o.x;
    y += o.y;
    return *this;
  }
  inline vec2 &vec2::operator+=( const fp64 o ) {
    x += o;
    y += o;
    return *this;
  }
  inline vec2 &vec2::operator-=( const vec2 &o ) {
    x -= o.x;
    y -= o.y;
    return *this;
  }
  inline vec2 &vec2::operator-=( const fp64 o ) {
    x -= o;
    y -= o;
    return *this;
  }
  inline vec2 &vec2::operator*=( const vec2 &o ) {
    x *= o.x;
    y *= o.y;
    return *this;
  }
  inline vec2 &vec2::operator*=( fp64 o ) {
    x *= o;
    y *= o;
    return *this;
  }
  inline vec2 &vec2::operator/=( const vec2 &o ) {
    x /= o.x;
    y /= o.y;
    return *this;
  }
  inline vec2 &vec2::operator/=( fp64 o ) {
    x /= o;
    y /= o;
    return *this;
  }


  inline __m128    vec2::to128() const { return _mm_setr_ps( (float)x, (float)y, 0, 0 ); }
  inline vec_union vec2::to256d() const { return *this; }

  inline fp64 vec2::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec2 &a, const vec2 &b ) { return a.x == b.x && a.y == b.y; }

  inline bool operator!=( const vec2 &a, const vec2 &b ) { return a.x != b.x || a.y != b.y; }

  inline bool close( const vec2 &a, const vec2 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y );
  }

  inline vec2 operator-( const vec2 &v ) {
    vec2 r;
    r.x = -v.x;
    r.y = -v.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator+( const vec2 &a, const vec2 &b ) {
    vec2 r;
    r.x = a.x + b.x;
    r.y = a.y + b.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator+( const vec2 &v, const fp64 s ) {
    vec2 r;
    r.x = v.x + s;
    r.y = v.y + s;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator+( const fp64 s, const vec2 &v ) {
    vec2 r;
    r.x = s + v.x;
    r.y = s + v.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator-( const vec2 &a, const vec2 &b ) {
    vec2 r;
    r.x = a.x - b.x;
    r.y = a.y - b.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator-( const vec2 &v, const fp64 s ) {
    vec2 r;
    r.x = v.x - s;
    r.y = v.y - s;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator-( const fp64 s, const vec2 &v ) {
    vec2 r;
    r.x = s - v.x;
    r.y = s - v.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator*( const vec2 &a, const vec2 &b ) {
    vec2 r;
    r.x = a.x * b.x;
    r.y = a.y * b.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator*( const vec2 &v, const fp64 s ) {
    vec2 r;
    r.x = v.x * s;
    r.y = v.y * s;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator*( const fp64 s, const vec2 &v ) {
    vec2 r;
    r.x = s * v.x;
    r.y = s * v.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator/( const vec2 &a, const vec2 &b ) {
    vec2 r;
    r.x = a.x / b.x;
    r.y = a.y / b.y;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator/( const vec2 &v, const fp64 s ) {
    vec2 r;
    r.x = v.x / s;
    r.y = v.y / s;
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 operator/( const fp64 s, const vec2 &v ) {
    vec2 r;
    r.x = s / v.x;
    r.y = s / v.y;
    r.z = 0;
    r.w = 0;
    return r;
  }


  // ax bx + ay by, as fmadd( ax, bx, ay by ): fused with VECMATH_HAS_FMA, so every level of a
  // family gives the same bits (see fmadd in vecmath.h).
  inline fp64 dot( const vec2 &a, const vec2 &b ) { return helpers::fmadd( a.x, b.x, a.y * b.y ); }

  inline fp64 len( const vec2 &a ) { return sqrt( dot( a, a ) ); }

  inline fp64 len_sqr( const vec2 &a ) { return dot( a, a ); }

  inline vec2 norm( const vec2 &a ) {
    vec2 r;
    fp64 b = sqrt( dot( a, a ) );
    r.x    = a.x / b;
    r.y    = a.y / b;
    r.z    = 0;
    r.w    = 0;
    return r;
  }
  inline vec2 clamp( const vec2 &a, const vec2 &min, const vec2 &max ) {
    vec2 r;
    r.x = clamp( a.x, min.x, max.x );
    r.y = clamp( a.y, min.y, max.y );
    r.z = 0;
    r.w = 0;
    return r;
  }
  inline vec2 emin( const vec2 &a, const vec2 &b ) {
    vec2 r;
    r.x = min_define( a.x, b.x );
    r.y = min_define( a.y, b.y );
    r.z = 0;
    r.w = 0;
    return r;
  }
  inline vec2 emax( const vec2 &a, const vec2 &b ) {
    vec2 r;
    r.x = max_define( a.x, b.x );
    r.y = max_define( a.y, b.y );
    r.z = 0;
    r.w = 0;
    return r;
  }

  inline vec2 rot_90( const vec2 &a ) { return vec2( -a.y, a.x ); }
  inline vec2 rot_n90( const vec2 &a ) { return vec2( a.y, -a.x ); }

  inline vec2 sgn( const vec2 &a ) {
    using std::copysign;
    return vec2( copysign( 1.0, a.x ), copysign( 1.0, a.y ) );
  }

} // namespace styx
