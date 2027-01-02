#pragma once

#include <math.h>

#ifndef max_define
#define max_define( a, b ) ( ( ( a ) > ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef min_define
#define min_define( a, b ) ( ( ( a ) < ( b ) ) ? ( a ) : ( b ) )
#endif

namespace styx {


  inline vec2f::vec2f( fp32 x, fp32 y ) {
    this->x = x;
    this->y = y;
    this->z = 0;
    this->w = 0;
  }
  inline vec2f::vec2f( fp32 s ) {
    x = s;
    y = s;
    z = 0;
    w = 0;
  }
  inline vec2f::vec2f( const vec_union &d ) {
    x = (fp32)d.a[0];
    y = (fp32)d.a[1];
    z = 0;
    w = 0;
  }

  inline vec2f &vec2f::operator=( const vec2f &o ) {
    VECMATH_CHECK_ALIGN( vec2f );
    vec_union_f::operator=( o ); // all four lanes: z and w are 0 in o
    return *this;
  }
  inline vec2f &vec2f::operator+=( const vec2f &o ) {
    x += o.x;
    y += o.y;
    return *this;
  }

  inline vec2f &vec2f::operator+=( const fp32 o ) {
    x += o;
    y += o;
    return *this;
  }

  inline vec2f &vec2f::operator-=( const vec2f &o ) {
    x -= o.x;
    y -= o.y;
    return *this;
  }

  inline vec2f &vec2f::operator-=( const fp32 o ) {
    x -= o;
    y -= o;
    return *this;
  }

  inline vec2f &vec2f::operator*=( const vec2f &o ) {
    x *= o.x;
    y *= o.y;
    return *this;
  }
  inline vec2f &vec2f::operator*=( fp32 o ) {
    x *= o;
    y *= o;
    return *this;
  }
  inline vec2f &vec2f::operator/=( const vec2f &o ) {
    x /= o.x;
    y /= o.y;
    return *this;
  }
  inline vec2f &vec2f::operator/=( fp32 o ) {
    x /= o;
    y /= o;
    return *this;
  }

  inline vec_union_f vec2f::to128() const { return *this; }
  inline vec_union   vec2f::to256d() const { return helpers::make_vec_union( x, y, 0, 0 ); }

  inline fp32 vec2f::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec2f &a, const vec2f &b ) { return a.x == b.x && a.y == b.y; }

  inline bool operator!=( const vec2f &a, const vec2f &b ) { return !( a == b ); }

  inline bool close( const vec2f &a, const vec2f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y );
  }

  inline vec2f operator-( const vec2f &v ) { return vec2f( -v.x, -v.y ); }

  inline vec2f operator+( const vec2f &a, const vec2f &b ) { return vec2f( a.x + b.x, a.y + b.y ); }

  inline vec2f operator+( const vec2f &v, const fp32 o ) { return vec2f( v.x + o, v.y + o ); }

  inline vec2f operator+( const fp32 o, const vec2f &v ) { return vec2f( o + v.x, o + v.y ); }

  inline vec2f operator-( const vec2f &a, const vec2f &b ) { return vec2f( a.x - b.x, a.y - b.y ); }

  inline vec2f operator-( const vec2f &v, const fp32 o ) { return vec2f( v.x - o, v.y - o ); }

  inline vec2f operator-( const fp32 s, const vec2f &v ) { return vec2f( s - v.x, s - v.y ); }

  inline vec2f operator*( const vec2f &a, const vec2f &b ) { return vec2f( a.x * b.x, a.y * b.y ); }

  inline vec2f operator*( const vec2f &v, const fp32 s ) { return vec2f( v.x * s, v.y * s ); }

  inline vec2f operator*( const fp32 s, const vec2f &v ) { return vec2f( s * v.x, s * v.y ); }

  inline vec2f operator/( const vec2f &a, const vec2f &b ) { return vec2f( a.x / b.x, a.y / b.y ); }

  inline vec2f operator/( const vec2f &v, const fp32 s ) { return vec2f( v.x / s, v.y / s ); }

  inline vec2f operator/( const fp32 s, const vec2f &v ) { return vec2f( s / v.x, s / v.y ); }

  // ax bx + ay by, as fmadd( ax, bx, ay by ): fused with VECMATH_HAS_FMA, so every level of a
  // family gives the same bits (see fmadd in vecmath.h).
  inline fp32 dot( const vec2f &a, const vec2f &b ) {
    return helpers::fmadd( a.x, b.x, a.y * b.y );
  }

  inline fp32 len( const vec2f &a ) { return sqrtf( dot( a, a ) ); }

  inline fp32 len_sqr( const vec2f &a ) { return dot( a, a ); }

  inline vec2f norm( const vec2f &a ) {
    vec2f r;
    fp32  b = sqrtf( dot( a, a ) );
    r.x     = a.x / b;
    r.y     = a.y / b;
    r.z     = 0;
    r.w     = 0;
    return r;
  }
  inline vec2f clamp( const vec2f &a, const vec2f &min, const vec2f &max ) {
    return vec2f( clampf( a.x, min.x, max.x ), clampf( a.y, min.y, max.y ) );
  }
  inline vec2f emin( const vec2f &a, const vec2f &b ) {
    return vec2f( min_define( a.x, b.x ), min_define( a.y, b.y ) );
  }
  inline vec2f emax( const vec2f &a, const vec2f &b ) {
    return vec2f( max_define( a.x, b.x ), max_define( a.y, b.y ) );
  }

  inline vec2f rot_90( const vec2f &a ) { return vec2f( -a.y, a.x ); }
  inline vec2f rot_n90( const vec2f &a ) { return vec2f( a.y, -a.x ); }

  inline vec2f sgn( const vec2f &a ) {
    using std::copysign;
    return vec2f( copysign( 1.f, a.x ), copysign( 1.f, a.y ) );
  }

} // namespace styx
