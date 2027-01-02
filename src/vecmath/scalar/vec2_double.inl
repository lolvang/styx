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


  inline vec_union_f vec2::to128() const {
    return helpers::make_vec_union_f( (float)x, (float)y, 0, 0 );
  }
  inline vec_union vec2::to256d() const { return *this; }

  inline fp64 vec2::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec2 &a, const vec2 &b ) { return a.x == b.x && a.y == b.y; }

  inline bool operator!=( const vec2 &a, const vec2 &b ) { return !( a == b ); }

  inline bool close( const vec2 &a, const vec2 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y );
  }

  inline vec2 operator-( const vec2 &v ) { return vec2( -v.x, -v.y ); }

  inline vec2 operator+( const vec2 &a, const vec2 &b ) { return vec2( a.x + b.x, a.y + b.y ); }

  inline vec2 operator+( const vec2 &v, const fp64 s ) { return vec2( v.x + s, v.y + s ); }

  inline vec2 operator+( const fp64 s, const vec2 &v ) { return vec2( s + v.x, s + v.y ); }

  inline vec2 operator-( const vec2 &a, const vec2 &b ) { return vec2( a.x - b.x, a.y - b.y ); }

  inline vec2 operator-( const vec2 &v, const fp64 s ) { return vec2( v.x - s, v.y - s ); }

  inline vec2 operator-( const fp64 s, const vec2 &v ) { return vec2( s - v.x, s - v.y ); }

  inline vec2 operator*( const vec2 &a, const vec2 &b ) { return vec2( a.x * b.x, a.y * b.y ); }

  inline vec2 operator*( const vec2 &v, const fp64 s ) { return vec2( v.x * s, v.y * s ); }

  inline vec2 operator*( const fp64 s, const vec2 &v ) { return vec2( s * v.x, s * v.y ); }

  inline vec2 operator/( const vec2 &a, const vec2 &b ) { return vec2( a.x / b.x, a.y / b.y ); }

  inline vec2 operator/( const vec2 &v, const fp64 s ) { return vec2( v.x / s, v.y / s ); }

  inline vec2 operator/( const fp64 s, const vec2 &v ) { return vec2( s / v.x, s / v.y ); }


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
    return vec2( clamp( a.x, min.x, max.x ), clamp( a.y, min.y, max.y ) );
  }
  inline vec2 emin( const vec2 &a, const vec2 &b ) {
    return vec2( min_define( a.x, b.x ), min_define( a.y, b.y ) );
  }
  inline vec2 emax( const vec2 &a, const vec2 &b ) {
    return vec2( max_define( a.x, b.x ), max_define( a.y, b.y ) );
  }

  inline vec2 rot_90( const vec2 &a ) { return vec2( -a.y, a.x ); }
  inline vec2 rot_n90( const vec2 &a ) { return vec2( a.y, -a.x ); }

  inline vec2 sgn( const vec2 &a ) {
    using std::copysign;
    return vec2( copysign( 1.0, a.x ), copysign( 1.0, a.y ) );
  }

} // namespace styx
