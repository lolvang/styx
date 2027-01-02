#pragma once

#include <math.h>

#ifndef max_define
#define max_define( a, b ) ( ( ( a ) > ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef min_define
#define min_define( a, b ) ( ( ( a ) < ( b ) ) ? ( a ) : ( b ) )
#endif

namespace styx {


  inline vec4f::vec4f( fp32 x, fp32 y, fp32 z, fp32 w ) {
    this->x = x;
    this->y = y;
    this->z = z;
    this->w = w;
  }
  inline vec4f::vec4f( const vec3f &v, fp32 w ) {
    this->x = v.x;
    this->y = v.y;
    this->z = v.z;
    this->w = w;
  }
  inline vec4f::vec4f( fp32 o ) {
    x = o;
    y = o;
    z = o;
    w = o;
  }
  inline vec4f::vec4f( const vec_union &d ) {
    x = (fp32)d.a[0];
    y = (fp32)d.a[1];
    z = (fp32)d.a[2];
    w = (fp32)d.a[3];
  }

  inline vec4f &vec4f::operator=( const vec4f &o ) {
    VECMATH_CHECK_ALIGN( vec4f );
    x = o.x;
    y = o.y;
    z = o.z;
    w = o.w;
    return *this;
  }
  inline vec4f &vec4f::operator+=( const vec4f &o ) {
    x += o.x;
    y += o.y;
    z += o.z;
    w += o.w;
    return *this;
  }
  inline vec4f &vec4f::operator+=( const fp32 o ) {
    x += o;
    y += o;
    z += o;
    w += o;
    return *this;
  }
  inline vec4f &vec4f::operator-=( const vec4f &o ) {
    x -= o.x;
    y -= o.y;
    z -= o.z;
    w -= o.w;
    return *this;
  }
  inline vec4f &vec4f::operator-=( const fp32 o ) {
    x -= o;
    y -= o;
    z -= o;
    w -= o;
    return *this;
  }
  inline vec4f &vec4f::operator*=( const vec4f &o ) {
    x *= o.x;
    y *= o.y;
    z *= o.z;
    w *= o.w;
    return *this;
  }
  inline vec4f &vec4f::operator*=( fp32 o ) {
    x *= o;
    y *= o;
    z *= o;
    w *= o;
    return *this;
  }
  inline vec4f &vec4f::operator/=( const vec4f &o ) {
    x /= o.x;
    y /= o.y;
    z /= o.z;
    w /= o.w;
    return *this;
  }
  inline vec4f &vec4f::operator/=( fp32 o ) {
    x /= o;
    y /= o;
    z /= o;
    w /= o;
    return *this;
  }

  inline vec_union_f vec4f::to128() const { return *this; }
  inline vec_union   vec4f::to256d() const { return helpers::make_vec_union( x, y, z, w ); }

  inline fp32 vec4f::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec4f &a, const vec4f &b ) {
    return a.x == b.x && a.y == b.y && a.z == b.z && a.w == b.w;
  }

  inline bool operator!=( const vec4f &a, const vec4f &b ) { return !( a == b ); }

  inline bool close( const vec4f &a, const vec4f &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
  }

  inline vec4f operator-( const vec4f &v ) { return vec4f( -v.x, -v.y, -v.z, -v.w ); }

  inline vec4f operator+( const vec4f &a, const vec4f &b ) {
    return vec4f( a.x + b.x, a.y + b.y, a.z + b.z, a.w + b.w );
  }
  inline vec4f operator+( const vec4f &v, const fp32 o ) {
    return vec4f( v.x + o, v.y + o, v.z + o, v.w + o );
  }

  inline vec4f operator+( const fp32 o, const vec4f &v ) {
    return vec4f( o + v.x, o + v.y, o + v.z, o + v.w );
  }

  inline vec4f operator-( const vec4f &a, const vec4f &b ) {
    return vec4f( a.x - b.x, a.y - b.y, a.z - b.z, a.w - b.w );
  }

  inline vec4f operator-( const vec4f &v, const fp32 o ) {
    return vec4f( v.x - o, v.y - o, v.z - o, v.w - o );
  }

  inline vec4f operator-( const fp32 o, const vec4f &v ) {
    return vec4f( o - v.x, o - v.y, o - v.z, o - v.w );
  }

  inline vec4f operator*( const vec4f &a, const vec4f &b ) {
    return vec4f( a.x * b.x, a.y * b.y, a.z * b.z, a.w * b.w );
  }
  inline vec4f operator*( const vec4f &v, const fp32 o ) {
    return vec4f( v.x * o, v.y * o, v.z * o, v.w * o );
  }

  inline vec4f operator*( const fp32 o, const vec4f &v ) {
    return vec4f( o * v.x, o * v.y, o * v.z, o * v.w );
  }

  inline vec4f operator/( const vec4f &a, const vec4f &b ) {
    return vec4f( a.x / b.x, a.y / b.y, a.z / b.z, a.w / b.w );
  }
  inline vec4f operator/( const vec4f &v, const fp32 o ) {
    return vec4f( v.x / o, v.y / o, v.z / o, v.w / o );
  }

  inline vec4f operator/( const fp32 o, const vec4f &v ) {
    return vec4f( o / v.x, o / v.y, o / v.z, o / v.w );
  }

  // ( ax bx + ay by ) + ( az bz + aw bw ), each pair fused with VECMATH_HAS_FMA: the order of the
  // sse code's sum, so every level of a family gives the same bits.
  inline fp32 dot( const vec4f &a, const vec4f &b ) {
    return helpers::fmadd( a.x, b.x, a.y * b.y ) + helpers::fmadd( a.z, b.z, a.w * b.w );
  }

  inline fp32 len( const vec4f &a ) { return sqrtf( dot( a, a ) ); }

  inline fp32 len_sqr( const vec4f &a ) { return dot( a, a ); }

  inline vec4f norm( const vec4f &a ) {
    vec4f ret;
    fp32  b = sqrtf( dot( a, a ) );

    ret.x = a.x / b;
    ret.y = a.y / b;
    ret.z = a.z / b;
    ret.w = a.w / b;
    return ret;
  }
  inline vec4f clamp( const vec4f &a, const vec4f &min, const vec4f &max ) {
    return vec4f(
      clampf( a.x, min.x, max.x ), clampf( a.y, min.y, max.y ), clampf( a.z, min.z, max.z ),
      clampf( a.w, min.w, max.w )
    );
  }
  inline vec4f emin( const vec4f &a, const vec4f &b ) {
    return vec4f(
      min_define( a.x, b.x ), min_define( a.y, b.y ), min_define( a.z, b.z ), min_define( a.w, b.w )
    );
  }
  inline vec4f emax( const vec4f &a, const vec4f &b ) {
    return vec4f(
      max_define( a.x, b.x ), max_define( a.y, b.y ), max_define( a.z, b.z ), max_define( a.w, b.w )
    );
  }

  inline vec4f sgn( const vec4f &a ) {
    using std::copysign;
    return vec4f(
      copysign( 1.f, a.x ), copysign( 1.f, a.y ), copysign( 1.f, a.z ), copysign( 1.f, a.w )
    );
  }

} // namespace styx
