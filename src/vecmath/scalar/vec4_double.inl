#pragma once

#include <math.h>

#ifndef max_define
#define max_define( a, b ) ( ( ( a ) > ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef min_define
#define min_define( a, b ) ( ( ( a ) < ( b ) ) ? ( a ) : ( b ) )
#endif

namespace styx {


  inline vec4::vec4( fp64 x, fp64 y, fp64 z, fp64 w ) {
    this->x = x;
    this->y = y;
    this->z = z;
    this->w = w;
  }
  inline vec4::vec4( const vec3 &v, fp64 w ) {
    this->x = v.x;
    this->y = v.y;
    this->z = v.z;
    this->w = w;
  }
  inline vec4::vec4( fp64 s ) {
    x = s;
    y = s;
    z = s;
    w = s;
  }
  inline vec4::vec4( const __m128 &d ) {
    x = (fp64)lane( d, 0 );
    y = (fp64)lane( d, 1 );
    z = (fp64)lane( d, 2 );
    w = (fp64)lane( d, 3 );
  }
  inline vec4::vec4( const vec_union &d ) { vec_union::operator=( d ); }

  inline vec4 &vec4::operator=( const vec4 &o ) {
    VECMATH_CHECK_ALIGN( vec4 );
    x = o.x;
    y = o.y;
    z = o.z;
    w = o.w;
    return *this;
  }
  inline vec4 &vec4::operator=( const __m128 &o ) {
    x = (fp64)lane( o, 0 );
    y = (fp64)lane( o, 1 );
    z = (fp64)lane( o, 2 );
    w = (fp64)lane( o, 3 );
    return *this;
  }
  inline vec4 &vec4::operator+=( const vec4 &o ) {
    x += o.x;
    y += o.y;
    z += o.z;
    w += o.w;
    return *this;
  }
  inline vec4 &vec4::operator+=( const fp64 v ) {
    x += v;
    y += v;
    z += v;
    w += v;
    return *this;
  }
  inline vec4 &vec4::operator-=( const vec4 &o ) {
    x -= o.x;
    y -= o.y;
    z -= o.z;
    w -= o.w;
    return *this;
  }
  inline vec4 &vec4::operator-=( const fp64 v ) {
    x -= v;
    y -= v;
    z -= v;
    w -= v;
    return *this;
  }
  inline vec4 &vec4::operator*=( const vec4 &o ) {
    x *= o.x;
    y *= o.y;
    z *= o.z;
    w *= o.w;
    return *this;
  }
  inline vec4 &vec4::operator*=( fp64 o ) {
    x *= o;
    y *= o;
    z *= o;
    w *= o;
    return *this;
  }
  inline vec4 &vec4::operator/=( const vec4 &o ) {
    x /= o.x;
    y /= o.y;
    z /= o.z;
    w /= o.w;
    return *this;
  }
  inline vec4 &vec4::operator/=( fp64 o ) {
    x /= o;
    y /= o;
    z /= o;
    w /= o;
    return *this;
  }

  inline __m128 vec4::to128() const {
    return _mm_setr_ps( (float)x, (float)y, (float)z, (float)w );
  }
  inline vec_union vec4::to256d() const { return *this; }

  inline fp64 vec4::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec4 &a, const vec4 &b ) {
    return a.x == b.x && a.y == b.y && a.z == b.z && a.w == b.w;
  }

  inline bool operator!=( const vec4 &a, const vec4 &b ) {
    return a.x != b.x || a.y != b.y || a.z != b.z || a.w != b.w;
  }

  inline bool close( const vec4 &a, const vec4 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
  }

  inline vec4 operator-( const vec4 &v ) {
    vec4 r;
    r.x = -v.x;
    r.y = -v.y;
    r.z = -v.z;
    r.w = -v.w;
    return r;
  }

  inline vec4 operator+( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.x = a.x + b.x;
    r.y = a.y + b.y;
    r.z = a.z + b.z;
    r.w = a.w + b.w;
    return r;
  }
  inline vec4 operator+( const vec4 &v, const fp64 s ) {
    vec4 r;
    r.x = v.x + s;
    r.y = v.y + s;
    r.z = v.z + s;
    r.w = v.w + s;
    return r;
  }

  inline vec4 operator+( const fp64 s, const vec4 &v ) {
    vec4 r;
    r.x = s + v.x;
    r.y = s + v.y;
    r.z = s + v.z;
    r.w = s + v.w;
    return r;
  }

  inline vec4 operator-( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.x = a.x - b.x;
    r.y = a.y - b.y;
    r.z = a.z - b.z;
    r.w = a.w - b.w;
    return r;
  }
  inline vec4 operator-( const vec4 &v, const fp64 s ) {
    vec4 r;
    r.x = v.x - s;
    r.y = v.y - s;
    r.z = v.z - s;
    r.w = v.w - s;
    return r;
  }

  inline vec4 operator-( const fp64 s, const vec4 &v ) {
    vec4 r;
    r.x = s - v.x;
    r.y = s - v.y;
    r.z = s - v.z;
    r.w = s - v.w;
    return r;
  }

  inline vec4 operator*( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.x = a.x * b.x;
    r.y = a.y * b.y;
    r.z = a.z * b.z;
    r.w = a.w * b.w;
    return r;
  }
  inline vec4 operator*( const vec4 &v, const fp64 s ) {
    vec4 r;
    r.x = v.x * s;
    r.y = v.y * s;
    r.z = v.z * s;
    r.w = v.w * s;
    return r;
  }

  inline vec4 operator*( const fp64 s, const vec4 &v ) {
    vec4 r;
    r.x = s * v.x;
    r.y = s * v.y;
    r.z = s * v.z;
    r.w = s * v.w;
    return r;
  }

  inline vec4 operator/( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.x = a.x / b.x;
    r.y = a.y / b.y;
    r.z = a.z / b.z;
    r.w = a.w / b.w;
    return r;
  }
  inline vec4 operator/( const vec4 &v, const fp64 s ) {
    vec4 r;
    r.x = v.x / s;
    r.y = v.y / s;
    r.z = v.z / s;
    r.w = v.w / s;
    return r;
  }
  inline vec4 operator/( const fp64 s, const vec4 &v ) {
    vec4 r;
    r.x = s / v.x;
    r.y = s / v.y;
    r.z = s / v.z;
    r.w = s / v.w;
    return r;
  }

  // ( ( ax bx + ay by ) + az bz ) + aw bw, as ( fmadd( ax, bx, ay by ) + az bz ) + aw bw: the
  // first pair fused with VECMATH_HAS_FMA, the order of the SIMD code's sum4_sd and dot4_sd. The
  // other products are their own statements, so clang doesn't fuse them into the sum.
  inline fp64 dot( const vec4 &a, const vec4 &b ) {
    fp64 z = a.z * b.z;
    fp64 w = a.w * b.w;
    return ( helpers::fmadd( a.x, b.x, a.y * b.y ) + z ) + w;
  }

  inline fp64 len( const vec4 &a ) { return sqrt( dot( a, a ) ); }

  inline fp64 len_sqr( const vec4 &a ) { return dot( a, a ); }

  inline vec4 norm( const vec4 &a ) {
    vec4 r;
    fp64 b = sqrt( dot( a, a ) );

    r.x = a.x / b;
    r.y = a.y / b;
    r.z = a.z / b;
    r.w = a.w / b;
    return r;
  }
  inline vec4 clamp( const vec4 &a, const vec4 &min, const vec4 &max ) {
    vec4 r;
    r.x = clamp( a.x, min.x, max.x );
    r.y = clamp( a.y, min.y, max.y );
    r.z = clamp( a.z, min.z, max.z );
    r.w = clamp( a.w, min.w, max.w );
    return r;
  }
  inline vec4 emin( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.x = min_define( a.x, b.x );
    r.y = min_define( a.y, b.y );
    r.z = min_define( a.z, b.z );
    r.w = min_define( a.w, b.w );
    return r;
  }
  inline vec4 emax( const vec4 &a, const vec4 &b ) {
    vec4 r;
    r.x = max_define( a.x, b.x );
    r.y = max_define( a.y, b.y );
    r.z = max_define( a.z, b.z );
    r.w = max_define( a.w, b.w );
    return r;
  }

  inline vec4 sgn( const vec4 &a ) {
    using std::copysign;
    return vec4(
      copysign( 1.0, a.x ), copysign( 1.0, a.y ), copysign( 1.0, a.z ), copysign( 1.0, a.w )
    );
  }

} // namespace styx
