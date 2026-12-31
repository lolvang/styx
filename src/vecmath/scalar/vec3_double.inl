#pragma once

#include <math.h>

#ifndef max_define
#define max_define( a, b ) ( ( ( a ) > ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef min_define
#define min_define( a, b ) ( ( ( a ) < ( b ) ) ? ( a ) : ( b ) )
#endif

namespace styx {


  inline vec3::vec3( fp64 x, fp64 y, fp64 z ) {
    this->x = x;
    this->y = y;
    this->z = z;
    this->w = 0;
  }
  inline vec3::vec3( fp64 v ) {
    x = v;
    y = v;
    z = v;
    w = 0;
  }
  inline vec3::vec3( const vec_union &d ) {
    vec_union::operator=( d );
    w = 0;
  }

  inline vec3 &vec3::operator=( const vec3 &o ) {
    VECMATH_CHECK_ALIGN( vec3 );
    vec_union::operator=( o ); // all four lanes: w is 0 in o
    return *this;
  }
  inline vec3 &vec3::operator+=( const vec3 &o ) {
    x += o.x;
    y += o.y;
    z += o.z;
    return *this;
  }
  inline vec3 &vec3::operator+=( const fp64 v ) {
    x += v;
    y += v;
    z += v;
    return *this;
  }

  inline vec3 &vec3::operator-=( const vec3 &o ) {
    x -= o.x;
    y -= o.y;
    z -= o.z;
    return *this;
  }
  inline vec3 &vec3::operator-=( const fp64 v ) {
    x -= v;
    y -= v;
    z -= v;
    return *this;
  }
  inline vec3 &vec3::operator*=( const vec3 &o ) {
    x *= o.x;
    y *= o.y;
    z *= o.z;
    return *this;
  }
  inline vec3 &vec3::operator*=( fp64 o ) {
    x *= o;
    y *= o;
    z *= o;
    return *this;
  }
  inline vec3 &vec3::operator/=( const vec3 &o ) {
    x /= o.x;
    y /= o.y;
    z /= o.z;
    return *this;
  }
  inline vec3 &vec3::operator/=( fp64 o ) {
    x /= o;
    y /= o;
    z /= o;
    return *this;
  }

  inline vec_union_f vec3::to128() const {
    return helpers::make_vec_union_f( (float)x, (float)y, (float)z, 0 );
  }
  inline vec_union vec3::to256d() const { return *this; }

  inline fp64 vec3::operator()( uint32 n ) const { return a[n]; }

  inline bool operator==( const vec3 &a, const vec3 &b ) {
    return a.x == b.x && a.y == b.y && a.z == b.z;
  }

  inline bool operator!=( const vec3 &a, const vec3 &b ) {
    return a.x != b.x || a.y != b.y || a.z != b.z;
  }

  inline bool close( const vec3 &a, const vec3 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
  }

  inline vec3 operator-( const vec3 &v ) {
    vec3 r;
    r.x = -v.x;
    r.y = -v.y;
    r.z = -v.z;
    r.w = 0;
    return r;
  }

  inline vec3 operator+( const vec3 &a, const vec3 &b ) {
    vec3 ret;
    ret.x = a.x + b.x;
    ret.y = a.y + b.y;
    ret.z = a.z + b.z;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator+( const vec3 &v, const fp64 s ) {
    vec3 ret;
    ret.x = v.x + s;
    ret.y = v.y + s;
    ret.z = v.z + s;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator+( const fp64 o, const vec3 &v ) {
    vec3 ret;
    ret.x = o + v.x;
    ret.y = o + v.y;
    ret.z = o + v.z;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator-( const vec3 &a, const vec3 &b ) {
    vec3 ret;
    ret.x = a.x - b.x;
    ret.y = a.y - b.y;
    ret.z = a.z - b.z;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator-( const vec3 &v, const fp64 o ) {
    vec3 ret;
    ret.x = v.x - o;
    ret.y = v.y - o;
    ret.z = v.z - o;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator-( const fp64 o, const vec3 &v ) {
    vec3 ret;
    ret.x = o - v.x;
    ret.y = o - v.y;
    ret.z = o - v.z;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator*( const vec3 &a, const vec3 &b ) {
    vec3 ret;
    ret.x = a.x * b.x;
    ret.y = a.y * b.y;
    ret.z = a.z * b.z;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator*( const vec3 &v, const fp64 o ) {
    vec3 ret;
    ret.x = v.x * o;
    ret.y = v.y * o;
    ret.z = v.z * o;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator*( const fp64 o, const vec3 &v ) {
    vec3 ret;
    ret.x = o * v.x;
    ret.y = o * v.y;
    ret.z = o * v.z;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator/( const vec3 &a, const vec3 &b ) {
    vec3 ret;
    ret.x = a.x / b.x;
    ret.y = a.y / b.y;
    ret.z = a.z / b.z;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator/( const vec3 &v, const fp64 o ) {
    vec3 ret;
    ret.x = v.x / o;
    ret.y = v.y / o;
    ret.z = v.z / o;
    ret.w = 0;
    return ret;
  }

  inline vec3 operator/( const fp64 o, const vec3 &v ) {
    vec3 ret;
    ret.x = o / v.x;
    ret.y = o / v.y;
    ret.z = o / v.z;
    ret.w = 0;
    return ret;
  }

  // ( ax bx + ay by ) + az bz, as fmadd( ax, bx, ay by ) + az bz: the first pair fused with
  // VECMATH_HAS_FMA, so every level of a family gives the same bits (see fmadd in vecmath.h). The
  // last product is its own statement, so clang doesn't fuse it into the sum.
  inline fp64 dot( const vec3 &a, const vec3 &b ) {
    fp64 z = a.z * b.z;
    return helpers::fmadd( a.x, b.x, a.y * b.y ) + z;
  }

  // Each element a * b - c * d as fmsub( a, b, c d ), fused with VECMATH_HAS_FMA.
  inline vec3 cross( const vec3 &a, const vec3 &b ) {
    vec3 ret;
    ret.x = helpers::fmsub( a.y, b.z, a.z * b.y );
    ret.y = helpers::fmsub( a.z, b.x, a.x * b.z );
    ret.z = helpers::fmsub( a.x, b.y, a.y * b.x );
    ret.w = 0;
    return ret;
  }

  inline fp64 len( const vec3 &a ) { return sqrt( dot( a, a ) ); }

  inline fp64 len_sqr( const vec3 &a ) { return dot( a, a ); }

  inline vec3 norm( const vec3 &a ) {
    vec3 ret;
    fp64 b = sqrt( dot( a, a ) );

    ret.x = a.x / b;
    ret.y = a.y / b;
    ret.z = a.z / b;
    ret.w = 0;
    return ret;
  }
  inline vec3 clamp( const vec3 &a, const vec3 &min, const vec3 &max ) {
    vec3 ret;
    ret.x = clamp( a.x, min.x, max.x );
    ret.y = clamp( a.y, min.y, max.y );
    ret.z = clamp( a.z, min.z, max.z );
    ret.w = 0;
    return ret;
  }
  inline vec3 emin( const vec3 &a, const vec3 &b ) {
    vec3 ret;
    ret.x = min_define( a.x, b.x );
    ret.y = min_define( a.y, b.y );
    ret.z = min_define( a.z, b.z );
    ret.w = 0;
    return ret;
  }
  inline vec3 emax( const vec3 &a, const vec3 &b ) {
    vec3 ret;
    ret.x = max_define( a.x, b.x );
    ret.y = max_define( a.y, b.y );
    ret.z = max_define( a.z, b.z );
    ret.w = 0;
    return ret;
  }
  inline vec3 sgn( const vec3 &a ) {
    using std::copysign;
    return vec3( copysign( 1.0, a.x ), copysign( 1.0, a.y ), copysign( 1.0, a.z ) );
  }
  inline bool all_at_most( const vec3 &a, const vec3 &b ) {
    return a.x <= b.x && a.y <= b.y && a.z <= b.z;
  }
  inline vec3f float_below( const vec3 &x ) {
    vec3f r( x );
    for( uint32 k = 0; k < 3; ++k ) {
      if( fp64( r.a[k] ) > x.a[k] ) {
        r.a[k] -= std::fabs( r.a[k] ) * helpers::float_step_ratio + helpers::float_step_least;
      }
    }
    return r;
  }

} // namespace styx
