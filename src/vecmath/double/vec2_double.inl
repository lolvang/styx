#pragma once
#define VECMATH_DOUBLE
#include "../vec2.h"
#include <math.h>

#ifndef max_define
#define max_define( a, b ) ( ( ( a ) > ( b ) ) ? ( a ) : ( b ) )
#endif

#ifndef min_define
#define min_define( a, b ) ( ( ( a ) < ( b ) ) ? ( a ) : ( b ) )
#endif

namespace styx {
  namespace vecmath {
    using math::close;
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
      x = (fp64)d.m128_f32[0];
      y = (fp64)d.m128_f32[1];
      z = (fp64)d.m128_f32[2];
      w = 0;
    }
    inline vec2::vec2( const __m256d &d ) {
      s = d;
      z = 0;
      w = 0;
    }

    inline vec2 &vec2::operator=( const vec2 &o ) {
      x = o.x;
      y = o.y;
      return *this;
    }
    inline vec2 &vec2::operator=( const __m128 &o ) {
      x = (fp64)o.m128_f32[0];
      y = (fp64)o.m128_f32[1];
      return *this;
    }
    inline vec2 &vec2::operator=( const __m256d &o ) {
      s = o;
      z;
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


    inline __m128 vec2::to128() const {
      __m128 ret;
      ret.m128_f32[0] = (float)x;
      ret.m128_f32[1] = (float)y;
      ret.m128_f32[2] = 0;
      ret.m128_f32[3] = 0;
      return ret;
    }
    inline __m256d vec2::to256d() const { return s; }

    inline fp64 vec2::operator()( uint32 n ) { return a[n]; }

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


    inline fp64 dot( const vec2 &a, const vec2 &b ) { return a.x * b.x + a.y * b.y; }

    inline fp64 len( const vec2 &a ) { return sqrt( a.x * a.x + a.y * a.y ); }

    inline fp64 len_sqr( const vec2 &a ) { return a.x * a.x + a.y * a.y; }

    inline vec2 norm( const vec2 &a ) {
      vec2 r;
      fp64 b = sqrt( a.x * a.x + a.y * a.y );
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
  } // namespace vecmath
} // namespace styx