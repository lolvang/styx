#pragma once
#define VECMATH_FLOAT
#include "../vec2f.h"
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
    inline vec2f::vec2f( const __m128 &d ) {
      s = d;
      z = 0;
      w = 0;
    }
    inline vec2f::vec2f( const __m256d &d ) {
      x = (fp32)d.m256d_f64[0];
      y = (fp32)d.m256d_f64[1];
      z = 0;
      w = 0;
    }

    inline vec2f &vec2f::operator=( const vec2f &o ) {
      x = o.x;
      y = o.y;
      return *this;
    }
    inline vec2f &vec2f::operator=( const __m128 &o ) {
      s = o;
      z = 0;
      w = 0;
      return *this;
    }
    inline vec2f &vec2f::operator=( const __m256d &o ) {
      x = (fp32)o.m256d_f64[0];
      y = (fp32)o.m256d_f64[1];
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


    inline __m128  vec2f::to128() const { return s; }
    inline __m256d vec2f::to256d() const {
      __m256d ret;
      ret.m256d_f64[0] = x;
      ret.m256d_f64[1] = y;
      ret.m256d_f64[2] = 0;
      ret.m256d_f64[3] = 0;
      return ret;
    }

    inline fp32 vec2f::operator()( uint32 n ) { return a[n]; }

    inline bool operator==( const vec2f &a, const vec2f &b ) { return a.x == b.x && a.y == b.y; }

    inline bool operator!=( const vec2f &a, const vec2f &b ) { return a.x != b.x || a.y != b.y; }

    inline bool close( const vec2f &a, const vec2f &b ) {
      return close( a.x, b.x ) && close( a.y, b.y );
    }

    inline vec2f operator-( const vec2f &v ) {
      vec2f ret;
      ret.x = -v.x;
      ret.y = -v.y;
      ret.z = 0;
      ret.w = 0;
      return ret;
    }


    inline vec2f operator+( const vec2f &a, const vec2f &b ) {
      vec2f r;
      r.x = a.x + b.x;
      r.y = a.y + b.y;
      r.z = 0;
      r.w = 0;
      return r;
    }

    inline vec2f operator+( const vec2f &v, const fp32 o ) {
      vec2f ret;
      ret.x = v.x + o;
      ret.y = v.y + o;
      ret.z = 0;
      ret.w = 0;
      return ret;
    }

    inline vec2f operator+( const fp32 o, const vec2f &v ) {
      vec2f ret;
      ret.x = o + v.x;
      ret.y = o + v.y;
      ret.z = 0;
      ret.w = 0;
      return ret;
    }


    inline vec2f operator-( const vec2f &a, const vec2f &b ) {
      vec2f ret;
      ret.x = a.x - b.x;
      ret.y = a.y - b.y;
      ret.z = 0;
      ret.w = 0;
      return ret;
    }

    inline vec2f operator-( const vec2f &v, const fp32 o ) {
      vec2f ret;
      ret.x = v.x - o;
      ret.y = v.y - o;
      ret.z = 0;
      ret.w = 0;
      return ret;
    }

    inline vec2f operator-( const fp32 s, const vec2f &v ) {
      vec2f r;
      r.x = s - v.x;
      r.y = s - v.y;
      r.z = 0;
      r.w = 0;
      return r;
    }


    inline vec2f operator*( const vec2f &a, const vec2f &b ) {
      vec2f r;
      r.x = a.x * b.x;
      r.y = a.y * b.y;
      r.z = 0;
      r.w = 0;
      return r;
    }

    inline vec2f operator*( const vec2f &v, const fp32 s ) {
      vec2f r;
      r.x = v.x * s;
      r.y = v.y * s;
      r.z = 0;
      r.w = 0;
      return r;
    }

    inline vec2f operator*( const fp32 s, const vec2f &v ) {
      vec2f r;
      r.x = s * v.x;
      r.y = s * v.y;
      r.z = 0;
      r.w = 0;
      return r;
    }

    inline vec2f operator/( const vec2f &a, const vec2f &b ) {
      vec2f r;
      r.x = a.x / b.x;
      r.y = a.y / b.y;
      r.z = 0;
      r.w = 0;
      return r;
    }

    inline vec2f operator/( const vec2f &v, const fp32 s ) {
      vec2f r;
      r.x = v.x / s;
      r.y = v.y / s;
      r.z = 0;
      r.w = 0;
      return r;
    }

    inline vec2f operator/( const fp32 s, const vec2f &v ) {
      vec2f r;
      r.x = s / v.x;
      r.y = s / v.y;
      r.z = 0;
      r.w = 0;
      return r;
    }

    inline fp32 dot( const vec2f &a, const vec2f &b ) { return a.x * b.x + a.y * b.y; }

    inline fp32 len( const vec2f &a ) { return sqrtf( a.x * a.x + a.y * a.y ); }

    inline fp32 len_sqr( const vec2f &a ) { return a.x * a.x + a.y * a.y; }

    inline vec2f norm( const vec2f &a ) {
      vec2f r;
      fp32  b = sqrtf( a.x * a.x + a.y * a.y );
      r.x     = a.x / b;
      r.y     = a.y / b;
      r.z     = 0;
      r.w     = 0;
      return r;
    }
    inline vec2f clamp( const vec2f &a, const vec2f &min, const vec2f &max ) {
      vec2f r;
      r.x = clampf( a.x, min.x, max.x );
      r.y = clampf( a.y, min.y, max.y );
      r.z = 0;
      r.w = 0;
      return r;
    }
    inline vec2f emin( const vec2f &a, const vec2f &b ) {
      vec2f r;
      r.x = min_define( a.x, b.x );
      r.y = min_define( a.y, b.y );
      r.z = 0;
      r.w = 0;
      return r;
    }
    inline vec2f emax( const vec2f &a, const vec2f &b ) {
      vec2f r;
      r.x = max_define( a.x, b.x );
      r.y = max_define( a.y, b.y );
      r.z = 0;
      r.w = 0;
      return r;
    }

    inline vec2f rot_90( const vec2f &a ) { return vec2f( -a.y, a.x ); }
    inline vec2f rot_n90( const vec2f &a ) { return vec2f( a.y, -a.x ); }

    inline vec2f sgn( const vec2f &a ) {
      using std::copysign;
      return vec2f( copysign( 1.f, a.x ), copysign( 1.f, a.y ) );
    }
  } // namespace vecmath
} // namespace styx