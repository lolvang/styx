#pragma once
#define VECMATH_FLOAT
#include "../vec4f.h"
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
    inline vec4f::vec4f( fp32 x, fp32 y, fp32 z, fp32 w ) {
      this->x = x;
      this->y = y;
      this->z = z;
      this->w = w;
    }
    inline vec4f::vec4f( fp32 o ) {
      x = o;
      y = o;
      z = o;
      w = o;
    }
    inline vec4f::vec4f( const __m128 &d ) { s = d; }
    inline vec4f::vec4f( const __m256d &d ) {
      x = (fp32)d.m256d_f64[0];
      y = (fp32)d.m256d_f64[1];
      z = (fp32)d.m256d_f64[2];
      w = (fp32)d.m256d_f64[3];
    }

    inline vec4f &vec4f::operator=( const vec4f &o ) {
      x = o.x;
      y = o.y;
      z = o.z;
      w = o.w;
      return *this;
    }
    inline vec4f &vec4f::operator=( const __m128 &o ) {
      s = o;
      return *this;
    }
    inline vec4f &vec4f::operator=( const __m256d &o ) {
      x = (fp32)o.m256d_f64[0];
      y = (fp32)o.m256d_f64[1];
      z = (fp32)o.m256d_f64[2];
      w = (fp32)o.m256d_f64[3];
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


    inline __m128  vec4f::to128() const { return s; }
    inline __m256d vec4f::to256d() const {
      __m256d ret;
      ret.m256d_f64[0] = x;
      ret.m256d_f64[1] = y;
      ret.m256d_f64[2] = z;
      ret.m256d_f64[3] = w;
      return ret;
    }

    inline fp32 vec4f::operator()( uint32 n ) { return a[n]; }

    inline bool operator==( const vec4f &a, const vec4f &b ) {
      return a.x == b.x && a.y == b.y && a.z == b.z && a.w == b.w;
    }

    inline bool operator!=( const vec4f &a, const vec4f &b ) {
      return a.x != b.x || a.y != b.y || a.z != b.z || a.w != b.w;
    }

    inline bool close( const vec4f &a, const vec4f &b ) {
      return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
    }

    inline vec4f operator-( const vec4f &v ) {
      vec4f ret;
      ret.x = -v.x;
      ret.y = -v.y;
      ret.z = -v.z;
      ret.w = -v.w;
      return ret;
    }


    inline vec4f operator+( const vec4f &a, const vec4f &b ) {
      vec4f r;
      r.x = a.x + b.x;
      r.y = a.y + b.y;
      r.z = a.z + b.z;
      r.w = a.w + b.w;
      return r;
    }
    inline vec4f operator+( const vec4f &v, const fp32 o ) {
      vec4f ret;
      ret.x = v.x + o;
      ret.y = v.y + o;
      ret.z = v.z + o;
      ret.w = v.w + o;
      return ret;
    }

    inline vec4f operator+( const fp32 o, const vec4f &v ) {
      vec4f ret;
      ret.x = o + v.x;
      ret.y = o + v.y;
      ret.z = o + v.z;
      ret.w = o + v.w;
      return ret;
    }


    inline vec4f operator-( const vec4f &a, const vec4f &b ) {
      vec4f r;
      r.x = a.x - b.x;
      r.y = a.y - b.y;
      r.z = a.z - b.z;
      r.w = a.w - b.w;
      return r;
    }

    inline vec4f operator-( const vec4f &v, const fp32 o ) {
      vec4f ret;
      ret.x = v.x - o;
      ret.y = v.y - o;
      ret.z = v.z - o;
      ret.w = v.w - o;
      return ret;
    }

    inline vec4f operator-( const fp32 o, const vec4f &v ) {
      vec4f ret;
      ret.x = o - v.x;
      ret.y = o - v.y;
      ret.z = o - v.z;
      ret.w = o - v.w;
      return ret;
    }


    inline vec4f operator*( const vec4f &a, const vec4f &b ) {
      vec4f ret;
      ret.x = a.x * b.x;
      ret.y = a.y * b.y;
      ret.z = a.z * b.z;
      ret.w = a.w * b.w;
      return ret;
    }
    inline vec4f operator*( const vec4f &v, const fp32 o ) {
      vec4f ret;
      ret.x = v.x * o;
      ret.y = v.y * o;
      ret.z = v.z * o;
      ret.w = v.w * o;
      return ret;
    }

    inline vec4f operator*( const fp32 o, const vec4f &v ) {
      vec4f ret;
      ret.x = o * v.x;
      ret.y = o * v.y;
      ret.z = o * v.z;
      ret.w = o * v.w;
      return ret;
    }


    inline vec4f operator/( const vec4f &a, const vec4f &b ) {
      vec4f ret;
      ret.x = a.x / b.x;
      ret.y = a.y / b.y;
      ret.z = a.z / b.z;
      ret.w = a.w / b.w;
      return ret;
    }
    inline vec4f operator/( const vec4f &v, const fp32 o ) {
      vec4f ret;
      ret.x = v.x / o;
      ret.y = v.y / o;
      ret.z = v.z / o;
      ret.w = v.w / o;
      return ret;
    }

    inline vec4f operator/( const fp32 o, const vec4f &v ) {
      vec4f ret;
      ret.x = o / v.x;
      ret.y = o / v.y;
      ret.z = o / v.z;
      ret.w = o / v.w;
      return ret;
    }


    inline fp32 dot( const vec4f &a, const vec4f &b ) {
      return a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    }


    inline fp32 len( const vec4f &a ) {
      return sqrtf( a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w );
    }

    inline fp32 len_sqr( const vec4f &a ) { return a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w; }

    inline vec4f norm( const vec4f &a ) {
      vec4f ret;
      fp32  b = sqrtf( a.x * a.x + a.y * a.y + a.z * a.z + a.w * a.w );

      ret.x = a.x / b;
      ret.y = a.y / b;
      ret.z = a.z / b;
      ret.w = a.w / b;
      return ret;
    }
    inline vec4f clamp( const vec4f &a, const vec4f &min, const vec4f &max ) {
      vec4f ret;
      ret.x = clampf( a.x, min.x, max.x );
      ret.y = clampf( a.y, min.y, max.y );
      ret.z = clampf( a.z, min.z, max.z );
      ret.w = clampf( a.w, min.w, max.w );
      return ret;
    }
    inline vec4f emin( const vec4f &a, const vec4f &b ) {
      vec4f ret;
      ret.x = min_define( a.x, b.x );
      ret.y = min_define( a.y, b.y );
      ret.z = min_define( a.z, b.z );
      ret.w = min_define( a.w, b.w );
      return ret;
    }
    inline vec4f emax( const vec4f &a, const vec4f &b ) {
      vec4f ret;
      ret.x = max_define( a.x, b.x );
      ret.y = max_define( a.y, b.y );
      ret.z = max_define( a.z, b.z );
      ret.w = max_define( a.w, b.w );
      return ret;
    }

    inline vec4f sgn( const vec4f &a ) {
      using std::copysign;
      return vec4f( copysign( 1.f, a.x ), copysign( 1.f, a.y ), copysign( 1.f, a.z ),
                    copysign( 1.f, a.w ) );
    }
  } // namespace vecmath
} // namespace styx