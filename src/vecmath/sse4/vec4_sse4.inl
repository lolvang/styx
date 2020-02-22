#pragma once
#define VECMATH_SSE4
#include "../vec4f.h"

namespace styx {
  namespace vecmath {
    using math::close;
    static __m128 vec4f_signbits = _mm_setr_ps( -0.f, -0.f, -0.f, -0.f );
    static __m128 vec4f_onebits  = _mm_setr_ps( 1.f, 1.f, 1.f, 1.f );
    inline vec4f::vec4f( fp32 x, fp32 y, fp32 z, fp32 w ) {
      this->x = x;
      this->y = y;
      this->z = z;
      this->w = w;
    }
    inline vec4f::vec4f( fp32 o ) { s = _mm_set_ps1( o ); }
    inline vec4f::vec4f( const __m128 &d ) { s = d; }
    inline vec4f::vec4f( const __m256d &d ) {
      x = (fp32)d.m256d_f64[0];
      y = (fp32)d.m256d_f64[1];
      z = (fp32)d.m256d_f64[2];
      w = (fp32)d.m256d_f64[3];
    }

    inline vec4f &vec4f::operator=( const vec4f &o ) {
      s = o.s;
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
      s = _mm_add_ps( s, o.s );
      return *this;
    }
    inline vec4f &vec4f::operator+=( const fp32 o ) {
      s = _mm_add_ps( s, _mm_set_ps1( o ) );
      return *this;
    }
    inline vec4f &vec4f::operator-=( const vec4f &o ) {
      s = _mm_sub_ps( s, o.s );
      return *this;
    }
    inline vec4f &vec4f::operator-=( const fp32 o ) {
      s = _mm_sub_ps( s, _mm_set_ps1( o ) );
      return *this;
    }
    inline vec4f &vec4f::operator*=( const vec4f &o ) {
      s = _mm_mul_ps( s, o.s );
      return *this;
    }
    inline vec4f &vec4f::operator*=( fp32 o ) {
      s = _mm_mul_ps( s, _mm_set_ps1( o ) );
      return *this;
    }
    inline vec4f &vec4f::operator/=( const vec4f &o ) {
      s = _mm_div_ps( s, o.s );
      return *this;
    }
    inline vec4f &vec4f::operator/=( fp32 o ) {
      s = _mm_div_ps( s, _mm_set_ps1( o ) );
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
      return ( ( _mm_movemask_ps( _mm_cmpeq_ps( a.s, b.s ) ) == 0x0f ) != 0 );
    }

    inline bool operator!=( const vec4f &a, const vec4f &b ) {
      return ( ( _mm_movemask_ps( _mm_cmpneq_ps( a.s, b.s ) ) ) != 0 );
    }

    inline bool close( const vec4f &a, const vec4f &b ) {
      return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
    }

    inline vec4f operator-( const vec4f &v ) {
      return vec4f( _mm_sub_ps( _mm_setzero_ps(), v.s ) );
    }


    inline vec4f operator+( const vec4f &a, const vec4f &b ) {
      return vec4f( _mm_add_ps( a.s, b.s ) );
    }
    inline vec4f operator+( const vec4f &v, const fp32 s ) {
      return vec4f( _mm_add_ps( v.s, _mm_set_ps1( s ) ) );
    }
    inline vec4f operator+( const fp32 s, const vec4f &v ) {
      return vec4f( _mm_add_ps( _mm_set_ps1( s ), v.s ) );
    }

    inline vec4f operator-( const vec4f &a, const vec4f &b ) {
      return vec4f( _mm_sub_ps( a.s, b.s ) );
    }
    inline vec4f operator-( const vec4f &v, const fp32 s ) {
      return vec4f( _mm_sub_ps( v.s, _mm_set_ps1( s ) ) );
    }
    inline vec4f operator-( const fp32 s, const vec4f &v ) {
      return vec4f( _mm_sub_ps( _mm_set_ps1( s ), v.s ) );
    }

    inline vec4f operator*( const vec4f &a, const vec4f &b ) {
      return vec4f( _mm_mul_ps( a.s, b.s ) );
    }
    inline vec4f operator*( const vec4f &v, const fp32 s ) {
      return vec4f( _mm_mul_ps( v.s, _mm_set_ps1( s ) ) );
    }
    inline vec4f operator*( const fp32 s, const vec4f &v ) {
      return vec4f( _mm_mul_ps( _mm_set_ps1( s ), v.s ) );
    }

    inline vec4f operator/( const vec4f &a, const vec4f &b ) {
      return vec4f( _mm_div_ps( a.s, b.s ) );
    }
    inline vec4f operator/( const vec4f &v, const fp32 s ) {
      return vec4f( _mm_div_ps( v.s, _mm_set_ps1( s ) ) );
    }
    inline vec4f operator/( const fp32 s, const vec4f &v ) {
      return vec4f( _mm_div_ps( _mm_set_ps1( s ), v.s ) );
    }

    inline fp32 dot( const vec4f &a, const vec4f &b ) {
      return _mm_cvtss_f32( _mm_dp_ps( a.s, b.s, 0xff ) );
    }


    inline fp32 len( const vec4f &a ) {
      return _mm_cvtss_f32( _mm_sqrt_ps( _mm_dp_ps( a.s, a.s, 0xff ) ) );
    }

    inline fp32 len_sqr( const vec4f &a ) { return _mm_cvtss_f32( _mm_dp_ps( a.s, a.s, 0xff ) ); }

    inline vec4f norm( const vec4f &a ) {
      __m128 tmp = _mm_sqrt_ps( _mm_dp_ps( a.s, a.s, 0xff ) );
      return vec4f( _mm_div_ps( a.s, tmp ) );
    }
    inline vec4f clamp( const vec4f &a, const vec4f &min, const vec4f &max ) {
      return vec4f( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
    }
    inline vec4f emin( const vec4f &a, const vec4f &b ) { return vec4f( _mm_min_ps( a.s, b.s ) ); }
    inline vec4f emax( const vec4f &a, const vec4f &b ) { return vec4f( _mm_max_ps( a.s, b.s ) ); }
    inline vec4f sgn( const vec4f &a ) {
      return vec4f( _mm_or_ps( _mm_and_ps( a.s, vec4f_signbits ), vec4f_onebits ) );
    }
  } // namespace vecmath
} // namespace styx