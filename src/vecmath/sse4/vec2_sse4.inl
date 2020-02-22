#pragma once
#define VECMATH_SSE4
#include "../vec2f.h"

namespace styx {
  namespace vecmath {
    using math::close;
    static __m128 vec2f_mask =
      _mm_cmpge_ps( _mm_set_ps( 0.f, 0.f, 1.f, 1.f ), _mm_set_ps( 1.f, 1.f, 0.f, 0.f ) );
    static __m128 vec2f_signbits = _mm_setr_ps( -0.f, -0.f, 0.f, 0.f );
    static __m128 vec2f_onebits  = _mm_setr_ps( 1.f, 1.f, 0.f, 0.f );

    inline vec2f::vec2f( fp32 x, fp32 y ) {
      this->x = x;
      this->y = y;
      this->z = 0;
      this->w = 0;
    }
    inline vec2f::vec2f( fp32 o ) { s = _mm_and_ps( _mm_set_ps1( o ), vec2f_mask ); }
    inline vec2f::vec2f( const __m128 &d ) { s = _mm_and_ps( d, vec2f_mask ); }

    inline vec2f::vec2f( const __m256d &d ) {
      x = (fp32)d.m256d_f64[0];
      y = (fp32)d.m256d_f64[1];
      z = 0;
      w = 0;
    }

    inline vec2f &vec2f::operator=( const vec2f &o ) {
      s = o.s;
      return *this;
    }
    inline vec2f &vec2f::operator=( const __m128 &o ) {
      s = _mm_and_ps( o, vec2f_mask );
      return *this;
    }
    inline vec2f &vec2f::operator=( const __m256d &o ) {
      x = (fp32)o.m256d_f64[0];
      y = (fp32)o.m256d_f64[1];
      z = 0;
      w = 0;
      return *this;
    }
    inline vec2f &vec2f::operator+=( const vec2f &o ) {
      s = _mm_add_ps( s, o.s );
      return *this;
    }
    inline vec2f &vec2f::operator+=( const fp32 o ) {
      s = _mm_add_ps( s, _mm_and_ps( _mm_set_ps1( o ), vec2f_mask ) );
      return *this;
    }

    inline vec2f &vec2f::operator-=( const vec2f &o ) {
      s = _mm_sub_ps( s, o.s );
      return *this;
    }
    inline vec2f &vec2f::operator-=( const fp32 o ) {
      s = _mm_sub_ps( s, _mm_and_ps( _mm_set_ps1( o ), vec2f_mask ) );
      return *this;
    }

    inline vec2f &vec2f::operator*=( const vec2f &o ) {
      s = _mm_mul_ps( s, o.s );
      return *this;
    }
    inline vec2f &vec2f::operator*=( fp32 o ) {
      s = _mm_mul_ps( s, _mm_set_ps1( o ) );
      return *this;
    }
    inline vec2f &vec2f::operator/=( const vec2f &o ) {
      s = _mm_and_ps( _mm_div_ps( s, o.s ), vec2f_mask );
      return *this;
    }
    inline vec2f &vec2f::operator/=( fp32 o ) {
      s = _mm_and_ps( _mm_div_ps( s, _mm_set_ps1( o ) ), vec2f_mask );
      return *this;
    }


    inline __m128  vec2f::to128() const { return s; }
    inline __m256d vec2f::to256d() const {
      __m256d ret;
      ret.m256d_f64[0] = x;
      ret.m256d_f64[1] = y;
      ret.m256d_f64[2] = z;
      ret.m256d_f64[3] = w;
      return ret;
    }

    inline fp32 vec2f::operator()( uint32 n ) { return a[n]; }

    inline bool operator==( const vec2f &a, const vec2f &b ) {
      __m128 t = _mm_cmpeq_ps( a.s, b.s );
      return ( ( ( _mm_movemask_ps( t ) & 7 ) == 7 ) != 0 );
    }

    inline bool operator!=( const vec2f &a, const vec2f &b ) {
      __m128 t = _mm_cmpeq_ps( a.s, b.s );
      return ( ( ( _mm_movemask_ps( t ) & 7 ) != 7 ) != 0 );
    }

    inline bool close( const vec2f &a, const vec2f &b ) {
      return close( a.x, b.x ) && close( a.y, b.y );
    }

    inline vec2f operator-( const vec2f &v ) {
      return vec2f( _mm_sub_ps( _mm_setzero_ps(), v.s ) );
    }


    inline vec2f operator+( const vec2f &a, const vec2f &b ) {
      return vec2f( _mm_add_ps( a.s, b.s ) );
    }
    inline vec2f operator+( const vec2f &v, const fp32 o ) {
      return vec2f( _mm_add_ps( v.s, _mm_and_ps( _mm_set_ps1( o ), vec2f_mask ) ) );
    }
    inline vec2f operator+( const fp32 o, const vec2f &v ) {
      return vec2f( _mm_add_ps( _mm_and_ps( _mm_set_ps1( o ), vec2f_mask ), v.s ) );
    }

    inline vec2f operator-( const vec2f &a, const vec2f &b ) {
      return vec2f( _mm_sub_ps( a.s, b.s ) );
    }
    inline vec2f operator-( const vec2f &v, const fp32 s ) {
      return vec2f( _mm_sub_ps( v.s, _mm_and_ps( _mm_set_ps1( s ), vec2f_mask ) ) );
    }
    inline vec2f operator-( const fp32 s, const vec2f &v ) {
      return vec2f( _mm_sub_ps( _mm_and_ps( _mm_set_ps1( s ), vec2f_mask ), v.s ) );
    }

    inline vec2f operator*( const vec2f &a, const vec2f &b ) {
      return vec2f( _mm_mul_ps( a.s, b.s ) );
    }
    inline vec2f operator*( const vec2f &v, const fp32 s ) {
      return vec2f( _mm_mul_ps( v.s, _mm_set_ps1( s ) ) );
    }
    inline vec2f operator*( const fp32 s, const vec2f &v ) {
      return vec2f( _mm_mul_ps( _mm_set_ps1( s ), v.s ) );
    }

    inline vec2f operator/( const vec2f &a, const vec2f &b ) {
      return vec2f( _mm_div_ps( a.s, b.s ) );
    }
    inline vec2f operator/( const vec2f &v, const fp32 s ) {
      return vec2f( _mm_div_ps( v.s, _mm_set_ps1( s ) ) );
    }
    inline vec2f operator/( const fp32 s, const vec2f &v ) {
      return vec2f( _mm_div_ps( _mm_and_ps( _mm_set_ps1( s ), vec2f_mask ), v.s ) );
    }

    inline fp32 dot( const vec2f &a, const vec2f &b ) {
      __m128 tmp  = _mm_mul_ps( a.s, b.s );
      __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) );
      __m128 sums = _mm_add_ps( tmp, shuf );
      return _mm_cvtss_f32( sums );
    }

    inline fp32 len( const vec2f &a ) {
      __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
      __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
      __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
      return _mm_cvtss_f32( _mm_sqrt_ps( sums ) );                         // sqrt(DCBA)
    }

    inline fp32 len_sqr( const vec2f &a ) {
      __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
      __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
      __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
      return _mm_cvtss_f32( sums );                                        // DCBA
    }

    inline vec2f norm( const vec2f &a ) {
      __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
      __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
      __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
      sums        = _mm_set_ps1( _mm_cvtss_f32( _mm_sqrt_ps( sums ) ) );   // __m128(sqrt(DCBA))
      return vec2f( _mm_div_ps( a.s, sums ) );
    }
    inline vec2f clamp( const vec2f &a, const vec2f &min, const vec2f &max ) {
      return vec2f( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
    }
    inline vec2f emin( const vec2f &a, const vec2f &b ) { return vec2f( _mm_min_ps( a.s, b.s ) ); }
    inline vec2f emax( const vec2f &a, const vec2f &b ) { return vec2f( _mm_max_ps( a.s, b.s ) ); }
    inline vec2f rot_90( const vec2f &a ) {
      __m128 shuf = _mm_shuffle_ps( a.s, a.s, _MM_SHUFFLE( 3, 2, 0, 1 ) );   // 0   0   x   y
      return vec2f( _mm_mul_ps( _mm_set_ps( 0.f, 0.f, 1.f, -1.f ), shuf ) ); // 0   0   x  -y
    }
    inline vec2f rot_n90( const vec2f &a ) {
      __m128 shuf = _mm_shuffle_ps( a.s, a.s, _MM_SHUFFLE( 3, 2, 0, 1 ) );   // 0   0   x   y
      return vec2f( _mm_mul_ps( _mm_set_ps( 0.f, 0.f, -1.f, 1.f ), shuf ) ); // 0   0  -x   y
    }
    inline vec2f sgn( const vec2f &a ) {
      return vec2f( _mm_or_ps( _mm_and_ps( a.s, vec2f_signbits ), vec2f_onebits ) );
    }
  } // namespace vecmath
} // namespace styx