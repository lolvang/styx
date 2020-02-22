#pragma once
#define VECMATH_SSE2
#include "../vec3f.h"

namespace styx {
  namespace vecmath {
    using math::close;
    static __m128 vec3f_mask =
      _mm_cmpge_ps( _mm_set_ps( 0.f, 1.f, 1.f, 1.f ), _mm_set_ps( 1.f, 0.f, 0.f, 0.f ) );
    static __m128 vec3f_signbits = _mm_setr_ps( -0.f, -0.f, -0.f, 0.f );
    static __m128 vec3f_onebits  = _mm_setr_ps( 1.f, 1.f, 1.f, 0.f );

    inline vec3f::vec3f( fp32 x, fp32 y, fp32 z ) {
      this->x = x;
      this->y = y;
      this->z = z;
      this->w = 0;
    }
    inline vec3f::vec3f( fp32 o ) { s = _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ); }
    inline vec3f::vec3f( const __m128 &d ) { s = _mm_and_ps( d, vec3f_mask ); }
    inline vec3f::vec3f( const __m256d &d ) {
      x = (fp32)d.m256d_f64[0];
      y = (fp32)d.m256d_f64[1];
      z = (fp32)d.m256d_f64[2];
      w = 0;
    }

    inline vec3f &vec3f::operator=( const vec3f &o ) {
      s = o.s;
      return *this;
    }
    inline vec3f &vec3f::operator=( const __m128 &o ) {
      s = _mm_and_ps( o, vec3f_mask );
      return *this;
    }
    inline vec3f &vec3f::operator=( const __m256d &o ) {
      x = (fp32)o.m256d_f64[0];
      y = (fp32)o.m256d_f64[1];
      z = (fp32)o.m256d_f64[2];
      w = 0;
      return *this;
    }
    inline vec3f &vec3f::operator+=( const vec3f &o ) {
      s = _mm_add_ps( s, o.s );
      return *this;
    }
    inline vec3f &vec3f::operator+=( const fp32 o ) {
      s = _mm_add_ps( s, _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ) );
      return *this;
    }
    inline vec3f &vec3f::operator-=( const vec3f &o ) {
      s = _mm_sub_ps( s, o.s );
      return *this;
    }
    inline vec3f &vec3f::operator-=( const fp32 o ) {
      s = _mm_sub_ps( s, _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ) );
      return *this;
    }
    inline vec3f &vec3f::operator*=( const vec3f &o ) {
      s = _mm_mul_ps( s, o.s );
      return *this;
    }
    inline vec3f &vec3f::operator*=( fp32 o ) {
      s = _mm_mul_ps( s, _mm_set_ps1( o ) );
      return *this;
    }
    inline vec3f &vec3f::operator/=( const vec3f &o ) {
      s = _mm_and_ps( _mm_div_ps( s, o.s ), vec3f_mask );
      return *this;
    }
    inline vec3f &vec3f::operator/=( fp32 o ) {
      s = _mm_and_ps( _mm_div_ps( s, _mm_set_ps1( o ) ), vec3f_mask );
      return *this;
    }


    inline __m128  vec3f::to128() const { return s; }
    inline __m256d vec3f::to256d() const {
      __m256d ret;
      ret.m256d_f64[0] = x;
      ret.m256d_f64[1] = y;
      ret.m256d_f64[2] = z;
      ret.m256d_f64[3] = w;
      return ret;
    }

    inline fp32 vec3f::operator()( uint32 n ) { return a[n]; }

    inline bool operator==( const vec3f &a, const vec3f &b ) {
      __m128 t = _mm_cmpeq_ps( a.s, b.s );
      return ( ( ( _mm_movemask_ps( t ) & 7 ) == 7 ) != 0 );
    }

    inline bool operator!=( const vec3f &a, const vec3f &b ) {
      __m128 t = _mm_cmpeq_ps( a.s, b.s );
      return ( ( ( _mm_movemask_ps( t ) & 7 ) != 7 ) != 0 );
    }

    inline bool close( const vec3f &a, const vec3f &b ) {
      return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
    }

    inline vec3f operator-( const vec3f &v ) {
      return vec3f( _mm_sub_ps( _mm_setzero_ps(), v.s ) );
    }


    inline vec3f operator+( const vec3f &a, const vec3f &b ) {
      return vec3f( _mm_add_ps( a.s, b.s ) );
    }

    inline vec3f operator+( const vec3f &v, const fp32 o ) {
      return vec3f( _mm_add_ps( v.s, _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ) ) );
    }

    inline vec3f operator+( const fp32 o, const vec3f &v ) {
      return vec3f( _mm_add_ps( _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ), v.s ) );
    }

    inline vec3f operator-( const vec3f &a, const vec3f &b ) {
      return vec3f( _mm_sub_ps( a.s, b.s ) );
    }
    inline vec3f operator-( const vec3f &v, const fp32 o ) {
      return vec3f( _mm_sub_ps( v.s, _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ) ) );
    }
    inline vec3f operator-( const fp32 o, const vec3f &v ) {
      return vec3f( _mm_sub_ps( _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ), v.s ) );
    }

    inline vec3f operator*( const vec3f &a, const vec3f &b ) {
      return vec3f( _mm_mul_ps( a.s, b.s ) );
    }
    inline vec3f operator*( const vec3f &v, const fp32 o ) {
      return vec3f( _mm_mul_ps( v.s, _mm_set_ps1( o ) ) );
    }
    inline vec3f operator*( const fp32 o, const vec3f &v ) {
      return vec3f( _mm_mul_ps( _mm_set_ps1( o ), v.s ) );
    }

    inline vec3f operator/( const vec3f &a, const vec3f &b ) {
      return vec3f( _mm_div_ps( a.s, b.s ) );
    }
    inline vec3f operator/( const vec3f &v, const fp32 o ) {
      return vec3f( _mm_div_ps( v.s, _mm_set_ps1( o ) ) );
    }
    inline vec3f operator/( const fp32 o, const vec3f &v ) {
      return vec3f( _mm_div_ps( _mm_and_ps( _mm_set_ps1( o ), vec3f_mask ), v.s ) );
    }


    inline fp32 dot( const vec3f &a, const vec3f &b ) {
      __m128 tmp  = _mm_mul_ps( a.s, b.s );
      __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) );
      __m128 sums = _mm_add_ps( tmp, shuf );
      shuf        = _mm_movehl_ps( shuf, sums );
      sums        = _mm_add_ss( sums, shuf );
      return _mm_cvtss_f32( sums );
    }

    inline vec3f cross( const vec3f &a, const vec3f &b ) {
      __m128 t1     = _mm_shuffle_ps( a.s, a.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 ax az ay ]
      __m128 t2     = _mm_shuffle_ps( b.s, b.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 bx bz by ]
      __m128 result = _mm_sub_ps( _mm_mul_ps( a.s, t2 ), //[ 0 az*bx ay*bz ax*by ]
                                  _mm_mul_ps( b.s, t1 )  //[ 0 bz*ax by*az bx*ay ]
      );
      return vec3f( _mm_shuffle_ps( result, result, _MM_SHUFFLE( 3, 0, 2, 1 ) ) );
    }


    inline fp32 len( const vec3f &a ) {
      __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
      __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
      __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
      shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
      sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
      return _mm_cvtss_f32( _mm_sqrt_ps( sums ) );                         // sqrt(DCBA)
    }

    inline fp32 len_sqr( const vec3f &a ) {
      __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
      __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
      __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
      shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
      sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
      return _mm_cvtss_f32( sums );                                        // DCBA
    }

    inline vec3f norm( const vec3f &a ) {
      __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
      __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
      __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
      shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
      sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
      sums        = _mm_set_ps1( _mm_cvtss_f32( _mm_sqrt_ps( sums ) ) );   // __m128(sqrt(DCBA))
      return vec3f( _mm_div_ps( a.s, sums ) );
    }
    inline vec3f clamp( const vec3f &a, const vec3f &min, const vec3f &max ) {
      return vec3f( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
    }
    inline vec3f emin( const vec3f &a, const vec3f &b ) { return vec3f( _mm_min_ps( a.s, b.s ) ); }
    inline vec3f emax( const vec3f &a, const vec3f &b ) { return vec3f( _mm_max_ps( a.s, b.s ) ); }

    inline vec3f sgn( const vec3f &a ) {
      return vec3f( _mm_or_ps( _mm_and_ps( a.s, vec3f_signbits ), vec3f_onebits ) );
    }
  } // namespace vecmath
} // namespace styx