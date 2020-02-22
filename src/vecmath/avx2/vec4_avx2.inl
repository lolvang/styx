#pragma once
#define VECMATH_AVX2
#include "../vec4.h"

namespace styx {
  namespace vecmath {
    using math::close;
    static __m256d vec4_signbits = _mm256_setr_pd( -0.0, -0.0, -0.0, -0.0 );
    static __m256d vec4_onebits  = _mm256_setr_pd( 1.0, 1.0, 1.0, 1.0 );
    inline vec4::vec4( fp64 x, fp64 y, fp64 z, fp64 w ) {
      this->x = x;
      this->y = y;
      this->z = z;
      this->w = w;
    }
    inline vec4::vec4( fp64 v ) { s = _mm256_set1_pd( v ); }
    inline vec4::vec4( const __m128 &d ) { s = _mm256_cvtps_pd( d ); }
    inline vec4::vec4( const __m256d &d ) { s = d; }

    inline vec4 &vec4::operator=( const vec4 &o ) {
      s = o.s;
      return *this;
    }
    inline vec4 &vec4::operator=( const __m128 &o ) {
      s = _mm256_cvtps_pd( o );
      return *this;
    }
    inline vec4 &vec4::operator=( const __m256d &o ) {
      s = o;
      return *this;
    }
    inline vec4 &vec4::operator+=( const vec4 &o ) {
      s = _mm256_add_pd( s, o.s );
      return *this;
    }
    inline vec4 &vec4::operator+=( const fp64 v ) {
      s = _mm256_add_pd( s, _mm256_set1_pd( v ) );
      return *this;
    }
    inline vec4 &vec4::operator-=( const vec4 &o ) {
      s = _mm256_sub_pd( s, o.s );
      return *this;
    }
    inline vec4 &vec4::operator-=( const fp64 v ) {
      s = _mm256_sub_pd( s, _mm256_set1_pd( v ) );
      return *this;
    }
    inline vec4 &vec4::operator*=( const vec4 &o ) {
      s = _mm256_mul_pd( s, o.s );
      return *this;
    }
    inline vec4 &vec4::operator*=( fp64 o ) {
      s = _mm256_mul_pd( s, _mm256_set1_pd( o ) );
      return *this;
    }
    inline vec4 &vec4::operator/=( const vec4 &o ) {
      s = _mm256_div_pd( s, o.s );
      return *this;
    }
    inline vec4 &vec4::operator/=( fp64 o ) {
      s = _mm256_div_pd( s, _mm256_set1_pd( o ) );
      return *this;
    }


    inline __m128  vec4::to128() const { return _mm256_cvtpd_ps( s ); }
    inline __m256d vec4::to256d() const { return s; }

    inline fp64 vec4::operator()( uint32 n ) { return a[n]; }

    inline bool operator==( const vec4 &a, const vec4 &b ) {
      __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_OQ );
      return _mm256_movemask_pd( t ) == 0;
    }

    inline bool operator!=( const vec4 &a, const vec4 &b ) {
      __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_OQ );
      return _mm256_movemask_pd( t ) != 0;
    }

    inline bool close( const vec4 &a, const vec4 &b ) {
      return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z ) && close( a.w, b.w );
    }

    inline vec4 operator-( const vec4 &v ) {
      return vec4( _mm256_sub_pd( _mm256_setzero_pd(), v.s ) );
    }


    inline vec4 operator+( const vec4 &a, const vec4 &b ) {
      return vec4( _mm256_add_pd( a.s, b.s ) );
    }
    inline vec4 operator+( const vec4 &v, const fp64 s ) {
      return vec4( _mm256_add_pd( v.s, _mm256_set1_pd( s ) ) );
    }
    inline vec4 operator+( const fp64 s, const vec4 &v ) {
      return vec4( _mm256_add_pd( _mm256_set1_pd( s ), v.s ) );
    }

    inline vec4 operator-( const vec4 &a, const vec4 &b ) {
      return vec4( _mm256_sub_pd( a.s, b.s ) );
    }
    inline vec4 operator-( const vec4 &v, const fp64 s ) {
      return vec4( _mm256_sub_pd( v.s, _mm256_set1_pd( s ) ) );
    }
    inline vec4 operator-( const fp64 s, const vec4 &v ) {
      return vec4( _mm256_sub_pd( _mm256_set1_pd( s ), v.s ) );
    }

    inline vec4 operator*( const vec4 &a, const vec4 &b ) {
      return vec4( _mm256_mul_pd( a.s, b.s ) );
    }
    inline vec4 operator*( const vec4 &v, const fp64 s ) {
      return vec4( _mm256_mul_pd( v.s, _mm256_set1_pd( s ) ) );
    }
    inline vec4 operator*( const fp64 s, const vec4 &v ) {
      return vec4( _mm256_mul_pd( _mm256_set1_pd( s ), v.s ) );
    }

    inline vec4 operator/( const vec4 &a, const vec4 &b ) {
      return vec4( _mm256_div_pd( a.s, b.s ) );
    }
    inline vec4 operator/( const vec4 &v, const fp64 s ) {
      return vec4( _mm256_div_pd( v.s, _mm256_set1_pd( s ) ) );
    }
    inline vec4 operator/( const fp64 s, const vec4 &v ) {
      return vec4( _mm256_div_pd( _mm256_set1_pd( s ), v.s ) );
    }

    inline fp64 dot( const vec4 &a, const vec4 &b ) {
      __m256d ab = _mm256_mul_pd( a.s, b.s );              //[A B C D]
      __m256d t  = _mm256_permute2f128_pd( ab, ab, 0x21 ); //[C D A B]
      ab         = _mm256_hadd_pd( ab, t );                // AC BD CA DB
      t          = _mm256_hadd_pd( ab, ab );               // ACBD ACBD CADB CADB
      return _mm_cvtsd_f64( _mm256_castpd256_pd128( t ) );
    }


    inline fp64 len( const vec4 &a ) {
      __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
      __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
      aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
      t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
      return _mm_cvtsd_f64( _mm256_castpd256_pd128( _mm256_sqrt_pd( t ) ) );
    }

    inline fp64 len_sqr( const vec4 &a ) {
      __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
      __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
      aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
      t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
      return _mm_cvtsd_f64( _mm256_castpd256_pd128( t ) );
    }

    inline vec4 norm( const vec4 &a ) {
      __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
      __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
      aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
      t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
      return vec4( _mm256_div_pd( a.s, _mm256_sqrt_pd( t ) ) );
    }
    inline vec4 clamp( const vec4 &a, const vec4 &min, const vec4 &max ) {
      return vec4( _mm256_min_pd( _mm256_max_pd( min.s, a.s ), max.s ) );
    }
    inline vec4 emin( const vec4 &a, const vec4 &b ) { return vec4( _mm256_min_pd( a.s, b.s ) ); }
    inline vec4 emax( const vec4 &a, const vec4 &b ) { return vec4( _mm256_max_pd( a.s, b.s ) ); }
    inline vec4 sgn( const vec4 &a ) {
      return vec4( _mm256_or_pd( _mm256_and_pd( a.s, vec4_signbits ), vec4_onebits ) );
    }
  } // namespace vecmath
} // namespace styx