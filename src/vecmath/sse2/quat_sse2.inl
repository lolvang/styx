#pragma once
#define VECMATH_SSE2
#include "../quatf.h"
#include <math.h>

// TODO: whole file uses fp32 implementation, implement sse2 version

namespace styx {
  namespace vecmath {
    using math::close;
    struct vec3;
    static __m128 quatf_signbits = _mm_setr_ps( -0.f, -0.f, -0.f, -0.f );
    static __m128 quatf_onebits  = _mm_setr_ps( 1.f, 1.f, 1.f, 1.f );

    inline quatf::quatf( fp32 i, fp32 j, fp32 k, fp32 r ) {
      this->i = i;
      this->j = j;
      this->k = k;
      this->r = r;
    }
    inline quatf::quatf( fp32 o ) {
      i = o;
      j = o;
      k = o;
      r = o;
    }
    inline quatf::quatf( const vec3f &v, fp32 o ) {
      i = v.i;
      j = v.j;
      k = v.k;
      r = o;
    }
    inline quatf::quatf( const __m128 &d ) { s = d; }
    inline quatf::quatf( const __m256d &d ) {
      i = (fp32)d.m256d_f64[0];
      j = (fp32)d.m256d_f64[1];
      k = (fp32)d.m256d_f64[2];
      r = (fp32)d.m256d_f64[3];
    }


    inline quatf &quatf::operator=( const quatf &o ) {
      i = o.i;
      j = o.j;
      k = o.k;
      r = o.r;
      return *this;
    }
    inline quatf &quatf::operator=( const __m128 &o ) {
      s = o;
      return *this;
    }
    inline quatf &quatf::operator=( const __m256d &o ) {
      i = (fp32)o.m256d_f64[0];
      j = (fp32)o.m256d_f64[1];
      k = (fp32)o.m256d_f64[2];
      r = (fp32)o.m256d_f64[3];
      return *this;
    }
    inline quatf &quatf::operator+=( const quatf &o ) {
      i += o.i;
      j += o.j;
      k += o.k;
      r += o.r;
      return *this;
    }
    inline quatf &quatf::operator-=( const quatf &o ) {
      i -= o.i;
      j -= o.j;
      k -= o.k;
      r -= o.r;
      return *this;
    }
    inline quatf &quatf::operator*=( const quatf &o ) {
      fp32 ii = i * o.i, jj = j * o.j, kk = k * o.k, rr = r * o.r;
      fp32 ri = r * o.i, ir = i * o.r, jk = j * o.k, kj = k * o.j;
      fp32 rj = r * o.j, jr = j * o.r, ki = k * o.i, ik = i * o.k;
      fp32 rk = r * o.k, kr = k * o.r, ij = i * o.j, ji = j * o.i;

      i = ri + ir + jk - kj;
      j = rj + jr + ki - ik;
      k = rk + kr + ij - ji;
      r = rr - ii - jj - kk;
      return *this;
    }
    inline quatf &quatf::operator*=( fp32 o ) {
      i *= o;
      j *= o;
      k *= o;
      r *= o;
      return *this;
    }
    inline quatf &quatf::operator/=( const quatf &o ) {
      i /= o.i;
      j /= o.j;
      k /= o.k;
      r /= o.r;
      return *this;
    }
    inline quatf &quatf::operator/=( fp32 o ) {
      i /= o;
      j /= o;
      k /= o;
      r /= o;
      return *this;
    }


    inline __m128  quatf::to128() const { return s; }
    inline __m256d quatf::to256d() const {
      __m256d ret;
      ret.m256d_f64[0] = i;
      ret.m256d_f64[1] = j;
      ret.m256d_f64[2] = k;
      ret.m256d_f64[3] = r;
      return ret;
    }


    inline fp32 quatf::operator()( uint32 n ) { return a[n]; }

    inline quatf quatf::identity() { return quatf( 0, 0, 0, 1 ); }
    inline quatf quatf::rotation( const vec3f &unit_axel, fp32 radians ) {
      fp32 a = radians * 0.5f;
      return quatf( unit_axel * sinf( a ), cosf( a ) );
    }
    inline quatf quatf::rotation_x( fp32 radians ) {
      fp32 a = radians * 0.5f;
      return quatf( sinf( a ), 0, 0, cosf( a ) );
    }
    inline quatf quatf::rotation_y( fp32 radians ) {
      fp32 a = radians * 0.5f;
      return quatf( 0, sinf( a ), 0, cosf( a ) );
    }
    inline quatf quatf::rotation_z( fp32 radians ) {
      fp32 a = radians * 0.5f;
      return quatf( 0, 0, sinf( a ), cosf( a ) );
    }

    // Comparison operators
    inline bool operator==( const quatf &a, const quatf &b ) {
      return a.i == b.i && a.j == b.j && a.k == b.k && a.r == b.r;
    }
    inline bool operator!=( const quatf &a, const quatf &b ) {
      return a.i != b.i || a.j != b.j || a.k != b.k || a.r != b.r;
    }
    inline bool close( const quatf &a, const quatf &b ) {
      return close( a.i, b.i ) && close( a.j, b.j ) && close( a.k, b.k ) && close( a.r, b.r );
    }

    // Unary operators
    inline quatf operator-( const quatf &v ) { return quatf( -v.i, -v.j, -v.k, -v.r ); }

    // Binary operators
    inline quatf operator+( const quatf &a, const quatf &b ) {
      return quatf( a.i + b.i, a.j + b.j, a.k + b.k, a.r + b.r );
    }
    inline quatf operator-( const quatf &a, const quatf &b ) {
      return quatf( a.i - b.i, a.j - b.j, a.k - b.k, a.r - b.r );
    }
    inline quatf operator*( const quatf &a, const quatf &b ) {
      return quatf( ( ( a.r * b.i ) + ( a.i * b.r ) + ( a.j * b.k ) - ( a.k * b.j ) ),
                    ( ( a.r * b.j ) + ( a.j * b.r ) + ( a.k * b.i ) - ( a.i * b.k ) ),
                    ( ( a.r * b.k ) + ( a.k * b.r ) + ( a.i * b.j ) - ( a.j * b.i ) ),
                    ( ( a.r * b.r ) - ( a.i * b.i ) - ( a.j * b.j ) - ( a.k * b.k ) ) );
    }
    inline quatf operator*( const quatf &a, fp32 b ) {
      return quatf( a.i * b, a.j * b, a.k * b, a.r * b );
    }
    inline quatf operator*( fp32 a, const quatf &b ) {
      return quatf( a * b.i, a * b.j, a * b.k, a * b.r );
    }

    inline quatf operator/( const quatf &a, fp32 b ) {
      return quatf( a.i / b, a.j / b, a.k / b, a.r / b );
    }

    // operations functions
    inline fp32 dot( const quatf &a, const quatf &b ) {
      return a.i * b.i + a.j * b.j + a.k * b.k + a.r * b.r;
    }
    inline fp32 len( const quatf &a ) {
      return sqrt( a.i * a.i + a.j * a.j + a.k * a.k + a.r * a.r );
    }
    inline fp32  len_sqr( const quatf &a ) { return a.i * a.i + a.j * a.j + a.k * a.k + a.r * a.r; }
    inline quatf norm( const quatf &a ) {
      fp32 l = sqrt( a.i * a.i + a.j * a.j + a.k * a.k + a.r * a.r );
      return quatf( a.i / l, a.j / l, a.k / l, a.r / l );
    }
    inline quatf clamp( const quatf &a, const quatf &min, const quatf &max ) {
      quatf ret;
      ret.i = clampf( a.i, min.i, max.i );
      ret.j = clampf( a.j, min.j, max.j );
      ret.k = clampf( a.k, min.k, max.k );
      ret.r = clampf( a.r, min.r, max.r );
      return ret;
    }
    inline quatf emin( const quatf &a, const quatf &b ) {
      quatf ret;
      ret.i = min_define( a.i, b.i );
      ret.j = min_define( a.j, b.j );
      ret.k = min_define( a.k, b.k );
      ret.r = min_define( a.r, b.r );
      return ret;
    }
    inline quatf emax( const quatf &a, const quatf &b ) {
      quatf ret;
      ret.i = max_define( a.i, b.i );
      ret.j = max_define( a.j, b.j );
      ret.k = max_define( a.k, b.k );
      ret.r = max_define( a.r, b.r );
      return ret;
    }
    inline quatf conj( const quatf &a ) { return quatf( -a.i, -a.j, -a.k, a.r ); }
    inline vec3f rotate( const vec3f &v, const quatf &r ) {
      // returns r*quatf(v,0)*conj(r)
      fp32 ti = ( r.r * v.i ) + ( r.j * v.k ) - ( r.k * v.j );
      fp32 tj = ( r.r * v.j ) + ( r.k * v.i ) - ( r.i * v.k );
      fp32 tk = ( r.r * v.k ) + ( r.i * v.j ) - ( r.j * v.i );
      fp32 tr = -( r.i * v.i ) - ( r.j * v.j ) - ( r.k * v.k );

      return vec3f( ( ( ti * r.r ) - ( tr * r.i ) - ( tj * r.k ) + ( tk * r.j ) ),
                    ( ( tj * r.r ) - ( tr * r.j ) - ( tk * r.i ) + ( ti * r.k ) ),
                    ( ( tk * r.r ) - ( tr * r.k ) - ( ti * r.j ) + ( tj * r.i ) ) );
    }

    inline quatf sgn( const quatf &a ) {
      return quatf( _mm_or_ps( _mm_and_ps( a.s, quatf_signbits ), quatf_onebits ) );
    }
  } // namespace vecmath
} // namespace styx