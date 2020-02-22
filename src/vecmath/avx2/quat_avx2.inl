#pragma once
#define VECMATH_AVX2
#include "../quat.h"
#include <math.h>

// TODO: whole file uses fp64 implementation, implement avx2 version

namespace styx {
  namespace vecmath {
    using math::close;
    struct vec3;
    static __m256d quat_signbits = _mm256_setr_pd( -0.0, -0.0, -0.0, -0.0 );
    static __m256d quat_onebits  = _mm256_setr_pd( 1.0, 1.0, 1.0, 1.0 );

    inline quat::quat( fp64 i, fp64 j, fp64 k, fp64 r ) {
      this->i = i;
      this->j = j;
      this->k = k;
      this->r = r;
    }
    inline quat::quat( fp64 v ) {
      i = v;
      j = v;
      k = v;
      r = v;
    }
    inline quat::quat( const vec3 &v, fp64 _r ) {
      i = v.i;
      j = v.j;
      k = v.k;
      r = _r;
    }
    inline quat::quat( const __m128 &d ) {
      i = (fp64)d.m128_f32[0];
      j = (fp64)d.m128_f32[1];
      k = (fp64)d.m128_f32[2];
      r = (fp64)d.m128_f32[3];
    }
    inline quat::quat( const __m256d &d ) { s = d; }


    inline quat &quat::operator=( const quat &o ) {
      i = o.i;
      j = o.j;
      k = o.k;
      r = o.r;
      return *this;
    }
    inline quat &quat::operator=( const __m128 &o ) {
      i = (fp64)o.m128_f32[0];
      j = (fp64)o.m128_f32[1];
      k = (fp64)o.m128_f32[2];
      r = (fp64)o.m128_f32[3];
      return *this;
    }
    inline quat &quat::operator=( const __m256d &o ) {
      s = o;
      return *this;
    }
    inline quat &quat::operator+=( const quat &o ) {
      i += o.i;
      j += o.j;
      k += o.k;
      r += o.r;
      return *this;
    }
    inline quat &quat::operator-=( const quat &o ) {
      i -= o.i;
      j -= o.j;
      k -= o.k;
      r -= o.r;
      return *this;
    }
    inline quat &quat::operator*=( const quat &o ) {
      fp64 ii = i * o.i, jj = j * o.j, kk = k * o.k, rr = r * o.r;
      fp64 ri = r * o.i, ir = i * o.r, jk = j * o.k, kj = k * o.j;
      fp64 rj = r * o.j, jr = j * o.r, ki = k * o.i, ik = i * o.k;
      fp64 rk = r * o.k, kr = k * o.r, ij = i * o.j, ji = j * o.i;

      i = ri + ir + jk - kj;
      j = rj + jr + ki - ik;
      k = rk + kr + ij - ji;
      r = rr - ii - jj - kk;
      return *this;
    }
    inline quat &quat::operator*=( fp64 o ) {
      i *= o;
      j *= o;
      k *= o;
      r *= o;
      return *this;
    }
    inline quat &quat::operator/=( const quat &o ) {
      i /= o.i;
      j /= o.j;
      k /= o.k;
      r /= o.r;
      return *this;
    }
    inline quat &quat::operator/=( fp64 o ) {
      i /= o;
      j /= o;
      k /= o;
      r /= o;
      return *this;
    }


    inline __m128 quat::to128() const {
      __m128 ret;
      ret.m128_f32[0] = (float)i;
      ret.m128_f32[1] = (float)j;
      ret.m128_f32[2] = (float)k;
      ret.m128_f32[3] = (float)r;
      return ret;
    }
    inline __m256d quat::to256d() const { return s; }

    inline fp64 quat::operator()( uint32 n ) { return a[n]; }

    inline quat quat::identity() { return quat( 0, 0, 0, 1 ); }
    inline quat quat::rotation( const vec3 &unit_axel, fp64 radians ) {
      fp64 a = radians * 0.5;
      return quat( unit_axel * sin( a ), cos( a ) );
    }
    inline quat quat::rotation_x( fp64 radians ) {
      fp64 a = radians * 0.5;
      return quat( sin( a ), 0, 0, cos( a ) );
    }
    inline quat quat::rotation_y( fp64 radians ) {
      fp64 a = radians * 0.5;
      return quat( 0, sin( a ), 0, cos( a ) );
    }
    inline quat quat::rotation_z( fp64 radians ) {
      fp64 a = radians * 0.5;
      return quat( 0, 0, sin( a ), cos( a ) );
    }

    // Comparison operators
    inline bool operator==( const quat &a, const quat &b ) {
      return a.i == b.i && a.j == b.j && a.k == b.k && a.r == b.r;
    }
    inline bool operator!=( const quat &a, const quat &b ) {
      return a.i != b.i || a.j != b.j || a.k != b.k || a.r != b.r;
    }
    inline bool close( const quat &a, const quat &b ) {
      return close( a.i, b.i ) && close( a.j, b.j ) && close( a.k, b.k ) && close( a.r, b.r );
    }

    // Unary operators
    inline quat operator-( const quat &v ) { return quat( -v.i, -v.j, -v.k, -v.r ); }

    // Binary operators
    inline quat operator+( const quat &a, const quat &b ) {
      return quat( a.i + b.i, a.j + b.j, a.k + b.k, a.r + b.r );
    }
    inline quat operator-( const quat &a, const quat &b ) {
      return quat( a.i - b.i, a.j - b.j, a.k - b.k, a.r - b.r );
    }
    inline quat operator*( const quat &a, const quat &b ) {
      return quat( ( ( a.r * b.i ) + ( a.i * b.r ) + ( a.j * b.k ) - ( a.k * b.j ) ),
                   ( ( a.r * b.j ) + ( a.j * b.r ) + ( a.k * b.i ) - ( a.i * b.k ) ),
                   ( ( a.r * b.k ) + ( a.k * b.r ) + ( a.i * b.j ) - ( a.j * b.i ) ),
                   ( ( a.r * b.r ) - ( a.i * b.i ) - ( a.j * b.j ) - ( a.k * b.k ) ) );
    }
    inline quat operator*( const quat &a, fp64 b ) {
      return quat( a.i * b, a.j * b, a.k * b, a.r * b );
    }
    inline quat operator*( fp64 a, const quat &b ) {
      return quat( a * b.i, a * b.j, a * b.k, a * b.r );
    }

    inline quat operator/( const quat &a, fp64 b ) {
      return quat( a.i / b, a.j / b, a.k / b, a.r / b );
    }

    // operations functions
    inline fp64 dot( const quat &a, const quat &b ) {
      return a.i * b.i + a.j * b.j + a.k * b.k + a.r * b.r;
    }
    inline fp64 len( const quat &a ) {
      return sqrt( a.i * a.i + a.j * a.j + a.k * a.k + a.r * a.r );
    }
    inline fp64 len_sqr( const quat &a ) { return a.i * a.i + a.j * a.j + a.k * a.k + a.r * a.r; }
    inline quat norm( const quat &a ) {
      fp64 l = sqrt( a.i * a.i + a.j * a.j + a.k * a.k + a.r * a.r );
      return quat( a.i / l, a.j / l, a.k / l, a.r / l );
    }
    inline quat clamp( const quat &a, const quat &min, const quat &max ) {
      quat r;
      r.i = clamp( a.i, min.i, max.i );
      r.j = clamp( a.j, min.j, max.j );
      r.k = clamp( a.k, min.k, max.k );
      r.r = clamp( a.r, min.r, max.r );
      return r;
    }
    inline quat emin( const quat &a, const quat &b ) {
      quat r;
      r.i = min_define( a.i, b.i );
      r.j = min_define( a.j, b.j );
      r.k = min_define( a.k, b.k );
      r.r = min_define( a.r, b.r );
      return r;
    }
    inline quat emax( const quat &a, const quat &b ) {
      quat r;
      r.i = max_define( a.i, b.i );
      r.j = max_define( a.j, b.j );
      r.k = max_define( a.k, b.k );
      r.r = max_define( a.r, b.r );
      return r;
    }
    inline quat conj( const quat &a ) { return quat( -a.i, -a.j, -a.k, a.r ); }
    inline vec3 rotate( const vec3 &v, const quat &r ) {
      // returns r*quat(v,0)*conj(r)
      fp64 ti = ( r.r * v.i ) + ( r.j * v.k ) - ( r.k * v.j );
      fp64 tj = ( r.r * v.j ) + ( r.k * v.i ) - ( r.i * v.k );
      fp64 tk = ( r.r * v.k ) + ( r.i * v.j ) - ( r.j * v.i );
      fp64 tr = -( r.i * v.i ) - ( r.j * v.j ) - ( r.k * v.k );

      return vec3( ( ( ti * r.r ) - ( tr * r.i ) - ( tj * r.k ) + ( tk * r.j ) ),
                   ( ( tj * r.r ) - ( tr * r.j ) - ( tk * r.i ) + ( ti * r.k ) ),
                   ( ( tk * r.r ) - ( tr * r.k ) - ( ti * r.j ) + ( tj * r.i ) ) );
    }
    inline quat sgn( const quat &a ) {
      return quat( _mm256_or_pd( _mm256_and_pd( a.s, quat_signbits ), quat_onebits ) );
    }
  } // namespace vecmath
} // namespace styx