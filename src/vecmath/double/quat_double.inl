#pragma once

#include <math.h>

namespace styx {


  struct vec3;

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
  inline quat::quat( const vec3 &v, fp64 o ) {
    i = v.i;
    j = v.j;
    k = v.k;
    r = o;
  }
  inline quat::quat( const __m128 &d ) {
    i = (fp64)lane( d, 0 );
    j = (fp64)lane( d, 1 );
    k = (fp64)lane( d, 2 );
    r = (fp64)lane( d, 3 );
  }
  inline quat::quat( const vec_union &d ) { vec_union::operator=( d ); }

  inline quat &quat::operator=( const quat &o ) {
    i = o.i;
    j = o.j;
    k = o.k;
    r = o.r;
    return *this;
  }
  inline quat &quat::operator=( const __m128 &o ) {
    i = (fp64)lane( o, 0 );
    j = (fp64)lane( o, 1 );
    k = (fp64)lane( o, 2 );
    r = (fp64)lane( o, 3 );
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
  // The sums of operator*( quat, quat ) below, in the same order.
  inline quat &quat::operator*=( const quat &o ) {
    fp64 ai = i, aj = j, ak = k, ar = r;
    fp64 bi = o.i, bj = o.j, bk = o.k, br = o.r;
    i = ( ar * bi + ai * br ) + ( aj * bk + -ak * bj );
    j = ( ar * bj + -ai * bk ) + ( aj * br + ak * bi );
    k = ( ar * bk + ai * bj ) + ( -aj * bi + ak * br );
    r = ( ar * br + -ai * bi ) + ( -aj * bj + -ak * bk );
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
    return _mm_setr_ps( (float)i, (float)j, (float)k, (float)r );
  }
  inline vec_union quat::to256d() const { return *this; }

  inline fp64 quat::operator()( uint32 n ) { return a[n]; }

  inline quat quat::identity() { return quat( 0, 0, 0, 1 ); }
  inline quat quat::rotation( const vec3 &unit_axel, fp64 radians ) {
    fp64         a  = radians * 0.5;
    sincos_res64 sc = sin_cos( a );
    return quat( unit_axel * sc.sin, sc.cos );
  }
  inline quat quat::rotation_x( fp64 radians ) {
    fp64         a  = radians * 0.5;
    sincos_res64 sc = sin_cos( a );
    return quat( sc.sin, 0, 0, sc.cos );
  }
  inline quat quat::rotation_y( fp64 radians ) {
    fp64         a  = radians * 0.5;
    sincos_res64 sc = sin_cos( a );
    return quat( 0, sc.sin, 0, sc.cos );
  }
  inline quat quat::rotation_z( fp64 radians ) {
    fp64         a  = radians * 0.5;
    sincos_res64 sc = sin_cos( a );
    return quat( 0, 0, sc.sin, sc.cos );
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
  // Each lane is ( ro + io ) + ( jo + ko ): ro = ar times an element of b, io, jo, ko = ai, aj, ak
  // times one, the formula's minus signs on the a factor (-x * y is -( x * y ) exactly, and adding
  // it gives the bits of subtracting x * y). The SIMD code adds the same terms in the same order;
  // pairs instead of a chain of sums make it slightly more accurate.
  inline quat operator*( const quat &a, const quat &b ) {
    fp64 ai = a.i, aj = a.j, ak = a.k, ar = a.r;
    fp64 bi = b.i, bj = b.j, bk = b.k, br = b.r;
    return quat(
      ( ar * bi + ai * br ) + ( aj * bk + -ak * bj ),
      ( ar * bj + -ai * bk ) + ( aj * br + ak * bi ),
      ( ar * bk + ai * bj ) + ( -aj * bi + ak * br ),
      ( ar * br + -ai * bi ) + ( -aj * bj + -ak * bk )
    );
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
  // ( ( ai bi + aj bj ) + ak bk ) + ar br, as ( fmadd( ai, bi, aj bj ) + ak bk ) + ar br: the
  // first pair fused with VECMATH_HAS_FMA, the order of the SIMD code's sum4_sd and dot4_sd. The
  // other products are their own statements, so clang doesn't fuse them into the sum.
  inline fp64 dot( const quat &a, const quat &b ) {
    fp64 k = a.k * b.k;
    fp64 r = a.r * b.r;
    return ( fmadd( a.i, b.i, a.j * b.j ) + k ) + r;
  }
  inline fp64 len( const quat &a ) { return sqrt( dot( a, a ) ); }
  inline fp64 len_sqr( const quat &a ) { return dot( a, a ); }
  inline quat norm( const quat &a ) {
    fp64 l = sqrt( dot( a, a ) );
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

    return vec3(
      ( ( ti * r.r ) - ( tr * r.i ) - ( tj * r.k ) + ( tk * r.j ) ),
      ( ( tj * r.r ) - ( tr * r.j ) - ( tk * r.i ) + ( ti * r.k ) ),
      ( ( tk * r.r ) - ( tr * r.k ) - ( ti * r.j ) + ( tj * r.i ) )
    );
  }
  inline quat sgn( const quat &a ) {
    using std::copysign;
    return quat(
      copysign( 1.0, a.i ), copysign( 1.0, a.j ), copysign( 1.0, a.k ), copysign( 1.0, a.r )
    );
  }

} // namespace styx
