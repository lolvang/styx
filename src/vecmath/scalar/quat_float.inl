#pragma once

#include <math.h>

namespace styx {


  struct vec3f;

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
  inline quatf::quatf( const vec_union &d ) {
    i = (fp32)d.a[0];
    j = (fp32)d.a[1];
    k = (fp32)d.a[2];
    r = (fp32)d.a[3];
  }

  inline quatf &quatf::operator=( const quatf &o ) {
    VECMATH_CHECK_ALIGN( quatf );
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
  // The sums of operator*( quatf, quatf ) below, in the same order.
  inline quatf &quatf::operator*=( const quatf &o ) {
    fp32 ai = i, aj = j, ak = k, ar = r;
    fp32 bi = o.i, bj = o.j, bk = o.k, br = o.r;
    i = helpers::fmadd( ar, bi, ai * br ) + helpers::fmadd( aj, bk, -ak * bj );
    j = helpers::fmadd( ar, bj, -ai * bk ) + helpers::fmadd( aj, br, ak * bi );
    k = helpers::fmadd( ar, bk, ai * bj ) + helpers::fmadd( -aj, bi, ak * br );
    r = helpers::fmadd( ar, br, -ai * bi ) + helpers::fmadd( -aj, bj, -ak * bk );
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

  inline __m128    quatf::to128() const { return s; }
  inline vec_union quatf::to256d() const { return helpers::make_vec_union( i, j, k, r ); }

  inline fp32 quatf::operator()( uint32 n ) const { return a[n]; }

  inline quatf quatf::identity() { return quatf( 0, 0, 0, 1 ); }
  inline quatf quatf::rotation( const vec3f &unit_axel, fp32 radians ) {
    fp32         a  = radians * 0.5f;
    sincos_res32 sc = sin_cos( a );
    return quatf( unit_axel * sc.sin, sc.cos );
  }
  inline quatf quatf::rotation_x( fp32 radians ) {
    fp32         a  = radians * 0.5f;
    sincos_res32 sc = sin_cos( a );
    return quatf( sc.sin, 0, 0, sc.cos );
  }
  inline quatf quatf::rotation_y( fp32 radians ) {
    fp32         a  = radians * 0.5f;
    sincos_res32 sc = sin_cos( a );
    return quatf( 0, sc.sin, 0, sc.cos );
  }
  inline quatf quatf::rotation_z( fp32 radians ) {
    fp32         a  = radians * 0.5f;
    sincos_res32 sc = sin_cos( a );
    return quatf( 0, 0, sc.sin, sc.cos );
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
  // Each lane is ( ro + io ) + ( jo + ko ): ro = ar times an element of b, io, jo, ko = ai, aj, ak
  // times one, the formula's minus signs on the a factor (-x * y is -( x * y ) exactly, and adding
  // it gives the bits of subtracting x * y). With VECMATH_HAS_FMA each pair is fused on its first
  // product, fmadd( ar, b., io ) + fmadd( aj, b., ko ). The SIMD code adds the same terms in the
  // same order; pairs instead of a chain of sums make it slightly more accurate.
  inline quatf operator*( const quatf &a, const quatf &b ) {
    fp32 ai = a.i, aj = a.j, ak = a.k, ar = a.r;
    fp32 bi = b.i, bj = b.j, bk = b.k, br = b.r;
    return quatf(
      helpers::fmadd( ar, bi, ai * br ) + helpers::fmadd( aj, bk, -ak * bj ),
      helpers::fmadd( ar, bj, -ai * bk ) + helpers::fmadd( aj, br, ak * bi ),
      helpers::fmadd( ar, bk, ai * bj ) + helpers::fmadd( -aj, bi, ak * br ),
      helpers::fmadd( ar, br, -ai * bi ) + helpers::fmadd( -aj, bj, -ak * bk )
    );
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
  // ( ai bi + aj bj ) + ( ak bk + ar br ), each pair fused with VECMATH_HAS_FMA: the order of the
  // sse code's sum, so every level of a family gives the same bits.
  inline fp32 dot( const quatf &a, const quatf &b ) {
    return helpers::fmadd( a.i, b.i, a.j * b.j ) + helpers::fmadd( a.k, b.k, a.r * b.r );
  }
  inline fp32  len( const quatf &a ) { return sqrt( dot( a, a ) ); }
  inline fp32  len_sqr( const quatf &a ) { return dot( a, a ); }
  inline quatf norm( const quatf &a ) {
    fp32 l = sqrt( dot( a, a ) );
    return quatf( a.i / l, a.j / l, a.k / l, a.r / l );
  }
  inline quatf clamp( const quatf &a, const quatf &min, const quatf &max ) {
    quatf r;
    r.i = clampf( a.i, min.i, max.i );
    r.j = clampf( a.j, min.j, max.j );
    r.k = clampf( a.k, min.k, max.k );
    r.r = clampf( a.r, min.r, max.r );
    return r;
  }
  inline quatf emin( const quatf &a, const quatf &b ) {
    quatf r;
    r.i = min_define( a.i, b.i );
    r.j = min_define( a.j, b.j );
    r.k = min_define( a.k, b.k );
    r.r = min_define( a.r, b.r );
    return r;
  }
  inline quatf emax( const quatf &a, const quatf &b ) {
    quatf r;
    r.i = max_define( a.i, b.i );
    r.j = max_define( a.j, b.j );
    r.k = max_define( a.k, b.k );
    r.r = max_define( a.r, b.r );
    return r;
  }
  inline quatf conj( const quatf &a ) { return quatf( -a.i, -a.j, -a.k, a.r ); }
  // r * quat( v, 0 ) * conj( r ). With VECMATH_HAS_FMA every product of t and of the result but
  // the first of each sum is fused into it (a chain: in the SIMD code the sums are lane by lane, so
  // it costs no shuffles), and tr = -dot( r.ijk, v ) as vec3's dot: fmadd( ri, vi, rj vj ) + rk vk.
  // The SIMD code computes the same operations in the same order.
  inline vec3f rotate( const vec3f &v, const quatf &r ) {
    fp32 ti = helpers::fnmadd( r.k, v.j, helpers::fmadd( r.r, v.i, r.j * v.k ) );
    fp32 tj = helpers::fnmadd( r.i, v.k, helpers::fmadd( r.r, v.j, r.k * v.i ) );
    fp32 tk = helpers::fnmadd( r.j, v.i, helpers::fmadd( r.r, v.k, r.i * v.j ) );
    fp32 rk = r.k * v.k; // its own statement, so clang doesn't fuse it into the sum
    fp32 tr = -( helpers::fmadd( r.i, v.i, r.j * v.j ) + rk );

    return vec3f(
      helpers::fmadd( tk, r.j, helpers::fnmadd( tj, r.k, helpers::fmsub( ti, r.r, tr * r.i ) ) ),
      helpers::fmadd( ti, r.k, helpers::fnmadd( tk, r.i, helpers::fmsub( tj, r.r, tr * r.j ) ) ),
      helpers::fmadd( tj, r.i, helpers::fnmadd( ti, r.j, helpers::fmsub( tk, r.r, tr * r.k ) ) )
    );
  }
  // t = 2 cross( u, v ) with u = r.ijk (cross's fmsub( a, b, c d ), then doubled: exact), result
  // fmadd( r.r, t, v ) + cross( u, t ). The SIMD code computes the same operations in the same
  // order.
  inline vec3f rotate_fast( const vec3f &v, const quatf &r ) {
    fp32 tx = helpers::fmsub( r.j, v.z, r.k * v.y );
    fp32 ty = helpers::fmsub( r.k, v.x, r.i * v.z );
    fp32 tz = helpers::fmsub( r.i, v.y, r.j * v.x );
    tx      = tx + tx;
    ty      = ty + ty;
    tz      = tz + tz;
    fp32 cx = helpers::fmsub( r.j, tz, r.k * ty );
    fp32 cy = helpers::fmsub( r.k, tx, r.i * tz );
    fp32 cz = helpers::fmsub( r.i, ty, r.j * tx );
    return vec3f(
      helpers::fmadd( r.r, tx, v.x ) + cx, helpers::fmadd( r.r, ty, v.y ) + cy,
      helpers::fmadd( r.r, tz, v.z ) + cz
    );
  }
  inline quatf sgn( const quatf &a ) {
    using std::copysign;
    return quatf(
      copysign( 1.f, a.i ), copysign( 1.f, a.j ), copysign( 1.f, a.k ), copysign( 1.f, a.r )
    );
  }

} // namespace styx
