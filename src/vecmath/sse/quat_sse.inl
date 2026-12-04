#pragma once

// quat (double) for the levels with SSE2 but without AVX: each operation on the two 128-bit
// halves, h[0] = [ i j ] and h[1] = [ k r ]. Every operation gives the scalar formula's bits.

namespace styx {
  struct vec3;
  inline __m128d quat_signbits() { return _mm_set1_pd( -0.0 ); }
  inline __m128d quat_onebits() { return _mm_set1_pd( 1.0 ); }
  inline __m128d quat_lo_sign() { return _mm_setr_pd( 0.0, -0.0 ); } // flips the high lane

  inline quat::quat( fp64 i, fp64 j, fp64 k, fp64 r ) {
    h[0] = _mm_setr_pd( i, j );
    h[1] = _mm_setr_pd( k, r );
  }
  inline quat::quat( fp64 v ) {
    h[0] = _mm_set1_pd( v );
    h[1] = h[0];
  }
  inline quat::quat( const vec3 &v, fp64 o ) {
    h[0] = v.h[0];
    h[1] = _mm_move_sd( _mm_set1_pd( o ), v.h[1] ); // [ k o ]
  }
  inline quat::quat( const __m128 &d ) {
    h[0] = _mm_cvtps_pd( d );
    h[1] = _mm_cvtps_pd( _mm_movehl_ps( d, d ) );
  }
  inline quat::quat( const vec_union &d ) {
    h[0] = d.h[0];
    h[1] = d.h[1];
  }

  inline quat &quat::operator=( const quat &o ) {
    h[0] = o.h[0];
    h[1] = o.h[1];
    return *this;
  }
  inline quat &quat::operator=( const __m128 &o ) {
    h[0] = _mm_cvtps_pd( o );
    h[1] = _mm_cvtps_pd( _mm_movehl_ps( o, o ) );
    return *this;
  }
  inline quat &quat::operator+=( const quat &o ) {
    h[0] = _mm_add_pd( h[0], o.h[0] );
    h[1] = _mm_add_pd( h[1], o.h[1] );
    return *this;
  }
  inline quat &quat::operator-=( const quat &o ) {
    h[0] = _mm_sub_pd( h[0], o.h[0] );
    h[1] = _mm_sub_pd( h[1], o.h[1] );
    return *this;
  }
  // The scalar product, ( ro + io ) + ( jo + ko ) in each lane as in the scalar code: io, jo and
  // ko are ai, aj and ak times b in the lane orders below, ro is ar times b, each with the
  // formula's signs. A subtraction is the addition of the negated
  // product, which gives the same bits.
  //   io = ai [ br -bk | bj -bi ], jo = aj [ bk br | -bi -bj ], ko = ak [ -bj bi | br -bk ]
  inline quat quat_mul( const quat &a, const quat &b ) {
    __m128d ai  = _mm_set1_pd( a.i );
    __m128d aj  = _mm_set1_pd( a.j );
    __m128d ak  = _mm_set1_pd( a.k );
    __m128d ar  = _mm_set1_pd( a.r );
    __m128d bs0 = _mm_shuffle_pd( b.h[0], b.h[0], 0x1 );   // [ bj bi ]
    __m128d bs1 = _mm_shuffle_pd( b.h[1], b.h[1], 0x1 );   // [ br bk ]
    __m128d hi  = quat_lo_sign();                          // [ 0 -0 ]
    __m128d io0 = _mm_xor_pd( _mm_mul_pd( ai, bs1 ), hi ); // [ ai br, -ai bk ]
    __m128d io1 = _mm_xor_pd( _mm_mul_pd( ai, bs0 ), hi ); // [ ai bj, -ai bi ]
    __m128d jo0 = _mm_mul_pd( aj, b.h[1] );                // [ aj bk, aj br ]
    __m128d jo1 = _mm_mul_pd( aj, b.h[0] );                // [ aj bi, aj bj ], negated
    __m128d ko0 =
      _mm_xor_pd( _mm_mul_pd( ak, bs0 ), _mm_setr_pd( -0.0, 0.0 ) ); // [ -ak bj, ak bi ]
    __m128d ko1 = _mm_xor_pd( _mm_mul_pd( ak, bs1 ), hi );           // [ ak br, -ak bk ]
    __m128d ro0 = _mm_mul_pd( ar, b.h[0] );
    __m128d ro1 = _mm_mul_pd( ar, b.h[1] );
    quat    q;
    // ( ro + io ) + ( jo + ko ); jo + ko in the high half is ko - jo1.
    q.h[0] = _mm_add_pd( _mm_add_pd( ro0, io0 ), _mm_add_pd( jo0, ko0 ) );
    q.h[1] = _mm_add_pd( _mm_add_pd( ro1, io1 ), _mm_sub_pd( ko1, jo1 ) );
    return q;
  }
  inline quat &quat::operator*=( const quat &o ) {
    *this = quat_mul( *this, o );
    return *this;
  }
  inline quat &quat::operator*=( fp64 o ) {
    __m128d oo = _mm_set1_pd( o );
    h[0]       = _mm_mul_pd( h[0], oo );
    h[1]       = _mm_mul_pd( h[1], oo );
    return *this;
  }
  inline quat &quat::operator/=( const quat &o ) {
    h[0] = _mm_div_pd( h[0], o.h[0] );
    h[1] = _mm_div_pd( h[1], o.h[1] );
    return *this;
  }
  inline quat &quat::operator/=( fp64 o ) {
    __m128d oo = _mm_set1_pd( o );
    h[0]       = _mm_div_pd( h[0], oo );
    h[1]       = _mm_div_pd( h[1], oo );
    return *this;
  }

  inline __m128 quat::to128() const {
    return _mm_movelh_ps( _mm_cvtpd_ps( h[0] ), _mm_cvtpd_ps( h[1] ) );
  }
  inline vec_union quat::to256d() const { return *this; }

  inline fp64 quat::operator()( uint32 n ) { return a[n]; }

  inline quat quat::identity() { return quat( 0, 0, 0, 1 ); }
  inline quat quat::rotation( const vec3 &unit_axel, fp64 radians ) {
    sincos_res64 sc = sin_cos( radians * 0.5 );
    return quat( unit_axel * sc.sin, sc.cos );
  }
  inline quat quat::rotation_x( fp64 radians ) {
    sincos_res64 sc = sin_cos( radians * 0.5 );
    return quat( sc.sin, 0, 0, sc.cos );
  }
  inline quat quat::rotation_y( fp64 radians ) {
    sincos_res64 sc = sin_cos( radians * 0.5 );
    return quat( 0, sc.sin, 0, sc.cos );
  }
  inline quat quat::rotation_z( fp64 radians ) {
    sincos_res64 sc = sin_cos( radians * 0.5 );
    return quat( 0, 0, sc.sin, sc.cos );
  }

  // Comparison operators: unordered, so a NaN lane makes == false and != true, as in the scalar
  // code.
  inline bool operator==( const quat &a, const quat &b ) {
    __m128d t = _mm_or_pd( _mm_cmpneq_pd( a.h[0], b.h[0] ), _mm_cmpneq_pd( a.h[1], b.h[1] ) );
    return _mm_movemask_pd( t ) == 0;
  }
  inline bool operator!=( const quat &a, const quat &b ) {
    __m128d t = _mm_or_pd( _mm_cmpneq_pd( a.h[0], b.h[0] ), _mm_cmpneq_pd( a.h[1], b.h[1] ) );
    return _mm_movemask_pd( t ) != 0;
  }
  inline bool close( const quat &a, const quat &b ) {
    return close( a.i, b.i ) && close( a.j, b.j ) && close( a.k, b.k ) && close( a.r, b.r );
  }

  // Unary operators
  inline quat operator-( const quat &v ) {
    quat q;
    q.h[0] = _mm_xor_pd( v.h[0], quat_signbits() );
    q.h[1] = _mm_xor_pd( v.h[1], quat_signbits() );
    return q;
  }

  // Binary operators
  inline quat operator+( const quat &a, const quat &b ) {
    quat q;
    q.h[0] = _mm_add_pd( a.h[0], b.h[0] );
    q.h[1] = _mm_add_pd( a.h[1], b.h[1] );
    return q;
  }
  inline quat operator-( const quat &a, const quat &b ) {
    quat q;
    q.h[0] = _mm_sub_pd( a.h[0], b.h[0] );
    q.h[1] = _mm_sub_pd( a.h[1], b.h[1] );
    return q;
  }
  inline quat operator*( const quat &a, const quat &b ) { return quat_mul( a, b ); }
  inline quat operator*( const quat &a, fp64 b ) {
    __m128d bb = _mm_set1_pd( b );
    quat    q;
    q.h[0] = _mm_mul_pd( a.h[0], bb );
    q.h[1] = _mm_mul_pd( a.h[1], bb );
    return q;
  }
  inline quat operator*( fp64 a, const quat &b ) {
    __m128d aa = _mm_set1_pd( a );
    quat    q;
    q.h[0] = _mm_mul_pd( aa, b.h[0] );
    q.h[1] = _mm_mul_pd( aa, b.h[1] );
    return q;
  }

  inline quat operator/( const quat &a, fp64 b ) {
    __m128d bb = _mm_set1_pd( b );
    quat    q;
    q.h[0] = _mm_div_pd( a.h[0], bb );
    q.h[1] = _mm_div_pd( a.h[1], bb );
    return q;
  }

  // operations functions
  // The sum of the products in the scalar version's order (sum4_sd), so the results are bit for
  // bit the scalar ones.
  inline fp64 dot( const quat &a, const quat &b ) {
    return _mm_cvtsd_f64( sum4_sd( _mm_mul_pd( a.h[0], b.h[0] ), _mm_mul_pd( a.h[1], b.h[1] ) ) );
  }
  inline fp64 len( const quat &a ) {
    __m128d s = sum4_sd( _mm_mul_pd( a.h[0], a.h[0] ), _mm_mul_pd( a.h[1], a.h[1] ) );
    return _mm_cvtsd_f64( _mm_sqrt_sd( s, s ) );
  }
  inline fp64 len_sqr( const quat &a ) { return dot( a, a ); }
  // a / l with l = sqrt of the sum, broadcast: one square root, then the scalar version's divides.
  inline quat norm( const quat &a ) {
    __m128d s = sum4_sd( _mm_mul_pd( a.h[0], a.h[0] ), _mm_mul_pd( a.h[1], a.h[1] ) );
    s         = _mm_sqrt_sd( s, s );
    __m128d l = _mm_unpacklo_pd( s, s ); // [ l l ]
    quat    q;
    q.h[0] = _mm_div_pd( a.h[0], l );
    q.h[1] = _mm_div_pd( a.h[1], l );
    return q;
  }
  inline quat clamp( const quat &a, const quat &min, const quat &max ) {
    quat q;
    q.h[0] = _mm_min_pd( _mm_max_pd( min.h[0], a.h[0] ), max.h[0] );
    q.h[1] = _mm_min_pd( _mm_max_pd( min.h[1], a.h[1] ), max.h[1] );
    return q;
  }
  inline quat emin( const quat &a, const quat &b ) {
    quat q;
    q.h[0] = _mm_min_pd( a.h[0], b.h[0] );
    q.h[1] = _mm_min_pd( a.h[1], b.h[1] );
    return q;
  }
  inline quat emax( const quat &a, const quat &b ) {
    quat q;
    q.h[0] = _mm_max_pd( a.h[0], b.h[0] );
    q.h[1] = _mm_max_pd( a.h[1], b.h[1] );
    return q;
  }
  inline quat conj( const quat &a ) {
    quat q;
    q.h[0] = _mm_xor_pd( a.h[0], quat_signbits() );
    q.h[1] = _mm_xor_pd( a.h[1], _mm_setr_pd( -0.0, 0.0 ) ); // r keeps its sign
    return q;
  }
  // r * quat( v, 0 ) * conj( r ) with the scalar version's operations, in its order; [ x y ] on
  // the low half, z with the _sd forms:
  //   t   = ( rr v + [ rj rk ri ] [ vk vi vj ] ) - [ rk ri rj ] [ vj vk vi ]
  //   s   = -tr = ( ri vi + rj vj ) + rk vk, in both lanes
  //   out = ( ( rr t + s r ) - [ tj tk ti ] [ rk ri rj ] ) + [ tk ti tj ] [ rj rk ri ], w = +0
  // Adding s r gives the bits of the scalar code's subtraction of tr r. Faster than a version that
  // sums s with _sd adds and negates it (clang v1 2.41 against 2.17 ns, MSVC 2.26 against 2.10).
  inline vec3 rotate( const vec3 &v, const quat &r ) {
    __m128d rr    = _mm_unpackhi_pd( r.h[1], r.h[1] );     // [ rr rr ]
    __m128d rj_rk = _mm_shuffle_pd( r.h[0], r.h[1], 0x1 ); // [ rj rk ]
    __m128d rk_ri = _mm_shuffle_pd( r.h[1], r.h[0], 0x0 ); // [ rk ri ]
    __m128d vk_vi = _mm_shuffle_pd( v.h[1], v.h[0], 0x0 ); // [ vk vi ]
    __m128d vj_vk = _mm_shuffle_pd( v.h[0], v.h[1], 0x1 ); // [ vj vk ]

    // t = r * quat( v, 0 ): [ ti tj ], tk, and s = -tr in both lanes
    __m128d t_lo = _mm_add_pd( _mm_mul_pd( rr, v.h[0] ), _mm_mul_pd( rj_rk, vk_vi ) );
    t_lo         = _mm_sub_pd( t_lo, _mm_mul_pd( rk_ri, vj_vk ) );
    __m128d t_hi = _mm_add_sd( _mm_mul_sd( rr, v.h[1] ), _mm_mul_sd( r.h[0], vj_vk ) );
    t_hi         = _mm_sub_sd( t_hi, _mm_mul_sd( rj_rk, v.h[0] ) );
    __m128d p    = _mm_mul_pd( r.h[0], v.h[0] );                 // [ rivi rjvj ]
    __m128d s    = _mm_add_pd( p, _mm_shuffle_pd( p, p, 0x1 ) ); // [ p01 p01 ]
    __m128d rkvk =
      _mm_mul_pd( _mm_unpacklo_pd( r.h[1], r.h[1] ), _mm_unpacklo_pd( v.h[1], v.h[1] ) );
    s = _mm_add_pd( s, rkvk );

    // out = t * conj( r ), vector part
    __m128d tj_tk = _mm_shuffle_pd( t_lo, t_hi, 0x1 ); // [ tj tk ]
    __m128d tk_ti = _mm_shuffle_pd( t_hi, t_lo, 0x0 ); // [ tk ti ]
    __m128d lo    = _mm_add_pd( _mm_mul_pd( t_lo, rr ), _mm_mul_pd( s, r.h[0] ) );
    lo            = _mm_sub_pd( lo, _mm_mul_pd( tj_tk, rk_ri ) );
    lo            = _mm_add_pd( lo, _mm_mul_pd( tk_ti, rj_rk ) );
    __m128d hi    = _mm_add_sd( _mm_mul_sd( t_hi, rr ), _mm_mul_sd( s, r.h[1] ) );
    hi            = _mm_sub_sd( hi, _mm_mul_sd( t_lo, rj_rk ) );
    hi            = _mm_add_sd( hi, _mm_mul_sd( tj_tk, r.h[0] ) );
    vec3 res;
    res.h[0] = lo;
    res.h[1] = _mm_move_sd( _mm_setzero_pd(), hi ); // [ z +0 ]
    return res;
  }
  inline quat sgn( const quat &a ) {
    quat q;
    q.h[0] = _mm_or_pd( _mm_and_pd( a.h[0], quat_signbits() ), quat_onebits() );
    q.h[1] = _mm_or_pd( _mm_and_pd( a.h[1], quat_signbits() ), quat_onebits() );
    return q;
  }
} // namespace styx
