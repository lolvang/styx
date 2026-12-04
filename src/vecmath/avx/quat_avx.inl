#pragma once

namespace styx {
  struct vec3;
  inline __m256d quat_signbits() { return _mm256_setr_pd( -0.0, -0.0, -0.0, -0.0 ); }
  inline __m256d quat_onebits() { return _mm256_setr_pd( 1.0, 1.0, 1.0, 1.0 ); }
  inline __m256d quat_vec_mask() {
    return _mm256_castsi256_pd( _mm256_setr_epi64x( -1, -1, -1, 0 ) );
  }
  inline __m256d quat_r_mask() { return _mm256_castsi256_pd( _mm256_setr_epi64x( 0, 0, 0, -1 ) ); }

  inline quat::quat( fp64 i, fp64 j, fp64 k, fp64 r ) { s = _mm256_set_pd( r, k, j, i ); }
  inline quat::quat( fp64 v ) { s = _mm256_set1_pd( v ); }
  inline quat::quat( const vec3 &v, fp64 o ) {
    s = _mm256_and_pd( v.s, quat_vec_mask() );
    r = o;
  }
  inline quat::quat( const __m128 &d ) { s = _mm256_cvtps_pd( d ); }
  inline quat::quat( const __m256d &d ) { s = d; }
  inline quat::quat( const vec_union &d ) : quat( d.s ) {}

  inline quat &quat::operator=( const quat &o ) {
    s = o.s;
    return *this;
  }
  inline quat &quat::operator=( const __m128 &o ) {
    s = _mm256_cvtps_pd( o );
    return *this;
  }
  inline quat &quat::operator=( const __m256d &o ) {
    s = o;
    return *this;
  }
  inline quat &quat::operator+=( const quat &o ) {
    s = _mm256_add_pd( s, o.s );
    return *this;
  }
  inline quat &quat::operator-=( const quat &o ) {
    s = _mm256_sub_pd( s, o.s );
    return *this;
  }
#if defined( VECMATH_HAS_AVX2 )
  inline quat &quat::operator*=( const quat &o ) {
    __m256d io = _mm256_mul_pd( _mm256_set1_pd( i ), o.s );                  // ii ij ik ir
    __m256d jo = _mm256_mul_pd( _mm256_set1_pd( j ), o.s );                  // ji jj jk jr
    __m256d ko = _mm256_mul_pd( _mm256_set1_pd( k ), o.s );                  // ki kj kk kr
    __m256d ro = _mm256_mul_pd( _mm256_set1_pd( r ), o.s );                  // ri rj rk rr
    io         = _mm256_permute4x64_pd( io, _MM_SHUFFLE( 0, 1, 2, 3 ) );     // ir ik ij ii
    jo         = _mm256_permute4x64_pd( jo, _MM_SHUFFLE( 1, 0, 3, 2 ) );     // jk jr ji jj
    ko         = _mm256_permute4x64_pd( ko, _MM_SHUFFLE( 2, 3, 0, 1 ) );     // kj ki kr kk
    io         = _mm256_xor_pd( io, _mm256_set_pd( -0.0, 0.0, -0.0, 0.0 ) ); // ir -ik ij -ii
    jo         = _mm256_xor_pd( jo, _mm256_set_pd( -0.0, -0.0, 0.0, 0.0 ) ); // jk jr -ji -jj
    ko         = _mm256_xor_pd( ko, _mm256_set_pd( -0.0, 0.0, 0.0, -0.0 ) ); // -kj ki kr -kk
    s = _mm256_add_pd( ro, _mm256_add_pd( ko, _mm256_add_pd( jo, io ) ) );   // ro + ko + jo + io
    return *this;
  }
#else
  inline quat &quat::operator*=( const quat &o ) {
    __m256d io = _mm256_mul_pd( _mm256_set1_pd( i ), o.s );                  // ii ij ik ir
    __m256d jo = _mm256_mul_pd( _mm256_set1_pd( j ), o.s );                  // ji jj jk jr
    __m256d ko = _mm256_mul_pd( _mm256_set1_pd( k ), o.s );                  // ki kj kk kr
    __m256d ro = _mm256_mul_pd( _mm256_set1_pd( r ), o.s );                  // ri rj rk rr
    io         = _mm256_permute_pd( io, 0b0101 );                            // ij ii ir ik
    io         = _mm256_permute2f128_pd( io, io, 0b00000001 );               // ir ik ij ii
    jo         = _mm256_permute2f128_pd( jo, jo, 0b00000001 );               // jk jr ji jj
    ko         = _mm256_permute_pd( ko, 0b0101 );                            // kj ki kr kk
    io         = _mm256_xor_pd( io, _mm256_set_pd( -0.0, 0.0, -0.0, 0.0 ) ); // jk jr -ji -jj
    jo         = _mm256_xor_pd( jo, _mm256_set_pd( -0.0, -0.0, 0.0, 0.0 ) ); // ir -ik ij -ii
    ko         = _mm256_xor_pd( ko, _mm256_set_pd( -0.0, 0.0, 0.0, -0.0 ) ); // -kj ki kr -kk
    s = _mm256_add_pd( ro, _mm256_add_pd( ko, _mm256_add_pd( jo, io ) ) );   // ro + ko + jo + io
    return *this;
  }
#endif
  inline quat &quat::operator*=( fp64 o ) {
    s = _mm256_mul_pd( s, _mm256_set1_pd( o ) );
    return *this;
  }
  inline quat &quat::operator/=( const quat &o ) {
    s = _mm256_div_pd( s, o.s );
    return *this;
  }
  inline quat &quat::operator/=( fp64 o ) {
    s = _mm256_div_pd( s, _mm256_set1_pd( o ) );
    return *this;
  }

  inline __m128    quat::to128() const { return _mm256_cvtpd_ps( s ); }
  inline vec_union quat::to256d() const {
    vec_union ret;
    ret.s = s;
    return ret;
  }

  inline fp64 quat::operator()( uint32 n ) { return a[n]; }

  inline quat quat::identity() { return quat( 0, 0, 0, 1 ); }
  inline quat quat::rotation( const vec3 &unit_axel, fp64 radians ) {
    sincos_res64 sc    = sin_cos( radians * 0.5 );
    __m256d      vpart = _mm256_mul_pd( unit_axel.s, _mm256_set1_pd( sc.sin ) );
    __m256d      rpart = _mm256_mul_pd( _mm256_set_pd( 1, 0, 0, 0 ), _mm256_set1_pd( sc.cos ) );
    return quat( _mm256_or_pd( vpart, rpart ) );
  }
  inline quat quat::rotation_x( fp64 radians ) {
    sincos_res64 sc    = sin_cos( radians * 0.5 );
    __m256d      vpart = _mm256_mul_pd( _mm256_set_pd( 0, 0, 0, 1 ), _mm256_set1_pd( sc.sin ) );
    __m256d      rpart = _mm256_mul_pd( _mm256_set_pd( 1, 0, 0, 0 ), _mm256_set1_pd( sc.cos ) );
    return quat( _mm256_or_pd( vpart, rpart ) );
  }
  inline quat quat::rotation_y( fp64 radians ) {
    sincos_res64 sc    = sin_cos( radians * 0.5 );
    __m256d      vpart = _mm256_mul_pd( _mm256_set_pd( 0, 0, 1, 0 ), _mm256_set1_pd( sc.sin ) );
    __m256d      rpart = _mm256_mul_pd( _mm256_set_pd( 1, 0, 0, 0 ), _mm256_set1_pd( sc.cos ) );
    return quat( _mm256_or_pd( vpart, rpart ) );
  }
  inline quat quat::rotation_z( fp64 radians ) {
    sincos_res64 sc    = sin_cos( radians * 0.5 );
    __m256d      vpart = _mm256_mul_pd( _mm256_set_pd( 0, 1, 0, 0 ), _mm256_set1_pd( sc.sin ) );
    __m256d      rpart = _mm256_mul_pd( _mm256_set_pd( 1, 0, 0, 0 ), _mm256_set1_pd( sc.cos ) );
    return quat( _mm256_or_pd( vpart, rpart ) );
  }

  // Unordered, so a NaN element makes == false and != true, as in the scalar code.
  inline bool operator==( const quat &a, const quat &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_UQ );
    return _mm256_movemask_pd( t ) == 0;
  }
  inline bool operator!=( const quat &a, const quat &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_UQ );
    return _mm256_movemask_pd( t ) != 0;
  }
  inline bool close( const quat &a, const quat &b ) {
    return close( a.i, b.i ) && close( a.j, b.j ) && close( a.k, b.k ) && close( a.r, b.r );
  }

  // Unary operators
  inline quat operator-( const quat &v ) {
    return quat( _mm256_sub_pd( _mm256_setzero_pd(), v.s ) );
  }

  // Binary operators
  inline quat operator+( const quat &a, const quat &b ) {
    return quat( _mm256_add_pd( a.s, b.s ) );
  }
  inline quat operator-( const quat &a, const quat &b ) {
    return quat( _mm256_sub_pd( a.s, b.s ) );
  }
#if defined( VECMATH_HAS_AVX2 )
  inline quat operator*( const quat &a, const quat &b ) {
    __m256d io = _mm256_mul_pd( _mm256_set1_pd( a.i ), b.s );                // ii ij ik ir
    __m256d jo = _mm256_mul_pd( _mm256_set1_pd( a.j ), b.s );                // ji jj jk jr
    __m256d ko = _mm256_mul_pd( _mm256_set1_pd( a.k ), b.s );                // ki kj kk kr
    __m256d ro = _mm256_mul_pd( _mm256_set1_pd( a.r ), b.s );                // ri rj rk rr
    io         = _mm256_permute4x64_pd( io, _MM_SHUFFLE( 0, 1, 2, 3 ) );     // ir ik ij ii
    jo         = _mm256_permute4x64_pd( jo, _MM_SHUFFLE( 1, 0, 3, 2 ) );     // ir -ik ij -ii
    ko         = _mm256_permute4x64_pd( ko, _MM_SHUFFLE( 2, 3, 0, 1 ) );     // jk jr ji jj
    io         = _mm256_xor_pd( io, _mm256_set_pd( -0.0, 0.0, -0.0, 0.0 ) ); // jk jr -ji -jj
    jo         = _mm256_xor_pd( jo, _mm256_set_pd( -0.0, -0.0, 0.0, 0.0 ) ); // kj ki kr kk
    ko         = _mm256_xor_pd( ko, _mm256_set_pd( -0.0, 0.0, 0.0, -0.0 ) ); // -kj ki kr -kk
    // ro + ko + jo + io
    return quat( _mm256_add_pd( ro, _mm256_add_pd( ko, _mm256_add_pd( jo, io ) ) ) );
  }
#else
  inline quat operator*( const quat &a, const quat &b ) {
    __m256d io = _mm256_mul_pd( _mm256_set1_pd( a.i ), b.s );                // ii ij ik ir
    __m256d jo = _mm256_mul_pd( _mm256_set1_pd( a.j ), b.s );                // ji jj jk jr
    __m256d ko = _mm256_mul_pd( _mm256_set1_pd( a.k ), b.s );                // ki kj kk kr
    __m256d ro = _mm256_mul_pd( _mm256_set1_pd( a.r ), b.s );                // ri rj rk rr
    io         = _mm256_permute_pd( io, 0b0101 );                            // ij ii ir ik
    io         = _mm256_permute2f128_pd( io, io, 0b00000001 );               // ir ik ij ii
    jo         = _mm256_permute2f128_pd( jo, jo, 0b00000001 );               // jk jr ji jj
    ko         = _mm256_permute_pd( ko, 0b0101 );                            // kj ki kr kk
    io         = _mm256_xor_pd( io, _mm256_set_pd( -0.0, 0.0, -0.0, 0.0 ) ); // jk jr -ji -jj
    jo         = _mm256_xor_pd( jo, _mm256_set_pd( -0.0, -0.0, 0.0, 0.0 ) ); // ir -ik ij -ii
    ko         = _mm256_xor_pd( ko, _mm256_set_pd( -0.0, 0.0, 0.0, -0.0 ) ); // -kj ki kr -kk
    // ro + ko + jo + io
    return quat( _mm256_add_pd( ro, _mm256_add_pd( ko, _mm256_add_pd( jo, io ) ) ) );
  }
#endif
  inline quat operator*( const quat &a, fp64 b ) {
    return quat( _mm256_mul_pd( a.s, _mm256_set1_pd( b ) ) );
  }
  inline quat operator*( fp64 a, const quat &b ) {
    return quat( _mm256_mul_pd( _mm256_set1_pd( a ), b.s ) );
  }

  inline quat operator/( const quat &a, fp64 b ) {
    return quat( _mm256_div_pd( a.s, _mm256_set1_pd( b ) ) );
  }

  // operations functions
  // The sum of the products in the scalar version's order (sum4_sd), so the results are bit for
  // bit the scalar ones.
  inline fp64 dot( const quat &a, const quat &b ) {
    return _mm_cvtsd_f64( sum4_sd( _mm256_mul_pd( a.s, b.s ) ) );
  }
  inline fp64 len( const quat &a ) {
    __m128d s = sum4_sd( _mm256_mul_pd( a.s, a.s ) );
    return _mm_cvtsd_f64( _mm_sqrt_sd( s, s ) );
  }
  inline fp64 len_sqr( const quat &a ) { return dot( a, a ); }
#if defined( VECMATH_HAS_AVX2 )
  // a / l with l = sqrt of the sum, broadcast: one square root, then the scalar version's divides.
  inline quat norm( const quat &a ) {
    __m128d s  = sum4_sd( _mm256_mul_pd( a.s, a.s ) );
    __m256d ll = _mm256_broadcastsd_pd( _mm_sqrt_sd( s, s ) ); // [ l l l l ]
    return quat( _mm256_div_pd( a.s, ll ) );
  }
#else
  // a / l with l = sqrt of the sum, broadcast: one square root, then the scalar version's divides.
  inline quat norm( const quat &a ) {
    __m128d s  = sum4_sd( _mm256_mul_pd( a.s, a.s ) );
    __m128d l  = _mm_movedup_pd( _mm_sqrt_sd( s, s ) );                     // [ l l ]
    __m256d ll = _mm256_insertf128_pd( _mm256_castpd128_pd256( l ), l, 1 ); // [ l l l l ]
    return quat( _mm256_div_pd( a.s, ll ) );
  }
#endif
  inline quat clamp( const quat &a, const quat &min, const quat &max ) {
    return quat( _mm256_min_pd( _mm256_max_pd( min.s, a.s ), max.s ) );
  }
  inline quat emin( const quat &a, const quat &b ) { return quat( _mm256_min_pd( a.s, b.s ) ); }
  inline quat emax( const quat &a, const quat &b ) { return quat( _mm256_max_pd( a.s, b.s ) ); }
  inline quat conj( const quat &a ) {
    __m256d vec = _mm256_sub_pd( _mm256_setzero_pd(), _mm256_and_pd( quat_vec_mask(), a.s ) );
    __m256d r   = _mm256_and_pd( quat_r_mask(), a.s );
    return quat( _mm256_or_pd( vec, r ) );
  }
#if defined( VECMATH_HAS_AVX2 )
  // r * quat( v, 0 ) * conj( r ) with the scalar version's operations, in its order. With
  // rot1( x ) = [ x1 x2 x0 ], rot2( x ) = [ x2 x0 x1 ] and r = [ ri rj rk rr ]:
  //   t   = ( rr v + rot1( r ) rot2( v ) ) - rot2( r ) rot1( v )
  //   tr  = -( ( ri vi + rj vj ) + rk vk )
  //   out = ( ( rr t - tr r ) - rot1( t ) rot2( r ) ) + rot2( t ) rot1( r ), w = 0
  // Lane 3 is "don't care" until the final mask.
  inline vec3 rotate( const vec3 &v, const quat &r ) {
    __m256d r_rot1 = _mm256_permute4x64_pd( r.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ rj rk ri rr ]
    __m256d r_rot2 = _mm256_permute4x64_pd( r.s, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ rk ri rj rr ]
    __m256d rr     = _mm256_permute4x64_pd( r.s, _MM_SHUFFLE( 3, 3, 3, 3 ) ); // [ rr rr rr rr ]
    __m256d v_rot1 = _mm256_permute4x64_pd( v.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ vj vk vi 0 ]
    __m256d v_rot2 = _mm256_permute4x64_pd( v.s, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ vk vi vj 0 ]

    // t = r * quat( v, 0 ): vector part t, real part tr broadcast
    __m256d t    = _mm256_add_pd( _mm256_mul_pd( rr, v.s ), _mm256_mul_pd( r_rot1, v_rot2 ) );
    t            = _mm256_sub_pd( t, _mm256_mul_pd( r_rot2, v_rot1 ) ); // [ ti tj tk .. ]
    __m256d p    = _mm256_mul_pd( r.s, v.s );                           // [ rivi rjvj rkvk 0 ]
    __m256d p_sw = _mm256_permute_pd( p, 0x5 );                         // [ rjvj rivi 0 rkvk ]
    __m256d s    = _mm256_add_pd( p, p_sw );                            // [ p01 p01 p2 p2 ]
    __m256d s_sw = _mm256_permute2f128_pd( s, s, 0x01 );                // [ p2 p2 p01 p01 ]
    __m256d tr   = _mm256_xor_pd( _mm256_add_pd( s, s_sw ), _mm256_set1_pd( -0.0 ) ); // [ tr .. ]

    // out = t * conj( r ), vector part
    __m256d t_rot1 = _mm256_permute4x64_pd( t, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ tj tk ti .. ]
    __m256d t_rot2 = _mm256_permute4x64_pd( t, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ tk ti tj .. ]
    __m256d out    = _mm256_sub_pd( _mm256_mul_pd( rr, t ), _mm256_mul_pd( tr, r.s ) );
    out            = _mm256_sub_pd( out, _mm256_mul_pd( t_rot1, r_rot2 ) );
    out            = _mm256_add_pd( out, _mm256_mul_pd( t_rot2, r_rot1 ) );
    vec3 res;
    res.s = _mm256_blend_pd( out, _mm256_setzero_pd(), 0x8 ); // w = 0
    return res;
  }
#else
  // r * quat( v, 0 ) * conj( r ) with the scalar version's operations, in its order. With
  // rot1( x ) = [ x1 x2 x0 ], rot2( x ) = [ x2 x0 x1 ] and r = [ ri rj rk rr ]:
  //   t   = ( rr v + rot1( r ) rot2( v ) ) - rot2( r ) rot1( v )
  //   tr  = -( ( ri vi + rj vj ) + rk vk )
  //   out = ( ( rr t - tr r ) - rot1( t ) rot2( r ) ) + rot2( t ) rot1( r ), w = 0
  // Lane 3 is "don't care" until the final mask.
  inline vec3 rotate( const vec3 &v, const quat &r ) {
    // rot1 / rot2 from x, its halves swapped and its low half twice (no 4-lane permute in avx)
    __m256d r_sw   = _mm256_permute2f128_pd( r.s, r.s, 0x01 ); // [ rk rr ri rj ]
    __m256d r_lo   = _mm256_permute2f128_pd( r.s, r.s, 0x00 ); // [ ri rj ri rj ]
    __m256d r_hi   = _mm256_permute2f128_pd( r.s, r.s, 0x11 ); // [ rk rr rk rr ]
    __m256d r_rot1 = _mm256_shuffle_pd( r_lo, r_sw, 0x1 );     // [ rj rk ri .. ]
    __m256d r_rot2 = _mm256_shuffle_pd( r_sw, r.s, 0x4 );      // [ rk ri rj .. ]
    __m256d rr     = _mm256_permute_pd( r_hi, 0xF );           // [ rr rr rr rr ]
    __m256d v_sw   = _mm256_permute2f128_pd( v.s, v.s, 0x01 ); // [ vk 0 vi vj ]
    __m256d v_lo   = _mm256_permute2f128_pd( v.s, v.s, 0x00 ); // [ vi vj vi vj ]
    __m256d v_rot1 = _mm256_shuffle_pd( v_lo, v_sw, 0x1 );     // [ vj vk vi .. ]
    __m256d v_rot2 = _mm256_shuffle_pd( v_sw, v.s, 0x4 );      // [ vk vi vj .. ]

    // t = r * quat( v, 0 ): vector part t, real part tr broadcast
    __m256d t    = _mm256_add_pd( _mm256_mul_pd( rr, v.s ), _mm256_mul_pd( r_rot1, v_rot2 ) );
    t            = _mm256_sub_pd( t, _mm256_mul_pd( r_rot2, v_rot1 ) ); // [ ti tj tk .. ]
    __m256d p    = _mm256_mul_pd( r.s, v.s );                           // [ rivi rjvj rkvk 0 ]
    __m256d p_sw = _mm256_permute_pd( p, 0x5 );                         // [ rjvj rivi 0 rkvk ]
    __m256d s    = _mm256_add_pd( p, p_sw );                            // [ p01 p01 p2 p2 ]
    __m256d s_sw = _mm256_permute2f128_pd( s, s, 0x01 );                // [ p2 p2 p01 p01 ]
    __m256d tr   = _mm256_xor_pd( _mm256_add_pd( s, s_sw ), _mm256_set1_pd( -0.0 ) ); // [ tr .. ]

    // out = t * conj( r ), vector part
    __m256d t_sw   = _mm256_permute2f128_pd( t, t, 0x01 ); // [ tk .. ti tj ]
    __m256d t_lo   = _mm256_permute2f128_pd( t, t, 0x00 ); // [ ti tj ti tj ]
    __m256d t_rot1 = _mm256_shuffle_pd( t_lo, t_sw, 0x1 ); // [ tj tk ti .. ]
    __m256d t_rot2 = _mm256_shuffle_pd( t_sw, t, 0x4 );    // [ tk ti tj .. ]
    __m256d out    = _mm256_sub_pd( _mm256_mul_pd( rr, t ), _mm256_mul_pd( tr, r.s ) );
    out            = _mm256_sub_pd( out, _mm256_mul_pd( t_rot1, r_rot2 ) );
    out            = _mm256_add_pd( out, _mm256_mul_pd( t_rot2, r_rot1 ) );
    vec3 res;
    res.s = _mm256_blend_pd( out, _mm256_setzero_pd(), 0x8 ); // w = 0
    return res;
  }
#endif
  inline quat sgn( const quat &a ) {
    return quat( _mm256_or_pd( _mm256_and_pd( a.s, quat_signbits() ), quat_onebits() ) );
  }
} // namespace styx
