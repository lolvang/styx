#pragma once
#include <math.h>

namespace styx {
  inline __m128 quatf_vec_mask() { return _mm_castsi128_ps( _mm_setr_epi32( -1, -1, -1, 0 ) ); }
  inline __m128 quatf_r_mask() { return _mm_castsi128_ps( _mm_setr_epi32( 0, 0, 0, -1 ) ); }

  struct vec3;

  inline __m128 quatf_signbits() { return _mm_setr_ps( -0.f, -0.f, -0.f, -0.f ); }
  inline __m128 quatf_onebits() { return _mm_setr_ps( 1.f, 1.f, 1.f, 1.f ); }

  inline quatf::quatf( fp32 i, fp32 j, fp32 k, fp32 r ) { s = _mm_set_ps( r, k, j, i ); }
  inline quatf::quatf( fp32 o ) { s = _mm_set_ps1( o ); }
  inline quatf::quatf( const vec3f &v, fp32 o ) {
    s = _mm_and_ps( v.s, quatf_vec_mask() );
    r = o;
  }
  inline quatf::quatf( const __m128 &d ) { s = d; }
  inline quatf::quatf( const vec_union &d ) { s = cvt_m128( d ); }

  inline quatf &quatf::operator=( const quatf &o ) {
    s = o.s;
    return *this;
  }
  inline quatf &quatf::operator=( const __m128 &o ) {
    s = o;
    return *this;
  }
  inline quatf &quatf::operator+=( const quatf &o ) {
    s = _mm_add_ps( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator-=( const quatf &o ) {
    s = _mm_sub_ps( s, o.s );
    return *this;
  }
  // The scalar product, ( ro + io ) + ( jo + ko ) in each lane as in the scalar code: io, jo and
  // ko are ai, aj and ak times b in the lane orders below, ro is ar times b, each with the
  // formula's signs. A subtraction is the addition of the negated product, which gives the same
  // bits.
  //   io = ai [ br -bk bj -bi ], jo = aj [ bk br -bi -bj ], ko = ak [ -bj bi br -bk ]
  // With VECMATH_HAS_FMA each pair is fused on its first product, as in the scalar code:
  // fmadd( ar, b, io ) + fmadd( aj', b', ko ), the permutes on b and the signs on the broadcast a
  // elements (-x * y is -( x * y ) exactly).
  inline __m128 quatf_mul( const quatf &a, const quatf &b ) {
    const __m128 sign_i = _mm_setr_ps( 0.f, -0.f, 0.f, -0.f );
    const __m128 sign_j = _mm_setr_ps( 0.f, 0.f, -0.f, -0.f );
    const __m128 sign_k = _mm_setr_ps( -0.f, 0.f, 0.f, -0.f );
#if defined( VECMATH_HAS_FMA )
    __m128 b_i = _mm_shuffle_ps( b.s, b.s, _MM_SHUFFLE( 0, 1, 2, 3 ) );             // br bk bj bi
    __m128 b_j = _mm_shuffle_ps( b.s, b.s, _MM_SHUFFLE( 1, 0, 3, 2 ) );             // bk br bi bj
    __m128 b_k = _mm_shuffle_ps( b.s, b.s, _MM_SHUFFLE( 2, 3, 0, 1 ) );             // bj bi br bk
    __m128 io  = _mm_mul_ps( _mm_xor_ps( _mm_set_ps1( a.i ), sign_i ), b_i );       // ir -ik ij -ii
    __m128 ko  = _mm_mul_ps( _mm_xor_ps( _mm_set_ps1( a.k ), sign_k ), b_k );       // -kj ki kr -kk
    __m128 s0  = _mm_fmadd_ps( _mm_set_ps1( a.r ), b.s, io );                       // ro + io
    __m128 s1  = _mm_fmadd_ps( _mm_xor_ps( _mm_set_ps1( a.j ), sign_j ), b_j, ko ); // jo + ko
    return _mm_add_ps( s0, s1 );
#else
    __m128 io = _mm_mul_ps( _mm_set_ps1( a.i ), b.s );               // ii ij ik ir
    __m128 jo = _mm_mul_ps( _mm_set_ps1( a.j ), b.s );               // ji jj jk jr
    __m128 ko = _mm_mul_ps( _mm_set_ps1( a.k ), b.s );               // ki kj kk kr
    __m128 ro = _mm_mul_ps( _mm_set_ps1( a.r ), b.s );               // ri rj rk rr
    io        = _mm_shuffle_ps( io, io, _MM_SHUFFLE( 0, 1, 2, 3 ) ); // ir ik ij ii
    jo        = _mm_shuffle_ps( jo, jo, _MM_SHUFFLE( 1, 0, 3, 2 ) ); // jk jr ji jj
    ko        = _mm_shuffle_ps( ko, ko, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // kj ki kr kk
    io        = _mm_xor_ps( io, sign_i );                            // ir -ik ij -ii
    jo        = _mm_xor_ps( jo, sign_j );                            // jk jr -ji -jj
    ko        = _mm_xor_ps( ko, sign_k );                            // -kj ki kr -kk
    return _mm_add_ps( _mm_add_ps( ro, io ), _mm_add_ps( jo, ko ) );
#endif
  }

  inline quatf &quatf::operator*=( const quatf &o ) {
    s = quatf_mul( *this, o );
    return *this;
  }
  inline quatf &quatf::operator*=( fp32 o ) {
    s = _mm_mul_ps( s, _mm_set_ps1( o ) );
    return *this;
  }
  inline quatf &quatf::operator/=( const quatf &o ) {
    s = _mm_div_ps( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator/=( fp32 o ) {
    s = _mm_div_ps( s, _mm_set_ps1( o ) );
    return *this;
  }

  inline __m128    quatf::to128() const { return s; }
  inline vec_union quatf::to256d() const { return cvt_vec_union( s ); }

  inline fp32 quatf::operator()( uint32 n ) { return a[n]; }

  inline quatf quatf::identity() { return quatf( 0, 0, 0, 1 ); }
  inline quatf quatf::rotation( const vec3f &unit_axel, fp32 radians ) {
    sincos_res32 sc    = sin_cos( radians * 0.5f );
    __m128       vpart = _mm_mul_ps( unit_axel.s, _mm_set1_ps( sc.sin ) );
    __m128       rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_set1_ps( sc.cos ) );

    // should not be needed as unit_axel should have 4th component = 0
    // vpart = _mm_and_ps( vpart, quatf_vec_mask() );
    return quatf( _mm_or_ps( vpart, rpart ) );
  }
  inline quatf quatf::rotation_x( fp32 radians ) {
    sincos_res32 sc    = sin_cos( radians * 0.5f );
    __m128       vpart = _mm_mul_ps( _mm_set_ps( 0.f, 0.f, 0.f, 1.f ), _mm_set1_ps( sc.sin ) );
    __m128       rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_set1_ps( sc.cos ) );
    return quatf( _mm_or_ps( vpart, rpart ) );
  }
  inline quatf quatf::rotation_y( fp32 radians ) {
    sincos_res32 sc    = sin_cos( radians * 0.5f );
    __m128       vpart = _mm_mul_ps( _mm_set_ps( 0.f, 0.f, 1.f, 0.f ), _mm_set1_ps( sc.sin ) );
    __m128       rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_set1_ps( sc.cos ) );
    return quatf( _mm_or_ps( vpart, rpart ) );
  }
  inline quatf quatf::rotation_z( fp32 radians ) {
    sincos_res32 sc    = sin_cos( radians * 0.5f );
    __m128       vpart = _mm_mul_ps( _mm_set_ps( 0.f, 1.f, 0.f, 0.f ), _mm_set1_ps( sc.sin ) );
    __m128       rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_set1_ps( sc.cos ) );
    return quatf( _mm_or_ps( vpart, rpart ) );
  }

  // Comparison operators
  inline bool operator==( const quatf &a, const quatf &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpeq_ps( a.s, b.s ) ) == 0x0f ) != 0 );
  }
  inline bool operator!=( const quatf &a, const quatf &b ) {
    return ( ( _mm_movemask_ps( _mm_cmpneq_ps( a.s, b.s ) ) ) != 0 );
  }
  inline bool close( const quatf &a, const quatf &b ) {
    return close( a.i, b.i ) && close( a.j, b.j ) && close( a.k, b.k ) && close( a.r, b.r );
  }

  // Unary operators
  inline quatf operator-( const quatf &v ) { return quatf( _mm_sub_ps( _mm_setzero_ps(), v.s ) ); }

  // Binary operators
  inline quatf operator+( const quatf &a, const quatf &b ) {
    return quatf( _mm_add_ps( a.s, b.s ) );
  }
  inline quatf operator-( const quatf &a, const quatf &b ) {
    return quatf( _mm_sub_ps( a.s, b.s ) );
  }
  inline quatf operator*( const quatf &a, const quatf &b ) { return quatf( quatf_mul( a, b ) ); }
  inline quatf operator*( const quatf &a, fp32 b ) {
    return quatf( _mm_mul_ps( a.s, _mm_set_ps1( b ) ) );
  }
  inline quatf operator*( fp32 a, const quatf &b ) {
    return quatf( _mm_mul_ps( _mm_set_ps1( a ), b.s ) );
  }

  inline quatf operator/( const quatf &a, fp32 b ) {
    return quatf( _mm_div_ps( a.s, _mm_set_ps1( b ) ) );
  }

#if defined( VECMATH_HAS_SSE4 )
  // operations functions
  // ( p0 + p1 ) + ( p2 + p3 ): the order of _mm_dp_ps( .., 0xff ), which is much slower, and of
  // the scalar version; with VECMATH_HAS_FMA each pair fused, as the scalar version does.
  inline fp32 dot( const quatf &a, const quatf &b ) {
#if defined( VECMATH_HAS_FMA )
    return _mm_cvtss_f32( dot4_fma_ss( a.s, b.s ) );
#else
    __m128 p = _mm_mul_ps( a.s, b.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) ); // [ p0+p1+p2+p3 .. .. .. ]
    return _mm_cvtss_f32( s );
#endif
  }
  inline fp32 len( const quatf &a ) {
#if defined( VECMATH_HAS_FMA )
    return _mm_cvtss_f32( _mm_sqrt_ss( dot4_fma_ss( a.s, a.s ) ) );
#else
    return _mm_cvtss_f32( _mm_sqrt_ps( _mm_dp_ps( a.s, a.s, 0xff ) ) );
#endif
  }
  inline fp32  len_sqr( const quatf &a ) { return dot( a, a ); }
  inline quatf norm( const quatf &a ) {
    // The sum of dot( a, a ), in the order of _mm_dp_ps( .., 0xff ), whose speed varies from loop
    // to loop. sqrt_ss before the broadcast: clang moves a broadcast of sqrt_ps in front of it.
#if defined( VECMATH_HAS_FMA )
    __m128 s = dot4_fma_ss( a.s, a.s ); // [ s .. .. .. ], as dot( a, a )
#else
    __m128 p = _mm_mul_ps( a.s, a.s );                 // [ p0 p1 p2 p3 ]
    __m128 s = _mm_add_ps( p, _mm_movehdup_ps( p ) );  // [ p0+p1 .. p2+p3 .. ]
    s        = _mm_add_ss( s, _mm_movehl_ps( s, s ) ); // [ s .. .. .. ], as dot( a, a )
#endif
#if defined( VECMATH_FAST_NORM_ON )
    if( fast_norm_ok( s ) ) {
      __m128 r = fast_rsqrt( s ); // [ 1/sqrt(s) .. .. .. ]
      return quatf( _mm_mul_ps( a.s, _mm_shuffle_ps( r, r, _MM_SHUFFLE( 0, 0, 0, 0 ) ) ) );
    }
#endif
    __m128 l = _mm_sqrt_ss( s );                                  // [ sqrt(s) .. .. .. ]
    __m128 b = _mm_shuffle_ps( l, l, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ l l l l ]
    return quatf( _mm_div_ps( a.s, b ) );
  }
#else
  // operations functions
  inline fp32 dot( const quatf &a, const quatf &b ) {
    __m128 tmp  = _mm_mul_ps( a.s, b.s );
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m128 sums = _mm_add_ps( tmp, shuf );
    shuf        = _mm_movehl_ps( shuf, sums );
    sums        = _mm_add_ss( sums, shuf );
    return _mm_cvtss_f32( sums );
  }
  inline fp32 len( const quatf &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
    return _mm_cvtss_f32( _mm_sqrt_ps( sums ) );                         // sqrt(DCBA)
  }
  inline fp32 len_sqr( const quatf &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
    return _mm_cvtss_f32( sums );                                        // DCBA
  }
  inline quatf norm( const quatf &a ) {
    __m128 tmp  = _mm_mul_ps( a.s, a.s );                                // A   B   C   D
    __m128 shuf = _mm_shuffle_ps( tmp, tmp, _MM_SHUFFLE( 2, 3, 0, 1 ) ); // B   A   D   C
    __m128 sums = _mm_add_ps( tmp, shuf );                               // AB  BA  CD  DC
    shuf        = _mm_movehl_ps( shuf, sums );                           // B   A   AB  BA
    sums        = _mm_add_ss( sums, shuf );                              // ABB BAA ABCD DCBA
#if defined( VECMATH_FAST_NORM_ON )
    if( fast_norm_ok( sums ) ) {
      __m128 r = fast_rsqrt( sums ); // 1 / sqrt( s ) in lane 0
      return quatf( _mm_mul_ps( a.s, _mm_shuffle_ps( r, r, _MM_SHUFFLE( 0, 0, 0, 0 ) ) ) );
    }
#endif
    // sqrt_ss before the broadcast: clang moves a broadcast of sqrt_ps in front of it, slower
    __m128 l = _mm_sqrt_ss( sums );                               // sqrt(DCBA) in lane 0
    __m128 b = _mm_shuffle_ps( l, l, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ l l l l ]
    return quatf( _mm_div_ps( a.s, b ) );
  }
#endif
  inline quatf clamp( const quatf &a, const quatf &min, const quatf &max ) {
    return quatf( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
  }
  inline quatf emin( const quatf &a, const quatf &b ) { return quatf( _mm_min_ps( a.s, b.s ) ); }
  inline quatf emax( const quatf &a, const quatf &b ) { return quatf( _mm_max_ps( a.s, b.s ) ); }
  inline quatf conj( const quatf &a ) {
    // returns quatf( -a.i, -a.j, -a.k, a.r );
    __m128 vec = _mm_sub_ps( _mm_setzero_ps(), _mm_and_ps( quatf_vec_mask(), a.s ) );
    __m128 r   = _mm_and_ps( quatf_r_mask(), a.s );
    return quatf( _mm_or_ps( vec, r ) );
  }
  // r * quat( v, 0 ) * conj( r ) with the scalar version's operations, in its order. With
  // rot1( x ) = [ x1 x2 x0 ], rot2( x ) = [ x2 x0 x1 ] and r = [ ri rj rk rr ]:
  //   t   = ( rr v + rot1( r ) rot2( v ) ) - rot2( r ) rot1( v )
  //   tr  = -( ( ri vi + rj vj ) + rk vk ), broadcast
  //   out = ( ( rr t - tr r ) - rot1( t ) rot2( r ) ) + rot2( t ) rot1( r ), w = 0
  // With VECMATH_HAS_FMA every product of t and out but the first is fused into its sum, as the
  // scalar code does (all are lane by lane, so the chain costs no shuffles), and tr's sum is
  // dot3_fma_ss. tr sums the three used lanes only: the unused lane's rr * 0 is NaN for an
  // infinite rr, and could turn the sign of a zero. Lane 3 is "don't care" until the final mask.
  inline vec3f rotate( const vec3f &v, const quatf &r ) {
    __m128 r_rot1 = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ rj rk ri rr ]
    __m128 r_rot2 = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ rk ri rj rr ]
    __m128 rr     = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 3, 3, 3 ) ); // [ rr rr rr rr ]
    __m128 v_rot1 = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ vj vk vi 0 ]
    __m128 v_rot2 = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ vk vi vj 0 ]

    // t = r * quat( v, 0 ): vector part t, real part tr broadcast
#if defined( VECMATH_HAS_FMA )
    __m128 t  = _mm_fmadd_ps( rr, v.s, _mm_mul_ps( r_rot1, v_rot2 ) );
    t         = _mm_fnmadd_ps( r_rot2, v_rot1, t );                // [ ti tj tk .. ]
    __m128 d  = dot3_fma_ss( r.s, v.s );                           // [ dot .. .. .. ]
    __m128 tr = _mm_shuffle_ps( d, d, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ dot dot dot dot ]
#else
    __m128 t  = _mm_add_ps( _mm_mul_ps( rr, v.s ), _mm_mul_ps( r_rot1, v_rot2 ) );
    t         = _mm_sub_ps( t, _mm_mul_ps( r_rot2, v_rot1 ) ); // [ ti tj tk .. ]
    __m128 p  = _mm_mul_ps( r.s, v.s );                        // [ p0 p1 p2 .. ]
    __m128 d  = _mm_add_ss( p, _mm_shuffle_ps( p, p, _MM_SHUFFLE( 1, 1, 1, 1 ) ) ); // [ p0+p1 .. ]
    d         = _mm_add_ss( d, _mm_movehl_ps( p, p ) );                             // [ dot .. ]
    __m128 tr = _mm_shuffle_ps( d, d, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ dot dot dot dot ]
#endif
    tr = _mm_xor_ps( tr, _mm_set1_ps( -0.f ) ); // [ tr tr tr tr ]

    // out = t * conj( r ), vector part
    __m128 t_rot1 = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ tj tk ti .. ]
    __m128 t_rot2 = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ tk ti tj .. ]
#if defined( VECMATH_HAS_FMA )
    __m128 out = _mm_fmsub_ps( rr, t, _mm_mul_ps( tr, r.s ) );
    out        = _mm_fnmadd_ps( t_rot1, r_rot2, out );
    out        = _mm_fmadd_ps( t_rot2, r_rot1, out );
#else
    __m128 out = _mm_sub_ps( _mm_mul_ps( rr, t ), _mm_mul_ps( tr, r.s ) );
    out        = _mm_sub_ps( out, _mm_mul_ps( t_rot1, r_rot2 ) );
    out        = _mm_add_ps( out, _mm_mul_ps( t_rot2, r_rot1 ) );
#endif
    __m128 xyz = _mm_castsi128_ps( _mm_setr_epi32( -1, -1, -1, 0 ) );
    vec3f  res;
    res.s = _mm_and_ps( out, xyz ); // w = 0
    return res;
  }

  inline quatf sgn( const quatf &a ) {
    return quatf( _mm_or_ps( _mm_and_ps( a.s, quatf_signbits() ), quatf_onebits() ) );
  }

} // namespace styx
