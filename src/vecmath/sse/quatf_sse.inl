#pragma once

#include "helpers/quatf_sse_helpers.inl"

#include <math.h>

namespace styx {
  struct vec3;

  inline quatf::quatf( fp32 i, fp32 j, fp32 k, fp32 r ) { s = _mm_set_ps( r, k, j, i ); }
  inline quatf::quatf( fp32 o ) { s = _mm_set_ps1( o ); }
  inline quatf::quatf( const vec3f &v, fp32 o ) {
    // ( x, y, z, o ) by shuffles; writing r after s would stall the next load of s.
    __m128 oz = _mm_shuffle_ps( _mm_set_ss( o ), v.s, _MM_SHUFFLE( 2, 2, 0, 0 ) ); // [ o o z z ]
    s         = _mm_shuffle_ps( v.s, oz, _MM_SHUFFLE( 0, 2, 1, 0 ) );              // [ x y z o ]
  }
  inline quatf::quatf( const __m128 &d ) { s = d; }
  inline quatf::quatf( const vec_union &d ) { s = helpers::cvt_m128( d ); }

  inline quatf &quatf::operator=( const quatf &o ) {
    VECMATH_CHECK_ALIGN( quatf );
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
  inline quatf &quatf::operator*=( const quatf &o ) {
    s = sse::quatf_mul( *this, o );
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

  inline vec_union_f quatf::to128() const { return *this; }
  inline vec_union   quatf::to256d() const { return helpers::cvt_vec_union( s ); }

  inline fp32 quatf::operator()( uint32 n ) const { return a[n]; }

  inline quatf quatf::identity() { return quatf( 0, 0, 0, 1 ); }
  inline quatf quatf::rotation( const vec3f &unit_axel, fp32 radians ) {
    const sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( unit_axel * sc.sin, sc.cos );
  }
  inline quatf quatf::rotation_x( fp32 radians ) {
    const sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( sc.sin, 0, 0, sc.cos );
  }
  inline quatf quatf::rotation_y( fp32 radians ) {
    const sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( 0, sc.sin, 0, sc.cos );
  }
  inline quatf quatf::rotation_z( fp32 radians ) {
    const sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( 0, 0, sc.sin, sc.cos );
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
  inline quatf operator-( const quatf &v ) {
    return quatf( _mm_xor_ps( v.s, helpers::signs_ps() ) );
  }

  // Binary operators
  inline quatf operator+( const quatf &a, const quatf &b ) {
    return quatf( _mm_add_ps( a.s, b.s ) );
  }
  inline quatf operator-( const quatf &a, const quatf &b ) {
    return quatf( _mm_sub_ps( a.s, b.s ) );
  }
  inline quatf operator*( const quatf &a, const quatf &b ) {
    return quatf( sse::quatf_mul( a, b ) );
  }
  inline quatf operator*( const quatf &a, fp32 b ) {
    return quatf( _mm_mul_ps( a.s, _mm_set_ps1( b ) ) );
  }
  inline quatf operator*( fp32 a, const quatf &b ) {
    return quatf( _mm_mul_ps( _mm_set_ps1( a ), b.s ) );
  }

  inline quatf operator/( const quatf &a, fp32 b ) {
    return quatf( _mm_div_ps( a.s, _mm_set_ps1( b ) ) );
  }

  // operations functions
  // Each in the scalar version's order, with VECMATH_HAS_FMA fused as there (dot4_ss).
  inline fp32 dot( const quatf &a, const quatf &b ) {
    return _mm_cvtss_f32( helpers::dot4_ss( a.s, b.s ) );
  }
  inline fp32 len( const quatf &a ) {
    return _mm_cvtss_f32( _mm_sqrt_ss( helpers::dot4_ss( a.s, a.s ) ) );
  }
  inline fp32  len_sqr( const quatf &a ) { return dot( a, a ); }
  inline quatf norm( const quatf &a ) {
    return quatf( _mm_div_ps( a.s, helpers::sqrt_all_ps( helpers::dot4_ss( a.s, a.s ) ) ) );
  }
  inline quatf clamp( const quatf &a, const quatf &min, const quatf &max ) {
    return quatf( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
  }
  inline quatf emin( const quatf &a, const quatf &b ) { return quatf( _mm_min_ps( a.s, b.s ) ); }
  inline quatf emax( const quatf &a, const quatf &b ) { return quatf( _mm_max_ps( a.s, b.s ) ); }
  inline quatf conj( const quatf &a ) {
    // returns quatf( -a.i, -a.j, -a.k, a.r );
    return quatf( _mm_xor_ps( a.s, helpers::signs_xyz_ps() ) );
  }
  // r * quat( v, 0 ) * conj( r ) with the scalar version's operations, in its order. With
  // rot1( x ) = [ x1 x2 x0 ], rot2( x ) = [ x2 x0 x1 ] and r = [ ri rj rk rr ]:
  //   t   = ( rr v + rot1( r ) rot2( v ) ) - rot2( r ) rot1( v )
  //   tr  = -( ( ri vi + rj vj ) + rk vk ), broadcast
  //   out = ( ( rr t - tr r ) - rot1( t ) rot2( r ) ) + rot2( t ) rot1( r ), w = 0
  // With VECMATH_HAS_FMA every product of t and out but the first is fused into its sum, as the
  // scalar code does (all are lane by lane, so the chain costs no shuffles), and tr's sum is
  // dot3_ss. tr sums the three used lanes only: the unused lane's rr * 0 is NaN for an
  // infinite rr, and could turn the sign of a zero. Lane 3 is "don't care" until the final mask.
  inline vec3f rotate( const vec3f &v, const quatf &r ) {
    __m128 r_rot1 = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ rj rk ri rr ]
    __m128 r_rot2 = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ rk ri rj rr ]
    __m128 rr     = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 3, 3, 3 ) ); // [ rr rr rr rr ]
    __m128 v_rot1 = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ vj vk vi 0 ]
    __m128 v_rot2 = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ vk vi vj 0 ]

    // t = r * quat( v, 0 ): vector part t, real part tr broadcast
    __m128 t  = helpers::mul_add_ps( rr, v.s, _mm_mul_ps( r_rot1, v_rot2 ) );
    t         = helpers::neg_mul_add_ps( r_rot2, v_rot1, t );      // [ ti tj tk .. ]
    __m128 d  = helpers::dot3_ss( r.s, v.s );                      // [ dot .. .. .. ]
    __m128 tr = _mm_shuffle_ps( d, d, _MM_SHUFFLE( 0, 0, 0, 0 ) ); // [ dot dot dot dot ]
    tr        = _mm_xor_ps( tr, _mm_set1_ps( -0.f ) );             // [ tr tr tr tr ]

    // out = t * conj( r ), vector part
    __m128 t_rot1 = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ tj tk ti .. ]
    __m128 t_rot2 = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ tk ti tj .. ]
    __m128 out    = helpers::mul_sub_ps( rr, t, _mm_mul_ps( tr, r.s ) );
    out           = helpers::neg_mul_add_ps( t_rot1, r_rot2, out );
    out           = helpers::mul_add_ps( t_rot2, r_rot1, out );
    vec3f res;
    res.s = _mm_and_ps( out, helpers::mask_xyz_ps() ); // w = 0
    return res;
  }

  // The scalar version's operations in its order, with each cross as
  // rot1( a rot1( b ) - rot1( a ) b ), rot1( x ) = [ x1 x2 x0 ]: three shuffles, and the second
  // cross reuses rot1( r ), so five in all and the broadcast of rr (half the sandwich's).
  //   t'  = r rot1( v ) - rot1( r ) v      [ tz tx ty ] / 2, doubled
  //   c'  = r rot1( t ) - rot1( r ) t      [ cz cx cy ], t = rot1( t' ), rot1( t ) = rot2( t' )
  //   out = ( rr t + v ) + rot1( c' ), w = 0
  // Lane 3 is r's rr times v's or t's 0, minus the same: 0 unless rr is infinite or NaN, and
  // masked at the end.
  inline vec3f rotate_fast( const vec3f &v, const quatf &r ) {
    __m128 r_rot1 = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 0, 2, 1 ) );    // [ rj rk ri rr ]
    __m128 v_rot1 = _mm_shuffle_ps( v.s, v.s, _MM_SHUFFLE( 3, 0, 2, 1 ) );    // [ vj vk vi 0 ]
    __m128 t = helpers::mul_sub_ps( r.s, v_rot1, _mm_mul_ps( r_rot1, v.s ) ); // [ tz tx ty .. ] / 2
    t        = _mm_add_ps( t, t );
    __m128 t_xyz  = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 3, 0, 2, 1 ) ); // [ tx ty tz .. ]
    __m128 t_rot1 = _mm_shuffle_ps( t, t, _MM_SHUFFLE( 3, 1, 0, 2 ) ); // [ ty tz tx .. ]
    __m128 c      = helpers::mul_sub_ps( r.s, t_rot1, _mm_mul_ps( r_rot1, t_xyz ) ); // [ cz cx cy ]
    __m128 rr     = _mm_shuffle_ps( r.s, r.s, _MM_SHUFFLE( 3, 3, 3, 3 ) );           // [ rr .. ]
    __m128 out    = _mm_add_ps(
      helpers::mul_add_ps( rr, t_xyz, v.s ), _mm_shuffle_ps( c, c, _MM_SHUFFLE( 3, 0, 2, 1 ) )
    );
    vec3f res;
    res.s = _mm_and_ps( out, helpers::mask_xyz_ps() ); // w = 0
    return res;
  }

  inline quatf sgn( const quatf &a ) {
    return quatf( _mm_or_ps( _mm_and_ps( a.s, helpers::signs_ps() ), helpers::ones_ps() ) );
  }

} // namespace styx
