#pragma once

namespace styx {

  namespace neon {
    // Quaternion product matching scalar FMA pairs bit for bit:
    //   i = fma( ar, bi,  ai*br ) + fma(  aj, bk, -ak*bj )
    //   j = fma( ar, bj, -ai*bk ) + fma(  aj, br,  ak*bi )
    //   k = fma( ar, bk,  ai*bj ) + fma( -aj, bi,  ak*br )
    //   r = fma( ar, br, -ai*bi ) + fma( -aj, bj, -ak*bk )
    inline float32x4_t quatf_mul( float32x4_t a, float32x4_t b ) {
      const uint32x4_t s0101 = { 0u, 0x80000000u, 0u, 0x80000000u };
      const uint32x4_t s0011 = { 0u, 0u, 0x80000000u, 0x80000000u };
      const uint32x4_t s1001 = { 0x80000000u, 0u, 0u, 0x80000000u };
      float32x4_t      b_ext = vextq_f32( b, b, 2 );                  // [ bk br bi bj ]
      float32x4_t      b1    = xor_f32( vrev64q_f32( b_ext ), s0101 ); // [ br -bk bj -bi ]
      float32x4_t      b2    = xor_f32( b_ext, s0011 );                // [ bk br -bi -bj ]
      float32x4_t      b3    = xor_f32( vrev64q_f32( b ), s1001 );     // [ -bj bi br -bk ]
      float32x4_t      p0    = vfmaq_laneq_f32( vmulq_laneq_f32( b1, a, 0 ), b, a, 3 );
      float32x4_t      p1    = vfmaq_laneq_f32( vmulq_laneq_f32( b3, a, 2 ), b2, a, 1 );
      return vaddq_f32( p0, p1 );
    }
  } // namespace neon

  inline quatf::quatf( fp32 i, fp32 j, fp32 k, fp32 r ) { s = neon::make_f32x4( i, j, k, r ); }
  inline quatf::quatf( fp32 o ) { s = vdupq_n_f32( o ); }
  inline quatf::quatf( const vec3f &v, fp32 o ) { s = vsetq_lane_f32( o, v.s, 3 ); }
  inline quatf::quatf( const float32x4_t &d ) { s = d; }
  inline quatf::quatf( const vec_union &d ) { s = helpers::cvt_f32x4( d ); }

  inline quatf &quatf::operator=( const quatf &o ) {
    VECMATH_CHECK_ALIGN( quatf );
    s = o.s;
    return *this;
  }
  inline quatf &quatf::operator=( const float32x4_t &o ) {
    s = o;
    return *this;
  }
  inline quatf &quatf::operator+=( const quatf &o ) {
    s = vaddq_f32( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator-=( const quatf &o ) {
    s = vsubq_f32( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator*=( const quatf &o ) {
    s = neon::quatf_mul( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator*=( fp32 o ) {
    s = vmulq_n_f32( s, o );
    return *this;
  }
  inline quatf &quatf::operator/=( const quatf &o ) {
    s = vdivq_f32( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator/=( fp32 o ) {
    s = vdivq_f32( s, vdupq_n_f32( o ) );
    return *this;
  }

  inline vec_union_f quatf::to128() const { return *this; }
  inline vec_union   quatf::to256d() const { return helpers::cvt_vec_union( s ); }

  inline fp32 quatf::operator()( uint32 n ) const { return a[n]; }

  inline quatf quatf::identity() { return quatf( 0.0f, 0.0f, 0.0f, 1.0f ); }
  inline quatf quatf::rotation( const vec3f &unit_axel, fp32 radians ) {
    sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( vsetq_lane_f32( sc.cos, vmulq_n_f32( unit_axel.s, sc.sin ), 3 ) );
  }
  inline quatf quatf::rotation_x( fp32 radians ) {
    sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( sc.sin, 0.0f, 0.0f, sc.cos );
  }
  inline quatf quatf::rotation_y( fp32 radians ) {
    sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( 0.0f, sc.sin, 0.0f, sc.cos );
  }
  inline quatf quatf::rotation_z( fp32 radians ) {
    sincos_res32 sc = sin_cos( radians * 0.5f );
    return quatf( 0.0f, 0.0f, sc.sin, sc.cos );
  }

  inline bool operator==( const quatf &a, const quatf &b ) {
    return neon::all_eq_f32( a.s, b.s );
  }
  inline bool operator!=( const quatf &a, const quatf &b ) {
    return !neon::all_eq_f32( a.s, b.s );
  }
  inline bool close( const quatf &a, const quatf &b ) {
    return close( a.i, b.i ) && close( a.j, b.j ) && close( a.k, b.k ) && close( a.r, b.r );
  }

  inline quatf operator-( const quatf &v ) { return quatf( vnegq_f32( v.s ) ); }
  inline quatf operator+( const quatf &a, const quatf &b ) { return quatf( vaddq_f32( a.s, b.s ) ); }
  inline quatf operator-( const quatf &a, const quatf &b ) { return quatf( vsubq_f32( a.s, b.s ) ); }
  inline quatf operator*( const quatf &a, const quatf &b ) {
    return quatf( neon::quatf_mul( a.s, b.s ) );
  }
  inline quatf operator*( const quatf &a, fp32 b ) { return quatf( vmulq_n_f32( a.s, b ) ); }
  inline quatf operator*( fp32 a, const quatf &b ) { return quatf( vmulq_n_f32( b.s, a ) ); }
  inline quatf operator/( const quatf &a, fp32 b ) {
    return quatf( vdivq_f32( a.s, vdupq_n_f32( b ) ) );
  }

  inline fp32  dot( const quatf &a, const quatf &b ) { return neon::dot4_f32( a.s, b.s ); }
  inline fp32  len( const quatf &a ) { return std::sqrt( dot( a, a ) ); }
  inline fp32  len_sqr( const quatf &a ) { return dot( a, a ); }
  inline quatf norm( const quatf &a ) {
    return quatf( vdivq_f32( a.s, vdupq_n_f32( std::sqrt( dot( a, a ) ) ) ) );
  }

  inline quatf clamp( const quatf &a, const quatf &min, const quatf &max ) {
    return quatf( neon::emin_f32( neon::emax_f32( min.s, a.s ), max.s ) );
  }
  inline quatf emin( const quatf &a, const quatf &b ) { return quatf( neon::emin_f32( a.s, b.s ) ); }
  inline quatf emax( const quatf &a, const quatf &b ) { return quatf( neon::emax_f32( a.s, b.s ) ); }
  inline quatf conj( const quatf &a ) {
    return quatf( neon::xor_f32( a.s, neon::signs_xyz_u32() ) );
  }

  // Matches scalar FMA order bit for bit:
  //   t   = fnmadd( r_rot2, v_rot1, fmadd( rr, v, r_rot1 * v_rot2 ) )
  //   tr  = -dot3( r, v )
  //   out = fmadd( t_rot2, r_rot1, fnmadd( t_rot1, r_rot2, fmsub( t, rr, tr * r ) ) )
  inline vec3f rotate( const vec3f &v, const quatf &r ) {
    float32x4_t r1 = neon::rot1_xyz_f32( r.s ); // [ rj rk ri rr ]
    float32x4_t r2 = neon::rot2_xyz_f32( r.s ); // [ rk ri rj rr ]
    float32x4_t v1 = neon::rot1_xyz_f32( v.s ); // [ vj vk vi 0 ]
    float32x4_t v2 = neon::rot2_xyz_f32( v.s ); // [ vk vi vj 0 ]

    float32x4_t t  = vfmaq_laneq_f32( vmulq_f32( r1, v2 ), v.s, r.s, 3 );
    t              = vfmsq_f32( t, r2, v1 );
    fp32        tr = -neon::dot3_f32( r.s, v.s );

    float32x4_t t1  = neon::rot1_xyz_f32( t );
    float32x4_t t2  = neon::rot2_xyz_f32( t );
    float32x4_t out = vfmaq_laneq_f32( vnegq_f32( vmulq_n_f32( r.s, tr ) ), t, r.s, 3 );
    out             = vfmsq_f32( out, t1, r2 );
    out             = vfmaq_f32( out, t2, r1 );
    return neon::vec3f_raw( neon::keep_xyz_f32( out ) );
  }

  // Matches scalar FMA order bit for bit:
  //   t = 2 * cross( r.ijk, v ), out = fmadd( r.r, t, v ) + cross( r.ijk, t )
  inline vec3f rotate_fast( const vec3f &v, const quatf &r ) {
    float32x4_t r1 = neon::rot1_xyz_f32( r.s ); // [ rj rk ri rr ]
    float32x4_t r2 = neon::rot2_xyz_f32( r.s ); // [ rk ri rj rr ]
    float32x4_t v1 = neon::rot1_xyz_f32( v.s ); // [ vj vk vi 0 ]
    float32x4_t v2 = neon::rot2_xyz_f32( v.s ); // [ vk vi vj 0 ]
    float32x4_t t  = vfmaq_f32( vmulq_f32( vnegq_f32( r2 ), v1 ), r1, v2 );
    t              = vaddq_f32( t, t );
    float32x4_t t1 = neon::rot1_xyz_f32( t );
    float32x4_t t2 = neon::rot2_xyz_f32( t );
    float32x4_t c  = vfmaq_f32( vmulq_f32( vnegq_f32( r2 ), t1 ), r1, t2 );
    float32x4_t o  = vaddq_f32( vfmaq_laneq_f32( v.s, t, r.s, 3 ), c );
    return neon::vec3f_raw( neon::keep_xyz_f32( o ) );
  }

  inline quatf sgn( const quatf &a ) {
    uint32x4_t sign_bits = vandq_u32( vreinterpretq_u32_f32( a.s ), neon::signs_u32() );
    return quatf(
      vreinterpretq_f32_u32( vorrq_u32( sign_bits, vreinterpretq_u32_f32( neon::ones_f32() ) ) )
    );
  }

} // namespace styx
