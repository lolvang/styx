#pragma once

#include <math.h>

// TODO: this is just a copy of sse2 implementation
// check if any sse3-4 instructions can be used to improve this

namespace styx {
  static const __m128 quatf_vec_mask =
    _mm_castsi128_ps( _mm_set_epi32( 0, 0xffffffff, 0xffffffff, 0xffffffff ) );
  static const __m128 quatf_r_mask = _mm_castsi128_ps( _mm_set_epi32( 0xffffffff, 0, 0, 0 ) );

  struct vec3;

  static __m128 quatf_signbits = _mm_setr_ps( -0.f, -0.f, -0.f, -0.f );
  static __m128 quatf_onebits  = _mm_setr_ps( 1.f, 1.f, 1.f, 1.f );

  inline quatf::quatf( fp32 i, fp32 j, fp32 k, fp32 r ) {
    this->i = i;
    this->j = j;
    this->k = k;
    this->r = r;
  }
  inline quatf::quatf( fp32 o ) { s = _mm_set_ps1( o ); }
  inline quatf::quatf( const vec3f &v, fp32 o ) {
    s = _mm_and_ps( v.s, quatf_vec_mask );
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
    s = o.s;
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
    s = _mm_add_ps( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator-=( const quatf &o ) {
    s = _mm_sub_ps( s, o.s );
    return *this;
  }
  inline quatf &quatf::operator*=( const quatf &o ) {
    __m128 io = _mm_mul_ps( _mm_set_ps1( i ), o.s );                      // ii ij ik ir
    __m128 jo = _mm_mul_ps( _mm_set_ps1( j ), o.s );                      // ji jj jk jr
    __m128 ko = _mm_mul_ps( _mm_set_ps1( k ), o.s );                      // ki kj kk kr
    __m128 ro = _mm_mul_ps( _mm_set_ps1( r ), o.s );                      // ri rj rk rr
    io        = _mm_shuffle_ps( io, io, _MM_SHUFFLE( 0, 1, 2, 3 ) );      // ir ik ij ii
    jo        = _mm_shuffle_ps( jo, jo, _MM_SHUFFLE( 1, 0, 3, 2 ) );      // jk jr ji jj
    ko        = _mm_shuffle_ps( ko, ko, _MM_SHUFFLE( 2, 3, 0, 1 ) );      // kj ki kr kk
    io        = _mm_xor_ps( io, _mm_set_ps( -0.f, 0.f, -0.f, 0.f ) );     // ir -ik ij -ii
    jo        = _mm_xor_ps( jo, _mm_set_ps( -0.f, -0.f, 0.f, 0.f ) );     // jk jr -ji -jj
    ko        = _mm_xor_ps( ko, _mm_set_ps( -0.f, 0.f, 0.f, -0.f ) );     // -kj ki kr -kk
    s         = _mm_add_ps( ro, _mm_add_ps( ko, _mm_add_ps( jo, io ) ) ); // ro + ko + jo + io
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
    __m128 a     = _mm_set_ps1( radians * 0.5f );
    __m128 vpart = _mm_mul_ps( unit_axel.s, _mm_sin_ps( a ) );
    __m128 rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_cos_ps( a ) );

    // should not be needed as unit_axel should have 4th component = 0
    // vpart = _mm_and_ps( vpart, quatf_vec_mask );
    return quatf( _mm_or_ps( vpart, rpart ) );
  }
  inline quatf quatf::rotation_x( fp32 radians ) {
    __m128 a     = _mm_set_ps1( radians * 0.5f );
    __m128 vpart = _mm_mul_ps( _mm_set_ps( 0.f, 0.f, 0.f, 1.f ), _mm_sin_ps( a ) );
    __m128 rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_cos_ps( a ) );
    return quatf( _mm_or_ps( vpart, rpart ) );
  }
  inline quatf quatf::rotation_y( fp32 radians ) {
    __m128 a     = _mm_set_ps1( radians * 0.5f );
    __m128 vpart = _mm_mul_ps( _mm_set_ps( 0.f, 0.f, 1.f, 0.f ), _mm_sin_ps( a ) );
    __m128 rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_cos_ps( a ) );
    return quatf( _mm_or_ps( vpart, rpart ) );
  }
  inline quatf quatf::rotation_z( fp32 radians ) {
    __m128 a     = _mm_set_ps1( radians * 0.5f );
    __m128 vpart = _mm_mul_ps( _mm_set_ps( 0.f, 1.f, 0.f, 0.f ), _mm_sin_ps( a ) );
    __m128 rpart = _mm_mul_ps( _mm_set_ps( 1.f, 0.f, 0.f, 0.f ), _mm_cos_ps( a ) );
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
  inline quatf operator*( const quatf &a, const quatf &b ) {
    __m128 io = _mm_mul_ps( _mm_set_ps1( a.i ), b.s );                        // ii ij ik ir
    __m128 jo = _mm_mul_ps( _mm_set_ps1( a.j ), b.s );                        // ji jj jk jr
    __m128 ko = _mm_mul_ps( _mm_set_ps1( a.k ), b.s );                        // ki kj kk kr
    __m128 ro = _mm_mul_ps( _mm_set_ps1( a.r ), b.s );                        // ri rj rk rr
    io        = _mm_shuffle_ps( io, io, _MM_SHUFFLE( 0, 1, 2, 3 ) );          // ir ik ij ii
    io        = _mm_xor_ps( io, _mm_set_ps( -0.f, 0.f, -0.f, 0.f ) );         // ir -ik ij -ii
    jo        = _mm_shuffle_ps( jo, jo, _MM_SHUFFLE( 1, 0, 3, 2 ) );          // jk jr ji jj
    jo        = _mm_xor_ps( jo, _mm_set_ps( -0.f, -0.f, 0.f, 0.f ) );         // jk jr -ji -jj
    ko        = _mm_shuffle_ps( ko, ko, _MM_SHUFFLE( 2, 3, 0, 1 ) );          // kj ki kr kk
    ko        = _mm_xor_ps( ko, _mm_set_ps( -0.f, 0.f, 0.f, -0.f ) );         // -kj ki kr -kk
    return quatf( _mm_add_ps( ro, _mm_add_ps( ko, _mm_add_ps( jo, io ) ) ) ); // ro + ko + jo + io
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
    sums        = _mm_set_ps1( _mm_cvtss_f32( _mm_sqrt_ps( sums ) ) );   // __m128(sqrt(DCBA))
    return quatf( _mm_div_ps( a.s, sums ) );
  }
  inline quatf clamp( const quatf &a, const quatf &min, const quatf &max ) {
    return quatf( _mm_min_ps( _mm_max_ps( min.s, a.s ), max.s ) );
  }
  inline quatf emin( const quatf &a, const quatf &b ) { return quatf( _mm_min_ps( a.s, b.s ) ); }
  inline quatf emax( const quatf &a, const quatf &b ) { return quatf( _mm_max_ps( a.s, b.s ) ); }
  inline quatf conj( const quatf &a ) {
    // returns quatf( -a.i, -a.j, -a.k, a.r );
    __m128 vec = _mm_sub_ps( _mm_setzero_ps(), _mm_and_ps( quatf_vec_mask, a.s ) );
    __m128 r   = _mm_and_ps( quatf_r_mask, a.s );
    return quatf( _mm_or_ps( vec, r ) );
  }
  inline vec3f rotate( const vec3f &v, const quatf &r ) {
    // returns r*quatf(v,0)*conj(r)
    __m128 out   = r.s;
    __m128 conjr = _mm_sub_ps( _mm_setzero_ps(), _mm_and_ps( quatf_vec_mask, out ) );
    conjr        = _mm_or_ps( conjr, _mm_and_ps( quatf_r_mask, out ) );

    __m128 io = _mm_mul_ps( _mm_set_ps1( out.m128_f32[0] ), v.s );        // ii ij ik ir
    io        = _mm_shuffle_ps( io, io, _MM_SHUFFLE( 0, 1, 2, 3 ) );      // ir ik ij ii
    io        = _mm_xor_ps( io, _mm_set_ps( -0.f, 0.f, -0.f, 0.f ) );     // ir -ik ij -ii
    __m128 jo = _mm_mul_ps( _mm_set_ps1( out.m128_f32[1] ), v.s );        // ji jj jk jr
    jo        = _mm_shuffle_ps( jo, jo, _MM_SHUFFLE( 1, 0, 3, 2 ) );      // jk jr ji jj
    jo        = _mm_xor_ps( jo, _mm_set_ps( -0.f, -0.f, 0.f, 0.f ) );     // jk jr -ji -jj
    __m128 ko = _mm_mul_ps( _mm_set_ps1( out.m128_f32[2] ), v.s );        // ki kj kk kr
    ko        = _mm_shuffle_ps( ko, ko, _MM_SHUFFLE( 2, 3, 0, 1 ) );      // kj ki kr kk
    ko        = _mm_xor_ps( ko, _mm_set_ps( -0.f, 0.f, 0.f, -0.f ) );     // -kj ki kr -kk
    __m128 ro = _mm_mul_ps( _mm_set_ps1( out.m128_f32[3] ), v.s );        // ri rj rk rr
    out       = _mm_add_ps( ro, _mm_add_ps( ko, _mm_add_ps( jo, io ) ) ); // ro + ko + jo + io

    __m128 io2 = _mm_mul_ps( _mm_set_ps1( out.m128_f32[0] ), conjr );          // ii ij ik ir
    io2        = _mm_shuffle_ps( io2, io2, _MM_SHUFFLE( 0, 1, 2, 3 ) );        // ir ik ij ii
    io2        = _mm_xor_ps( io2, _mm_set_ps( -0.f, 0.f, -0.f, 0.f ) );        // ir -ik ij -ii
    __m128 jo2 = _mm_mul_ps( _mm_set_ps1( out.m128_f32[1] ), conjr );          // ji jj jk jr
    jo2        = _mm_shuffle_ps( jo2, jo2, _MM_SHUFFLE( 1, 0, 3, 2 ) );        // jk jr ji jj
    jo2        = _mm_xor_ps( jo2, _mm_set_ps( -0.f, -0.f, 0.f, 0.f ) );        // jk jr -ji -jj
    __m128 ko2 = _mm_mul_ps( _mm_set_ps1( out.m128_f32[2] ), conjr );          // ki kj kk kr
    ko2        = _mm_shuffle_ps( ko2, ko2, _MM_SHUFFLE( 2, 3, 0, 1 ) );        // kj ki kr kk
    ko2        = _mm_xor_ps( ko2, _mm_set_ps( -0.f, 0.f, 0.f, -0.f ) );        // -kj ki kr -kk
    __m128 ro2 = _mm_mul_ps( _mm_set_ps1( out.m128_f32[3] ), conjr );          // ri rj rk rr
    out        = _mm_add_ps( ro2, _mm_add_ps( ko2, _mm_add_ps( jo2, io2 ) ) ); // ro + ko + jo + io
    return vec3f( out );
  }

  inline quatf sgn( const quatf &a ) {
    return quatf( _mm_or_ps( _mm_and_ps( a.s, quatf_signbits ), quatf_onebits ) );
  }

} // namespace styx
