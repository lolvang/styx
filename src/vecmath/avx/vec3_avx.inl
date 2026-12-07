#pragma once

#include "helpers/dots.inl"
#include "helpers/lanes.inl"

namespace styx {

  // Built in a register: element stores followed by a vector load stall store forwarding.
  inline vec3::vec3( fp64 x, fp64 y, fp64 z ) { s = _mm256_setr_pd( x, y, z, 0 ); }
  inline vec3::vec3( fp64 v ) { s = _mm256_and_pd( _mm256_set1_pd( v ), avx::mask_xyz_pd() ); }
  inline vec3::vec3( const __m128 &d ) {
    s = _mm256_and_pd( _mm256_cvtps_pd( d ), avx::mask_xyz_pd() );
  }
  inline vec3::vec3( const __m256d &d ) { s = _mm256_and_pd( d, avx::mask_xyz_pd() ); }
  inline vec3::vec3( const vec_union &d ) : vec3( d.s ) {}

  inline vec3 &vec3::operator=( const vec3 &o ) {
    VECMATH_CHECK_ALIGN( vec3 );
    s = o.s;
    return *this;
  }
  inline vec3 &vec3::operator=( const __m128 &o ) {
    s = _mm256_and_pd( _mm256_cvtps_pd( o ), avx::mask_xyz_pd() );
    return *this;
  }
  inline vec3 &vec3::operator=( const __m256d &o ) {
    s = _mm256_and_pd( o, avx::mask_xyz_pd() );
    return *this;
  }
  inline vec3 &vec3::operator+=( const vec3 &o ) {
    s = _mm256_add_pd( s, o.s );
    return *this;
  }
  inline vec3 &vec3::operator+=( const fp64 v ) {
    s = _mm256_add_pd( s, _mm256_and_pd( _mm256_set1_pd( v ), avx::mask_xyz_pd() ) );
    return *this;
  }
  inline vec3 &vec3::operator-=( const vec3 &o ) {
    s = _mm256_sub_pd( s, o.s );
    return *this;
  }
  inline vec3 &vec3::operator-=( const fp64 v ) {
    s = _mm256_sub_pd( s, _mm256_and_pd( _mm256_set1_pd( v ), avx::mask_xyz_pd() ) );
    return *this;
  }
  inline vec3 &vec3::operator*=( const vec3 &o ) {
    s = _mm256_mul_pd( s, o.s );
    return *this;
  }
  inline vec3 &vec3::operator*=( fp64 o ) {
    s = _mm256_and_pd( _mm256_mul_pd( s, _mm256_set1_pd( o ) ), avx::mask_xyz_pd() ); // w: 0 o = -0
                                                                                      // or NaN
    return *this;
  }
  inline vec3 &vec3::operator/=( const vec3 &o ) {
    s = _mm256_and_pd( _mm256_div_pd( s, o.s ), avx::mask_xyz_pd() );
    return *this;
  }
  inline vec3 &vec3::operator/=( fp64 o ) {
    s = _mm256_and_pd( _mm256_div_pd( s, _mm256_set1_pd( o ) ), avx::mask_xyz_pd() );
    return *this;
  }

  inline __m128    vec3::to128() const { return _mm256_cvtpd_ps( s ); }
  inline vec_union vec3::to256d() const {
    vec_union ret;
    ret.s = s;
    return ret;
  }

  inline fp64 vec3::operator()( uint32 n ) const { return a[n]; }

  // Unordered, so a NaN element makes == false and != true, as in the scalar code.
  inline bool operator==( const vec3 &a, const vec3 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_UQ );
    return ( _mm256_movemask_pd( t ) & 7 ) == 0;
  }

  inline bool operator!=( const vec3 &a, const vec3 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_UQ );
    return ( _mm256_movemask_pd( t ) & 7 ) != 0;
  }

  inline bool close( const vec3 &a, const vec3 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y ) && close( a.z, b.z );
  }

  namespace avx {
    // A vec3 from a register whose w lane is already 0: the result of an op that keeps a zero w
    // (0 + 0, 0 * 0, the cross product's 0 * 0 - 0 * 0, min and max of zeros, a sign flip of
    // x, y and z only). The register constructor masks w after every op, and MSVC can't see that
    // the mask changes nothing, so it lands on every chain of vec3 ops (dual quaternion skinning
    // 17 ns against clang's 11).
    inline vec3 vec3_no_mask( const __m256d &d ) {
      vec3 r;
      r.s = d;
      return r;
    }
  } // namespace avx

  inline vec3 operator-( const vec3 &v ) {
    return avx::vec3_no_mask( _mm256_xor_pd( v.s, avx::signs_xyz_pd() ) );
  }

  inline vec3 operator+( const vec3 &a, const vec3 &b ) {
    return avx::vec3_no_mask( _mm256_add_pd( a.s, b.s ) );
  }
  inline vec3 operator+( const vec3 &v, const fp64 o ) {
    return vec3( _mm256_add_pd( v.s, _mm256_and_pd( _mm256_set1_pd( o ), avx::mask_xyz_pd() ) ) );
  }
  inline vec3 operator+( const fp64 o, const vec3 &v ) {
    return vec3( _mm256_add_pd( _mm256_and_pd( _mm256_set1_pd( o ), avx::mask_xyz_pd() ), v.s ) );
  }

  inline vec3 operator-( const vec3 &a, const vec3 &b ) {
    return avx::vec3_no_mask( _mm256_sub_pd( a.s, b.s ) );
  }
  inline vec3 operator-( const vec3 &v, const fp64 o ) {
    return vec3( _mm256_sub_pd( v.s, _mm256_and_pd( _mm256_set1_pd( o ), avx::mask_xyz_pd() ) ) );
  }
  inline vec3 operator-( const fp64 o, const vec3 &v ) {
    return vec3( _mm256_sub_pd( _mm256_and_pd( _mm256_set1_pd( o ), avx::mask_xyz_pd() ), v.s ) );
  }

  inline vec3 operator*( const vec3 &a, const vec3 &b ) {
    return avx::vec3_no_mask( _mm256_mul_pd( a.s, b.s ) );
  }
  inline vec3 operator*( const vec3 &v, const fp64 s ) {
    return vec3( _mm256_mul_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec3 operator*( const fp64 s, const vec3 &v ) {
    return vec3( _mm256_mul_pd( _mm256_set1_pd( s ), v.s ) );
  }

  inline vec3 operator/( const vec3 &a, const vec3 &b ) {
    return vec3( _mm256_div_pd( a.s, b.s ) );
  }
  inline vec3 operator/( const vec3 &v, const fp64 s ) {
    return vec3( _mm256_div_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec3 operator/( const fp64 s, const vec3 &v ) {
    return vec3( _mm256_div_pd( _mm256_and_pd( _mm256_set1_pd( s ), avx::mask_xyz_pd() ), v.s ) );
  }

  // ( p0 + p1 ) + p2 on the 128-bit halves (dot3_sd), the scalar version's order and fusion. Two
  // 256-bit hadds after a cross-lane permute (as in vec4's dot) took 0.73 ns, the scalar code 0.56.
  inline fp64 dot( const vec3 &a, const vec3 &b ) {
    return _mm_cvtsd_f64( avx::dot3_sd( a.s, b.s ) );
  }

#if defined( VECMATH_HAS_AVX2 )
  inline vec3 cross( const vec3 &a, const vec3 &b ) {
    __m256d t1 = _mm256_permute4x64_pd( a.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 ax az ay ]
    __m256d t2 = _mm256_permute4x64_pd( b.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 bx bz by ]
#if defined( VECMATH_HAS_FMA )
    // fmsub( a, t2, b t1 ): the scalar version's fmsub( ay, bz, az by ) and so on.
    __m256d result = _mm256_fmsub_pd( a.s, t2, _mm256_mul_pd( b.s, t1 ) );
#else
    __m256d result = _mm256_sub_pd(
      _mm256_mul_pd( a.s, t2 ), //[ 0 az*bx ay*bz ax*by ]
      _mm256_mul_pd( b.s, t1 )  //[ 0 bz*ax by*az bx*ay ]
    );
#endif
    return avx::vec3_no_mask( _mm256_permute4x64_pd( result, _MM_SHUFFLE( 3, 0, 2, 1 ) ) );
  }
#else
  inline vec3 cross( const vec3 &a, const vec3 &b ) {
    __m256d t1  = _mm256_setr_pd( a.y, a.z, a.x, 0 ); //[ 0 ax az ay ]
    __m256d t2  = _mm256_setr_pd( b.y, b.z, b.x, 0 ); //[ 0 bx bz by ]
    __m256d ret = _mm256_sub_pd(
      _mm256_mul_pd( a.s, t2 ), //[ 0 az*bx ay*bz ax*by ]
      _mm256_mul_pd( b.s, t1 )  //[ 0 bz*ax by*az bx*ay ]
    );
    return vec3( lane( ret, 1 ), lane( ret, 2 ), lane( ret, 0 ) );
  }
#endif

  inline fp64 len( const vec3 &a ) {
    __m128d s = avx::dot3_sd( a.s, a.s );
    return _mm_cvtsd_f64( _mm_sqrt_sd( s, s ) );
  }

  inline fp64 len_sqr( const vec3 &a ) { return dot( a, a ); }

  // a / l with l = sqrt of the sum, broadcast: one square root, then the scalar version's divides.
  inline vec3 norm( const vec3 &a ) {
    __m128d s = avx::dot3_sd( a.s, a.s );
    return vec3( _mm256_div_pd( a.s, _mm256_set1_pd( _mm_cvtsd_f64( _mm_sqrt_sd( s, s ) ) ) ) );
  }
  inline vec3 clamp( const vec3 &a, const vec3 &min, const vec3 &max ) {
    return avx::vec3_no_mask( _mm256_min_pd( _mm256_max_pd( min.s, a.s ), max.s ) );
  }
  inline vec3 emin( const vec3 &a, const vec3 &b ) {
    return avx::vec3_no_mask( _mm256_min_pd( a.s, b.s ) );
  }
  inline vec3 emax( const vec3 &a, const vec3 &b ) {
    return avx::vec3_no_mask( _mm256_max_pd( a.s, b.s ) );
  }
  inline vec3 sgn( const vec3 &a ) {
    return avx::vec3_no_mask(
      _mm256_or_pd( _mm256_and_pd( a.s, avx::signs_xyz_pd() ), avx::ones_xyz_pd() )
    );
  }

} // namespace styx
