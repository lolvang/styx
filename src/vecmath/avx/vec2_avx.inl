#pragma once

namespace styx {

  inline __m256d vec2_mask() { return _mm256_castsi256_pd( _mm256_setr_epi64x( -1, -1, 0, 0 ) ); }
  inline __m256d vec2_signbits() { return _mm256_setr_pd( -0.0, -0.0, 0.0, 0.0 ); }
  inline __m256d vec2_onebits() { return _mm256_setr_pd( 1.0, 1.0, 0.0, 0.0 ); }

  inline vec2::vec2( fp64 x, fp64 y ) {
    this->x = x;
    this->y = y;
    this->z = 0;
    this->w = 0;
  }
  inline vec2::vec2( fp64 v ) { s = _mm256_and_pd( _mm256_set1_pd( v ), vec2_mask() ); }
  inline vec2::vec2( const __m128 &d ) { s = _mm256_and_pd( _mm256_cvtps_pd( d ), vec2_mask() ); }
  inline vec2::vec2( const __m256d &d ) { s = _mm256_and_pd( d, vec2_mask() ); }
  inline vec2::vec2( const vec_union &d ) : vec2( d.s ) {}

  inline vec2 &vec2::operator=( const vec2 &o ) {
    s = o.s;
    return *this;
  }
  inline vec2 &vec2::operator=( const __m128 &o ) {
    s = _mm256_and_pd( _mm256_cvtps_pd( o ), vec2_mask() );
    return *this;
  }
  inline vec2 &vec2::operator=( const __m256d &o ) {
    s = _mm256_and_pd( o, vec2_mask() );
    return *this;
  }
  inline vec2 &vec2::operator+=( const vec2 &o ) {
    s = _mm256_add_pd( s, o.s );
    return *this;
  }
  inline vec2 &vec2::operator+=( const fp64 v ) {
    s = _mm256_add_pd( s, _mm256_and_pd( _mm256_set1_pd( v ), vec2_mask() ) );
    return *this;
  }
  inline vec2 &vec2::operator-=( const vec2 &o ) {
    s = _mm256_sub_pd( s, o.s );
    return *this;
  }
  inline vec2 &vec2::operator-=( const fp64 v ) {
    s = _mm256_sub_pd( s, _mm256_and_pd( _mm256_set1_pd( v ), vec2_mask() ) );
    return *this;
  }
  inline vec2 &vec2::operator*=( const vec2 &o ) {
    s = _mm256_mul_pd( s, o.s );
    return *this;
  }
  inline vec2 &vec2::operator*=( fp64 o ) {
    // z, w: 0 o = -0 or NaN
    s = _mm256_and_pd( _mm256_mul_pd( s, _mm256_set1_pd( o ) ), vec2_mask() );
    return *this;
  }
  inline vec2 &vec2::operator/=( const vec2 &o ) {
    s = _mm256_and_pd( _mm256_div_pd( s, o.s ), vec2_mask() );
    return *this;
  }
  inline vec2 &vec2::operator/=( fp64 o ) {
    s = _mm256_and_pd( _mm256_div_pd( s, _mm256_set1_pd( o ) ), vec2_mask() );
    return *this;
  }

  inline __m128    vec2::to128() const { return _mm256_cvtpd_ps( s ); }
  inline vec_union vec2::to256d() const {
    vec_union ret;
    ret.s = s;
    return ret;
  }

  inline fp64 vec2::operator()( uint32 n ) { return a[n]; }

  // Unordered, so a NaN element makes == false and != true, as in the scalar code.
  inline bool operator==( const vec2 &a, const vec2 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_UQ );
    return ( _mm256_movemask_pd( t ) & 3 ) == 0;
  }

  inline bool operator!=( const vec2 &a, const vec2 &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_UQ );
    return ( _mm256_movemask_pd( t ) & 3 ) != 0;
  }

  inline bool close( const vec2 &a, const vec2 &b ) {
    return close( a.x, b.x ) && close( a.y, b.y );
  }

  inline vec2 operator-( const vec2 &v ) {
    return vec2( _mm256_sub_pd( _mm256_setzero_pd(), v.s ) );
  }

  inline vec2 operator+( const vec2 &a, const vec2 &b ) {
    return vec2( _mm256_add_pd( a.s, b.s ) );
  }
  inline vec2 operator+( const vec2 &v, const fp64 s ) {
    return vec2( _mm256_add_pd( v.s, _mm256_and_pd( _mm256_set1_pd( s ), vec2_mask() ) ) );
  }
  inline vec2 operator+( const fp64 s, const vec2 &v ) {
    return vec2( _mm256_add_pd( _mm256_and_pd( _mm256_set1_pd( s ), vec2_mask() ), v.s ) );
  }

  inline vec2 operator-( const vec2 &a, const vec2 &b ) {
    return vec2( _mm256_sub_pd( a.s, b.s ) );
  }
  inline vec2 operator-( const vec2 &v, const fp64 s ) {
    return vec2( _mm256_sub_pd( v.s, _mm256_and_pd( _mm256_set1_pd( s ), vec2_mask() ) ) );
  }
  inline vec2 operator-( const fp64 s, const vec2 &v ) {
    return vec2( _mm256_sub_pd( _mm256_and_pd( _mm256_set1_pd( s ), vec2_mask() ), v.s ) );
  }

  inline vec2 operator*( const vec2 &a, const vec2 &b ) {
    return vec2( _mm256_mul_pd( a.s, b.s ) );
  }
  inline vec2 operator*( const vec2 &v, const fp64 s ) {
    return vec2( _mm256_mul_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec2 operator*( const fp64 s, const vec2 &v ) {
    return vec2( _mm256_mul_pd( _mm256_set1_pd( s ), v.s ) );
  }

  inline vec2 operator/( const vec2 &a, const vec2 &b ) {
    return vec2( _mm256_div_pd( a.s, b.s ) );
  }
  inline vec2 operator/( const vec2 &v, const fp64 s ) {
    return vec2( _mm256_div_pd( v.s, _mm256_set1_pd( s ) ) );
  }
  inline vec2 operator/( const fp64 s, const vec2 &v ) {
    return vec2( _mm256_div_pd( _mm256_and_pd( _mm256_set1_pd( s ), vec2_mask() ), v.s ) );
  }

  inline fp64 dot( const vec2 &a, const vec2 &b ) {
    __m256d ab = _mm256_mul_pd( a.s, b.s ); //[A B C D]
    ab         = _mm256_hadd_pd( ab, ab );  // AB AB CD CD
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( ab ) );
  }

  inline fp64 len( const vec2 &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s ); //[A B C D]
    aa         = _mm256_hadd_pd( aa, aa );  // AB AB CD CD
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( _mm256_sqrt_pd( aa ) ) );
  }

  inline fp64 len_sqr( const vec2 &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s ); //[A B C D]
    aa         = _mm256_hadd_pd( aa, aa );  // AB AB CD CD
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( aa ) );
  }

  inline vec2 norm( const vec2 &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s ); //[A B C D]
    aa         = _mm256_hadd_pd( aa, aa );  // AB AB CD CD
    return vec2( _mm256_div_pd( a.s, _mm256_sqrt_pd( aa ) ) );
  }
  inline vec2 clamp( const vec2 &a, const vec2 &min, const vec2 &max ) {
    return vec2( _mm256_min_pd( _mm256_max_pd( min.s, a.s ), max.s ) );
  }
  inline vec2 emin( const vec2 &a, const vec2 &b ) { return vec2( _mm256_min_pd( a.s, b.s ) ); }
  inline vec2 emax( const vec2 &a, const vec2 &b ) { return vec2( _mm256_max_pd( a.s, b.s ) ); }
#if defined( VECMATH_HAS_AVX2 )
  inline vec2 rot_90( const vec2 &a ) {
    __m256d shuf = _mm256_permute4x64_pd( a.s, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // 0   0   x   y
    return vec2( _mm256_mul_pd( _mm256_set_pd( 0.0, 0.0, 1.0, -1.0 ), shuf ) );
  }
  inline vec2 rot_n90( const vec2 &a ) {
    __m256d shuf = _mm256_permute4x64_pd( a.s, _MM_SHUFFLE( 3, 2, 0, 1 ) ); // 0   0   x   y
    return vec2( _mm256_mul_pd( _mm256_set_pd( 0.0, 0.0, -1.0, 1.0 ), shuf ) );
  }
#else
  inline vec2 rot_90( const vec2 &a ) {
    __m256d shuf = _mm256_permute_pd( a.s, 0b0001 ); // 0   0   x   y
    return vec2( _mm256_mul_pd( _mm256_set_pd( 0.0, 0.0, 1.0, -1.0 ), shuf ) );
  }
  inline vec2 rot_n90( const vec2 &a ) {
    __m256d shuf = _mm256_permute_pd( a.s, 0b0001 ); // 0   0   x   y
    return vec2( _mm256_mul_pd( _mm256_set_pd( 0.0, 0.0, -1.0, 1.0 ), shuf ) );
  }
#endif
  inline vec2 sgn( const vec2 &a ) {
    return vec2( _mm256_or_pd( _mm256_and_pd( a.s, vec2_signbits() ), vec2_onebits() ) );
  }

} // namespace styx
