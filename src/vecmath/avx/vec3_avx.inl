#pragma once

namespace styx {


  inline __m256d vec3_mask() { return _mm256_castsi256_pd( _mm256_setr_epi64x( -1, -1, -1, 0 ) ); }
  inline __m256d vec3_signbits() { return _mm256_setr_pd( -0.0, -0.0, -0.0, 0.0 ); }
  inline __m256d vec3_onebits() { return _mm256_setr_pd( 1.0, 1.0, 1.0, 0.0 ); }

  inline vec3::vec3( fp64 x, fp64 y, fp64 z ) {
    this->x = x;
    this->y = y;
    this->z = z;
    this->w = 0;
  }
  inline vec3::vec3( fp64 v ) { s = _mm256_and_pd( _mm256_set1_pd( v ), vec3_mask() ); }
  inline vec3::vec3( const __m128 &d ) { s = _mm256_and_pd( _mm256_cvtps_pd( d ), vec3_mask() ); }
  inline vec3::vec3( const __m256d &d ) { s = _mm256_and_pd( d, vec3_mask() ); }
  inline vec3::vec3( const vec_union &d ) : vec3( d.s ) {}

  inline vec3 &vec3::operator=( const vec3 &o ) {
    s = o.s;
    return *this;
  }
  inline vec3 &vec3::operator=( const __m128 &o ) {
    s = _mm256_and_pd( _mm256_cvtps_pd( o ), vec3_mask() );
    return *this;
  }
  inline vec3 &vec3::operator=( const __m256d &o ) {
    s = _mm256_and_pd( o, vec3_mask() );
    return *this;
  }
  inline vec3 &vec3::operator+=( const vec3 &o ) {
    s = _mm256_add_pd( s, o.s );
    return *this;
  }
  inline vec3 &vec3::operator+=( const fp64 v ) {
    s = _mm256_add_pd( s, _mm256_and_pd( _mm256_set1_pd( v ), vec3_mask() ) );
    return *this;
  }
  inline vec3 &vec3::operator-=( const vec3 &o ) {
    s = _mm256_sub_pd( s, o.s );
    return *this;
  }
  inline vec3 &vec3::operator-=( const fp64 v ) {
    s = _mm256_sub_pd( s, _mm256_and_pd( _mm256_set1_pd( v ), vec3_mask() ) );
    return *this;
  }
  inline vec3 &vec3::operator*=( const vec3 &o ) {
    s = _mm256_mul_pd( s, o.s );
    return *this;
  }
  inline vec3 &vec3::operator*=( fp64 o ) {
    s = _mm256_and_pd( _mm256_mul_pd( s, _mm256_set1_pd( o ) ), vec3_mask() ); // w: 0 o = -0 or NaN
    return *this;
  }
  inline vec3 &vec3::operator/=( const vec3 &o ) {
    s = _mm256_and_pd( _mm256_div_pd( s, o.s ), vec3_mask() );
    return *this;
  }
  inline vec3 &vec3::operator/=( fp64 o ) {
    s = _mm256_and_pd( _mm256_div_pd( s, _mm256_set1_pd( o ) ), vec3_mask() );
    return *this;
  }

  inline __m128    vec3::to128() const { return _mm256_cvtpd_ps( s ); }
  inline vec_union vec3::to256d() const {
    vec_union ret;
    ret.s = s;
    return ret;
  }

  inline fp64 vec3::operator()( uint32 n ) { return a[n]; }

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

  inline vec3 operator-( const vec3 &v ) {
    return vec3( _mm256_sub_pd( _mm256_setzero_pd(), v.s ) );
  }

  inline vec3 operator+( const vec3 &a, const vec3 &b ) {
    return vec3( _mm256_add_pd( a.s, b.s ) );
  }
  inline vec3 operator+( const vec3 &v, const fp64 o ) {
    return vec3( _mm256_add_pd( v.s, _mm256_and_pd( _mm256_set1_pd( o ), vec3_mask() ) ) );
  }
  inline vec3 operator+( const fp64 o, const vec3 &v ) {
    return vec3( _mm256_add_pd( _mm256_and_pd( _mm256_set1_pd( o ), vec3_mask() ), v.s ) );
  }

  inline vec3 operator-( const vec3 &a, const vec3 &b ) {
    return vec3( _mm256_sub_pd( a.s, b.s ) );
  }
  inline vec3 operator-( const vec3 &v, const fp64 o ) {
    return vec3( _mm256_sub_pd( v.s, _mm256_and_pd( _mm256_set1_pd( o ), vec3_mask() ) ) );
  }
  inline vec3 operator-( const fp64 o, const vec3 &v ) {
    return vec3( _mm256_sub_pd( _mm256_and_pd( _mm256_set1_pd( o ), vec3_mask() ), v.s ) );
  }

  inline vec3 operator*( const vec3 &a, const vec3 &b ) {
    return vec3( _mm256_mul_pd( a.s, b.s ) );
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
    return vec3( _mm256_div_pd( _mm256_and_pd( _mm256_set1_pd( s ), vec3_mask() ), v.s ) );
  }

  // ( p0 + p1 ) + p2 on the 128-bit halves, the scalar version's order. Two 256-bit hadds after
  // a cross-lane permute (as in vec4's dot) took 0.73 ns, the scalar code 0.56.
  inline fp64 dot( const vec3 &a, const vec3 &b ) {
    __m256d p  = _mm256_mul_pd( a.s, b.s );                   // [ p0 p1 p2 0 ]
    __m128d lo = _mm256_castpd256_pd128( p );                 // [ p0 p1 ]
    __m128d hi = _mm256_extractf128_pd( p, 1 );               // [ p2 0 ]
    __m128d s  = _mm_add_sd( lo, _mm_unpackhi_pd( lo, lo ) ); // [ p0+p1 .. ]
    return _mm_cvtsd_f64( _mm_add_sd( s, hi ) );              // ( p0+p1 ) + p2
  }

#if defined( VECMATH_HAS_AVX2 )
  inline vec3 cross( const vec3 &a, const vec3 &b ) {
    __m256d t1     = _mm256_permute4x64_pd( a.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 ax az ay ]
    __m256d t2     = _mm256_permute4x64_pd( b.s, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 bx bz by ]
    __m256d result = _mm256_sub_pd(
      _mm256_mul_pd( a.s, t2 ), //[ 0 az*bx ay*bz ax*by ]
      _mm256_mul_pd( b.s, t1 )  //[ 0 bz*ax by*az bx*ay ]
    );
    return vec3( _mm256_permute4x64_pd( result, _MM_SHUFFLE( 3, 0, 2, 1 ) ) );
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
    __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
    aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( _mm256_sqrt_pd( t ) ) );
  }

  inline fp64 len_sqr( const vec3 &a ) { return dot( a, a ); }

  inline vec3 norm( const vec3 &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
    aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
    return vec3( _mm256_div_pd( a.s, _mm256_sqrt_pd( t ) ) );
  }
  inline vec3 clamp( const vec3 &a, const vec3 &min, const vec3 &max ) {
    return vec3( _mm256_min_pd( _mm256_max_pd( min.s, a.s ), max.s ) );
  }
  inline vec3 emin( const vec3 &a, const vec3 &b ) { return vec3( _mm256_min_pd( a.s, b.s ) ); }
  inline vec3 emax( const vec3 &a, const vec3 &b ) { return vec3( _mm256_max_pd( a.s, b.s ) ); }
  inline vec3 sgn( const vec3 &a ) {
    return vec3( _mm256_or_pd( _mm256_and_pd( a.s, vec3_signbits() ), vec3_onebits() ) );
  }

} // namespace styx
