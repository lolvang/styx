#pragma once

namespace styx {


  struct vec3;
  static const __m256d quat_signbits = _mm256_setr_pd( -0.0, -0.0, -0.0, -0.0 );
  static const __m256d quat_onebits  = _mm256_setr_pd( 1.0, 1.0, 1.0, 1.0 );
  static const __m256d quat_vec_mask = _mm256_castsi256_pd(
    _mm256_set_epi64x( 0, 0xffffffffffffffff, 0xffffffffffffffff, 0xffffffffffffffff ) );
  static const __m256d quat_r_mask =
    _mm256_castsi256_pd( _mm256_set_epi64x( 0xffffffffffffffff, 0, 0, 0 ) );

  inline quat::quat( fp64 i, fp64 j, fp64 k, fp64 r ) { s = _mm256_set_pd( r, k, j, i ); }
  inline quat::quat( fp64 v ) { s = _mm256_set1_pd( v ); }
  inline quat::quat( const vec3 &v, fp64 o ) {
    s = _mm256_and_pd( v.s, quat_vec_mask );
    r = o;
  }
  inline quat::quat( const __m128 &d ) { s = _mm256_cvtps_pd( d ); }
  quat::quat( const __m256d &d ) { s = d; }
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

  // Comparison operators
  inline bool operator==( const quat &a, const quat &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_OQ );
    return _mm256_movemask_pd( t ) == 0;
  }
  inline bool operator!=( const quat &a, const quat &b ) {
    __m256d t = _mm256_cmp_pd( a.s, b.s, _CMP_NEQ_OQ );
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
    return quat(
      _mm256_add_pd( ro, _mm256_add_pd( ko, _mm256_add_pd( jo, io ) ) ) ); // ro + ko + jo + io
  }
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
  inline fp64 dot( const quat &a, const quat &b ) {
    __m256d ab = _mm256_mul_pd( a.s, b.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( ab, ab, 0x21 ); //[C D A B]
    ab         = _mm256_hadd_pd( ab, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( ab, ab );               // ACBD ACBD CADB CADB
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( t ) );
  }
  inline fp64 len( const quat &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
    aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( _mm256_sqrt_pd( t ) ) );
  }
  inline fp64 len_sqr( const quat &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
    aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
    return _mm_cvtsd_f64( _mm256_castpd256_pd128( t ) );
  }
  inline quat norm( const quat &a ) {
    __m256d aa = _mm256_mul_pd( a.s, a.s );              //[A B C D]
    __m256d t  = _mm256_permute2f128_pd( aa, aa, 0x21 ); //[C D A B]
    aa         = _mm256_hadd_pd( aa, t );                // AC BD CA DB
    t          = _mm256_hadd_pd( aa, aa );               // ACBD ACBD CADB CADB
    return quat( _mm256_div_pd( a.s, _mm256_sqrt_pd( t ) ) );
  }
  inline quat clamp( const quat &a, const quat &min, const quat &max ) {
    return quat( _mm256_min_pd( _mm256_max_pd( min.s, a.s ), max.s ) );
  }
  inline quat emin( const quat &a, const quat &b ) { return quat( _mm256_min_pd( a.s, b.s ) ); }
  inline quat emax( const quat &a, const quat &b ) { return quat( _mm256_max_pd( a.s, b.s ) ); }
  inline quat conj( const quat &a ) {
    __m256d vec = _mm256_sub_pd( _mm256_setzero_pd(), _mm256_and_pd( quat_vec_mask, a.s ) );
    __m256d r   = _mm256_and_pd( quat_r_mask, a.s );
    return quat( _mm256_or_pd( vec, r ) );
  }
  inline vec3 rotate( const vec3 &v, const quat &r ) {
    // returns r*quat(v,0)*conj(r)
    __m256d out   = r.s;
    __m256d conjr = _mm256_sub_pd( _mm256_setzero_pd(), _mm256_and_pd( quat_vec_mask, out ) );
    conjr         = _mm256_or_pd( conjr, _mm256_and_pd( quat_r_mask, out ) );

    __m256d io = _mm256_mul_pd( _mm256_set1_pd( lane( out, 0 ) ), v.s );     // ii ij ik ir
    __m256d jo = _mm256_mul_pd( _mm256_set1_pd( lane( out, 1 ) ), v.s );     // ji jj jk jr
    __m256d ko = _mm256_mul_pd( _mm256_set1_pd( lane( out, 2 ) ), v.s );     // ki kj kk kr
    __m256d ro = _mm256_mul_pd( _mm256_set1_pd( lane( out, 3 ) ), v.s );     // ri rj rk rr
    io         = _mm256_permute_pd( io, 0b0101 );                            // ij ii ir ik
    io         = _mm256_permute2f128_pd( io, io, 0b00000001 );               // ir ik ij ii
    jo         = _mm256_permute2f128_pd( jo, jo, 0b00000001 );               // jk jr ji jj
    ko         = _mm256_permute_pd( ko, 0b0101 );                            // kj ki kr kk
    io         = _mm256_xor_pd( io, _mm256_set_pd( -0.0, 0.0, -0.0, 0.0 ) ); // jk jr -ji -jj
    jo         = _mm256_xor_pd( jo, _mm256_set_pd( -0.0, -0.0, 0.0, 0.0 ) ); // ir -ik ij -ii
    ko         = _mm256_xor_pd( ko, _mm256_set_pd( -0.0, 0.0, 0.0, -0.0 ) ); // -kj ki kr -kk
    out = _mm256_add_pd( ro, _mm256_add_pd( ko, _mm256_add_pd( jo, io ) ) ); // ro + ko + jo + io

    __m256d io2 = _mm256_mul_pd( _mm256_set1_pd( lane( out, 0 ) ), conjr );      // ii ij ik ir
    __m256d jo2 = _mm256_mul_pd( _mm256_set1_pd( lane( out, 1 ) ), conjr );      // ji jj jk jr
    __m256d ko2 = _mm256_mul_pd( _mm256_set1_pd( lane( out, 2 ) ), conjr );      // ki kj kk kr
    __m256d ro2 = _mm256_mul_pd( _mm256_set1_pd( lane( out, 3 ) ), conjr );      // ri rj rk rr
    io2         = _mm256_permute_pd( io2, 0b0101 );                              // ij ii ir ik
    io2         = _mm256_permute2f128_pd( io2, io2, 0b00000001 );                // ir ik ij ii
    jo2         = _mm256_permute2f128_pd( jo2, jo2, 0b00000001 );                // jk jr ji jj
    ko2         = _mm256_permute_pd( ko2, 0b0101 );                              // kj ki kr kk
    io2         = _mm256_xor_pd( io2, _mm256_set_pd( -0.0, 0.0, -0.0, 0.0 ) );   // jk jr -ji -jj
    jo2         = _mm256_xor_pd( jo2, _mm256_set_pd( -0.0, -0.0, 0.0, 0.0 ) );   // ir -ik ij -ii
    ko2         = _mm256_xor_pd( ko2, _mm256_set_pd( -0.0, 0.0, 0.0, -0.0 ) );   // -kj ki kr -kk
    out = _mm256_add_pd( ro2, _mm256_add_pd( ko2, _mm256_add_pd( jo2, io2 ) ) ); // ro + ko + jo + io
    return vec3( out );
  }
  inline quat sgn( const quat &a ) {
    return quat( _mm256_or_pd( _mm256_and_pd( a.s, quat_signbits ), quat_onebits ) );
  }

} // namespace styx
