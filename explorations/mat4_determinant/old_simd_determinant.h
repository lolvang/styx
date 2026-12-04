// The SIMD mat4 determinants styx had before the two-row Laplace expansion (replaced
// 2026-12-04), copied from the sse2 and avx paths with only the names changed: the expansion
// along column 3, from two cross products and four dot products. The avx one uses the vec3 / vec4
// operations of the path the program is built with, so accuracy.cpp is built with the avx CPU
// level (VECMATH_AVX).
#pragma once

namespace styx {

  inline fp32 old_simd_determinant( const mat4f &mat ) {
    /*
    vec3f r0  = vec3f( mat._r[0].s );
    vec3f r1  = vec3f( mat._r[1].s );
    vec3f r2  = vec3f( mat._r[2].s );
    vec3f r3  = vec3f( mat._r[3].s );
    vec3f x01 = cross( r0, r1 );
    vec3f x23 = cross( r2, r3 );
    fp32  cod = -mat._r[0].w * dot( r1, x23 );
    fp32  coh = mat._r[1].w * dot( r0, x23 );
    fp32  col = -mat._r[2].w * dot( r3, x01 );
    fp32  cop = mat._r[3].w * dot( r2, x01 );
    return cod + coh + col + cop;
    */
    __m128 maskv = _mm_castsi128_ps( _mm_set_epi32( 0, 0xffffffff, 0xffffffff, 0xffffffff ) );
    __m128 inv_s = _mm_set_ps( 0.f, -0.f, 0.f, -0.f );
    __m128 c3    = _mm_set_ps( mat._r[3].w, mat._r[2].w, mat._r[1].w, mat._r[0].w );
    c3           = _mm_xor_ps( c3, inv_s );
    __m128 r0    = _mm_and_ps( mat._r[0].s, maskv );
    __m128 r1    = _mm_and_ps( mat._r[1].s, maskv );
    __m128 r2    = _mm_and_ps( mat._r[2].s, maskv );
    __m128 r3    = _mm_and_ps( mat._r[3].s, maskv );
    __m128 t1    = _mm_shuffle_ps( r0, r0, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 r00 r02 r01 ]
    __m128 t2    = _mm_shuffle_ps( r1, r1, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 r10 r12 r11 ]
    __m128 t3    = _mm_mul_ps( r0, t2 ); // [ 0 r02*r01 r01*r12 r00*r11 ]
    __m128 t4    = _mm_mul_ps( r1, t1 ); // [ 0 r12*r00 r11*r02 r10*r01 ]
    __m128 t5    = _mm_sub_ps( t3, t4 ); // [ 0 r02*r01-r12*r00 r01*r12-r11*r02 r00*r11-r10*r01 ]
    __m128 x01   = _mm_shuffle_ps( t5, t5, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 t50 t52 t51 ]
    t1           = _mm_shuffle_ps( r2, r2, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 r20 r22 r21 ]
    t2           = _mm_shuffle_ps( r3, r3, _MM_SHUFFLE( 3, 0, 2, 1 ) ); //[ 0 r30 r32 r31 ]
    t3           = _mm_mul_ps( r2, t2 ); // [ 0 r22*r30 r21*r32 r20*r31 ]
    t4           = _mm_mul_ps( r3, t1 ); // [ 0 r32*r20 r31*r22 r30*r21]
    t5           = _mm_sub_ps( t3, t4 );
    __m128 x23   = _mm_shuffle_ps( t5, t5, _MM_SHUFFLE( 3, 0, 2, 1 ) );
    t1           = _mm_mul_ps( r1, x23 );
    t2           = _mm_shuffle_ps( t1, t1, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    t3           = _mm_add_ps( t1, t2 );
    t4           = _mm_movehl_ps( t2, t3 );
    __m128 v0    = _mm_add_ss( t4, t3 );
    t1           = _mm_mul_ps( r0, x23 );
    t2           = _mm_shuffle_ps( t1, t1, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    t3           = _mm_add_ps( t1, t2 );
    t4           = _mm_movehl_ps( t2, t3 );
    __m128 v1    = _mm_add_ss( t4, t3 );
    t1           = _mm_mul_ps( r3, x01 );
    t2           = _mm_shuffle_ps( t1, t1, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    t3           = _mm_add_ps( t1, t2 );
    t4           = _mm_movehl_ps( t2, t3 );
    __m128 v2    = _mm_add_ss( t4, t3 );
    t1           = _mm_mul_ps( r2, x01 );
    t2           = _mm_shuffle_ps( t1, t1, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    t3           = _mm_add_ps( t1, t2 );
    t4           = _mm_movehl_ps( t2, t3 );
    __m128 v3    = _mm_add_ss( t4, t3 );
    __m128 co    = _mm_set_ps( _mm_cvtss_f32( v3 ), _mm_cvtss_f32( v2 ), _mm_cvtss_f32( v1 ),
                               _mm_cvtss_f32( v0 ) );
    t1           = _mm_mul_ps( c3, co );
    t2           = _mm_shuffle_ps( t1, t1, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    t3           = _mm_add_ps( t1, t2 );
    t4           = _mm_movehl_ps( t2, t3 );
    t5           = _mm_add_ss( t3, t4 );
    return _mm_cvtss_f32( t5 );
  }

  inline fp64 old_simd_determinant( const mat4 &mat ) {
    vec4    c3, co;
    vec3    r0, r1, r2, r3, x01, x23;
    __m256d inv_s;
    fp64    v0, v1, v2, v3;
    inv_s = _mm256_set_pd( 0.0, -0.0, 0.0, -0.0 );
    c3    = vec4( mat._r[0].w, mat._r[1].w, mat._r[2].w, mat._r[3].w );
    c3.s  = _mm256_xor_pd( c3.s, inv_s );
    r0    = vec3( mat._r[0].s );
    r1    = vec3( mat._r[1].s );
    r2    = vec3( mat._r[2].s );
    r3    = vec3( mat._r[3].s );
    x01   = cross( r0, r1 );
    x23   = cross( r2, r3 );
    v0    = dot( r1, x23 );
    v1    = dot( r0, x23 );
    v2    = dot( r3, x01 );
    v3    = dot( r2, x01 );
    co    = vec4( v0, v1, v2, v3 );
    return dot( c3, co );
  }

} // namespace styx
