// The SIMD mat4 inverses styx had before the 2x2 block method (replaced 2026-12-04), copied
// verbatim from the sse2 and avx paths: cofactors from 8 cross products and 16 dot products. They
// use the vec3f / vec3 operations of the paths the program is built with, so accuracy.cpp is built
// with the avx CPU level (VECMATH_AVX; its sse4 vec3f dot and cross match the sse2 ones).
#pragma once

namespace styx {

  inline mat4f old_simd_inverse( const mat4f &M ) {
    __m128 r00s = _mm_shuffle_ps( M._r[0].s, M._r[0].s, _MM_SHUFFLE( 0, 3, 2, 1 ) );
    vec3f  r00( r00s );
    __m128 r10s = _mm_shuffle_ps( M._r[1].s, M._r[1].s, _MM_SHUFFLE( 0, 3, 2, 1 ) );
    vec3f  r10( r10s );
    __m128 r20s = _mm_shuffle_ps( M._r[2].s, M._r[2].s, _MM_SHUFFLE( 0, 3, 2, 1 ) );
    vec3f  r20( r20s );
    __m128 r30s = _mm_shuffle_ps( M._r[3].s, M._r[3].s, _MM_SHUFFLE( 0, 3, 2, 1 ) );
    vec3f  r30( r30s );

    __m128 r01s = _mm_shuffle_ps( M._r[0].s, M._r[0].s, _MM_SHUFFLE( 1, 3, 2, 0 ) );
    vec3f  r01( r01s );
    __m128 r11s = _mm_shuffle_ps( M._r[1].s, M._r[1].s, _MM_SHUFFLE( 1, 3, 2, 0 ) );
    vec3f  r11( r11s );
    __m128 r21s = _mm_shuffle_ps( M._r[2].s, M._r[2].s, _MM_SHUFFLE( 1, 3, 2, 0 ) );
    vec3f  r21( r21s );
    __m128 r31s = _mm_shuffle_ps( M._r[3].s, M._r[3].s, _MM_SHUFFLE( 1, 3, 2, 0 ) );
    vec3f  r31( r31s );

    __m128 r02s = _mm_shuffle_ps( M._r[0].s, M._r[0].s, _MM_SHUFFLE( 2, 3, 1, 0 ) );
    vec3f  r02( r02s );
    __m128 r12s = _mm_shuffle_ps( M._r[1].s, M._r[1].s, _MM_SHUFFLE( 2, 3, 1, 0 ) );
    vec3f  r12( r12s );
    __m128 r22s = _mm_shuffle_ps( M._r[2].s, M._r[2].s, _MM_SHUFFLE( 2, 3, 1, 0 ) );
    vec3f  r22( r22s );
    __m128 r32s = _mm_shuffle_ps( M._r[3].s, M._r[3].s, _MM_SHUFFLE( 2, 3, 1, 0 ) );
    vec3f  r32( r32s );

    vec3f r03( M._r[0].s );
    vec3f r13( M._r[1].s );
    vec3f r23( M._r[2].s );
    vec3f r33( M._r[3].s );

    __m128 invo = _mm_set_ps( 0.f, -0.f, 0.f, -0.f );
    __m128 inve = _mm_set_ps( -0.f, 0.f, -0.f, 0.f );

    vec3f x001 = cross( r00, r10 );
    vec3f x023 = cross( r20, r30 );
    vec4f C0( dot( r10, x023 ), dot( r00, x023 ), dot( r30, x001 ), dot( r20, x001 ) );
    C0.s = _mm_xor_ps( C0.s, inve );

    vec3f x101 = cross( r01, r11 );
    vec3f x123 = cross( r21, r31 );
    vec4f C1( dot( r11, x123 ), dot( r01, x123 ), dot( r31, x101 ), dot( r21, x101 ) );
    C1.s = _mm_xor_ps( C1.s, invo );

    vec3f x201 = cross( r02, r12 );
    vec3f x223 = cross( r22, r32 );
    vec4f C2( dot( r12, x223 ), dot( r02, x223 ), dot( r32, x201 ), dot( r22, x201 ) );
    C2.s = _mm_xor_ps( C2.s, inve );

    vec3f x301 = cross( r03, r13 );
    vec3f x323 = cross( r23, r33 );
    vec4f C3( dot( r13, x323 ), dot( r03, x323 ), dot( r33, x301 ), dot( r23, x301 ) );
    C3.s = _mm_xor_ps( C3.s, invo );

    __m128 t1 = _mm_unpackhi_ps( M._r[0].s, M._r[1].s ); // C G D H
    __m128 t2 = _mm_unpackhi_ps( M._r[2].s, M._r[3].s ); // K O L P
    __m128 c3 = _mm_movehl_ps( t2, t1 );

    t1             = _mm_mul_ps( c3, C3.s );
    t2             = _mm_shuffle_ps( t1, t1, _MM_SHUFFLE( 2, 3, 0, 1 ) );
    __m128 t3      = _mm_add_ps( t1, t2 );
    __m128 t4      = _mm_movehl_ps( t2, t3 );
    __m128 t5      = _mm_add_ss( t3, t4 );
    fp32   det     = _mm_cvtss_f32( t5 );
    fp32   det_inv = ( 1 / det );

    mat4f adj( C0, C1, C2, C3 );
    return det_inv * adj;
  }

  inline mat4 old_simd_inverse( const mat4 &M ) {
    vec3 r00( M._r[0].y, M._r[0].z, M._r[0].w );
    vec3 r10( M._r[1].y, M._r[1].z, M._r[1].w );
    vec3 r20( M._r[2].y, M._r[2].z, M._r[2].w );
    vec3 r30( M._r[3].y, M._r[3].z, M._r[3].w );

    vec3 r01( M._r[0].x, M._r[0].z, M._r[0].w );
    vec3 r11( M._r[1].x, M._r[1].z, M._r[1].w );
    vec3 r21( M._r[2].x, M._r[2].z, M._r[2].w );
    vec3 r31( M._r[3].x, M._r[3].z, M._r[3].w );

    vec3 r02( _mm256_shuffle_pd( M._r[0].s, M._r[0].s, 0b0110 ) );
    vec3 r12( _mm256_shuffle_pd( M._r[1].s, M._r[1].s, 0b0110 ) );
    vec3 r22( _mm256_shuffle_pd( M._r[2].s, M._r[2].s, 0b0110 ) );
    vec3 r32( _mm256_shuffle_pd( M._r[3].s, M._r[3].s, 0b0110 ) );

    vec3 r03( M._r[0].s );
    vec3 r13( M._r[1].s );
    vec3 r23( M._r[2].s );
    vec3 r33( M._r[3].s );

    __m256d invo = _mm256_set_pd( 0.0, -0.0, 0.0, -0.0 );
    __m256d inve = _mm256_set_pd( -0.0, 0.0, -0.0, 0.0 );

    vec3 x001 = cross( r00, r10 );
    vec3 x023 = cross( r20, r30 );
    vec4 C0( dot( r10, x023 ), dot( r00, x023 ), dot( r30, x001 ), dot( r20, x001 ) );
    C0.s = _mm256_xor_pd( C0.s, inve );

    vec3 x101 = cross( r01, r11 );
    vec3 x123 = cross( r21, r31 );
    vec4 C1( dot( r11, x123 ), dot( r01, x123 ), dot( r31, x101 ), dot( r21, x101 ) );
    C1.s = _mm256_xor_pd( C1.s, invo );

    vec3 x201 = cross( r02, r12 );
    vec3 x223 = cross( r22, r32 );
    vec4 C2( dot( r12, x223 ), dot( r02, x223 ), dot( r32, x201 ), dot( r22, x201 ) );
    C2.s = _mm256_xor_pd( C2.s, inve );

    vec3 x301 = cross( r03, r13 );
    vec3 x323 = cross( r23, r33 );
    vec4 C3( dot( r13, x323 ), dot( r03, x323 ), dot( r33, x301 ), dot( r23, x301 ) );
    C3.s = _mm256_xor_pd( C3.s, invo );

    __m256d t1 = _mm256_unpackhi_pd( M._r[0].s, M._r[1].s );    // C G D H
    __m256d t2 = _mm256_unpackhi_pd( M._r[2].s, M._r[3].s );    // K O L P
    vec4    c3( _mm256_permute2f128_pd( t1, t2, 0b00110001 ) ); // D H L P
    fp64    det_inv = 1 / dot( c3, C3 );
    mat4    adj( C0, C1, C2, C3 );
    return det_inv * adj;
  }

} // namespace styx
