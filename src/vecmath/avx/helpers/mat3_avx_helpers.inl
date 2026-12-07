#pragma once

#include "lanes.inl"

// Internal helpers of avx/mat3_avx.inl (namespace styx::avx, not part of the API).

namespace styx {
  namespace avx {

    // x times b, for x a row of a (a * b) or v (v * m): x0 b[0] + x1 b[1] + x2 b[2], each element
    // of x broadcast and multiplied by a whole row of b, added in the same order as the scalar
    // version (with FMA fmadd( x2, b[2], fmadd( x0, b[0], x1 b[1] ) )). w is x0 0 + .., -0 or NaN
    // for negative or infinite elements, so it is cleared to +0. Lanes below: row k of b is
    // b[k] = [ bk0 bk1 bk2 0 ]. X is a vec3 or a matrix row (it has s and a).
    //
    // x0 is broadcast from memory: one broadcast load when x is in memory, one register broadcast
    // when it is in a register. With AVX2, x1 and x2 are one lane permute each from the register
    // (from memory, MSVC extracts and then broadcasts a row it already holds, two instructions);
    // with AVX only, a register broadcast of them takes two, so they come from memory too.
    template <class X> inline __m256d mat3_avx_row( const X &x, const mat3 &b ) {
      __m256d x0 = _mm256_broadcast_sd( &x.a[0] ); // [ x0 x0 x0 x0 ]
#if defined( VECMATH_HAS_AVX2 )
      __m256d x1 = _mm256_permute4x64_pd( x.s, 0x55 ); // [ x1 x1 x1 x1 ]
      __m256d x2 = _mm256_permute4x64_pd( x.s, 0xAA ); // [ x2 x2 x2 x2 ]
#else
      __m256d x1 = _mm256_broadcast_sd( &x.a[1] ); // [ x1 x1 x1 x1 ]
      __m256d x2 = _mm256_broadcast_sd( &x.a[2] ); // [ x2 x2 x2 x2 ]
#endif
#if defined( VECMATH_HAS_FMA )
      __m256d sum = _mm256_fmadd_pd( x0, b._r[0].s, _mm256_mul_pd( x1, b._r[1].s ) );
      sum         = _mm256_fmadd_pd( x2, b._r[2].s, sum );
#else
      __m256d sum = _mm256_mul_pd( x0, b._r[0].s );                       // x0 * b[0]
      sum         = _mm256_add_pd( sum, _mm256_mul_pd( x1, b._r[1].s ) ); // + x1 * b[1]
      sum         = _mm256_add_pd( sum, _mm256_mul_pd( x2, b._r[2].s ) ); // + x2 * b[2]
#endif
      return avx::keep_xyz_pd( sum ); // w = +0
    }

  } // namespace avx
} // namespace styx
