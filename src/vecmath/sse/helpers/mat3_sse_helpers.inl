#pragma once

// Internal helpers of sse/mat3_sse.inl (namespace styx::sse, not part of the API).

namespace styx {
  namespace sse {

    // Row r of a * b: ( r0 b[0] + r1 b[1] ) + r2 b[2], as in the scalar version. lo and hi are the
    // halves of r; the high half uses the _sd forms, which keep its +0.
    inline vec_union mat3_row_mul( const __m128d &lo, const __m128d &hi, const mat3 &b ) {
      __m128d   x = _mm_unpacklo_pd( lo, lo ); // [ r0 r0 ]
      __m128d   y = _mm_unpackhi_pd( lo, lo ); // [ r1 r1 ]
      __m128d   z = _mm_unpacklo_pd( hi, hi ); // [ r2 r2 ]
      vec_union r;
      r.h[0] = _mm_add_pd( _mm_mul_pd( x, b._r[0].h[0] ), _mm_mul_pd( y, b._r[1].h[0] ) );
      r.h[0] = _mm_add_pd( r.h[0], _mm_mul_pd( z, b._r[2].h[0] ) );
      r.h[1] = _mm_add_sd( _mm_mul_sd( b._r[0].h[1], x ), _mm_mul_sd( b._r[1].h[1], y ) );
      r.h[1] = _mm_add_sd( r.h[1], _mm_mul_sd( b._r[2].h[1], z ) ); // [ .. 0 ]
      return r;
    }

    // m with every element multiplied (OP _mm_mul) or divided (_mm_div) by s; w stays +0.
    inline mat3 mat3_mul_s( const mat3 &m, fp64 s ) {
      __m128d ss = _mm_set1_pd( s );
      mat3    r;
      VECMATH_UNROLL
      for( uint32 i = 0; i < 3; ++i ) {
        r._r[i].h[0] = _mm_mul_pd( m._r[i].h[0], ss );
        r._r[i].h[1] = _mm_mul_sd( m._r[i].h[1], ss );
      }
      return r;
    }

    inline mat3 mat3_div_s( const mat3 &m, fp64 s ) {
      __m128d ss = _mm_set1_pd( s );
      mat3    r;
      VECMATH_UNROLL
      for( uint32 i = 0; i < 3; ++i ) {
        r._r[i].h[0] = _mm_div_pd( m._r[i].h[0], ss );
        r._r[i].h[1] = _mm_div_sd( m._r[i].h[1], ss );
      }
      return r;
    }

  } // namespace sse
} // namespace styx
