#pragma once

// Internal helpers of sse/mat4_sse.inl (namespace styx::sse, not part of the API).

namespace styx {
  namespace sse {

    // Row r of a * b (or the vector r times b): ( ( r0 b[0] + r1 b[1] ) + r2 b[2] ) + r3 b[3], as
    // in the scalar version. lo and hi are the halves of r.
    inline vec_union mat4_row_mul( const __m128d &lo, const __m128d &hi, const mat4 &b ) {
      __m128d   x = _mm_unpacklo_pd( lo, lo ); // [ r0 r0 ]
      __m128d   y = _mm_unpackhi_pd( lo, lo ); // [ r1 r1 ]
      __m128d   z = _mm_unpacklo_pd( hi, hi ); // [ r2 r2 ]
      __m128d   w = _mm_unpackhi_pd( hi, hi ); // [ r3 r3 ]
      vec_union r;
      VECMATH_UNROLL
      for( uint32 k = 0; k < 2; ++k ) {
        __m128d s = _mm_add_pd( _mm_mul_pd( x, b._r[0].h[k] ), _mm_mul_pd( y, b._r[1].h[k] ) );
        s         = _mm_add_pd( s, _mm_mul_pd( z, b._r[2].h[k] ) );
        r.h[k]    = _mm_add_pd( s, _mm_mul_pd( w, b._r[3].h[k] ) );
      }
      return r;
    }

#if defined( VECMATH_FAST_SIMD_ON )
    // The cofactor terms, two per register. With the rows [ a e | i m ], [ b f | j n ],
    // [ c g | k o ], [ d h | l p ] (h[0] | h[1]):
    //   [ t0 t1 ] = [ k o ][ d h ] - [ c g ][ l p ]
    //   [ t2 t3 ] = [ b f ][ k o ] - [ j n ][ c g ]
    //   [ t4 t5 ] = [ j n ][ d h ] - [ b f ][ l p ]
    //   [ dx dy ] = ( [ j n ][ t1 t0 ] - [ l p ][ t3 t2 ] ) - [ k o ][ t5 t4 ]
    //   [ dz dw ] = ( [ d h ][ t3 t2 ] + [ c g ][ t5 t4 ] ) - [ b f ][ t1 t0 ]
    //   det       = ( ( a dx + e dy ) + i dz ) + m dw
    struct mat4_cofactors {
      __m128d t01_sw, t23_sw, t45_sw; // [ t1 t0 ], [ t3 t2 ], [ t5 t4 ]
      __m128d dxy, dzw;               // [ dx dy ], [ dz dw ]
    };
    inline mat4_cofactors mat4_first_cofactors( const mat4 &m ) {
      const __m128d &bf = m._r[1].h[0], &jn = m._r[1].h[1];
      const __m128d &cg = m._r[2].h[0], &ko = m._r[2].h[1];
      const __m128d &dh = m._r[3].h[0], &lp = m._r[3].h[1];
      __m128d        t01 = _mm_sub_pd( _mm_mul_pd( ko, dh ), _mm_mul_pd( cg, lp ) );
      __m128d        t23 = _mm_sub_pd( _mm_mul_pd( bf, ko ), _mm_mul_pd( jn, cg ) );
      __m128d        t45 = _mm_sub_pd( _mm_mul_pd( jn, dh ), _mm_mul_pd( bf, lp ) );
      mat4_cofactors c;
      c.t01_sw = helpers::swap_pd( t01 );
      c.t23_sw = helpers::swap_pd( t23 );
      c.t45_sw = helpers::swap_pd( t45 );
      c.dxy    = _mm_sub_pd( _mm_mul_pd( jn, c.t01_sw ), _mm_mul_pd( lp, c.t23_sw ) );
      c.dxy    = _mm_sub_pd( c.dxy, _mm_mul_pd( ko, c.t45_sw ) );
      c.dzw    = _mm_add_pd( _mm_mul_pd( dh, c.t23_sw ), _mm_mul_pd( cg, c.t45_sw ) );
      c.dzw    = _mm_sub_pd( c.dzw, _mm_mul_pd( bf, c.t01_sw ) );
      return c;
    }
#endif

  } // namespace sse
} // namespace styx
