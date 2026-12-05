#pragma once

// Internal helpers of sse/quat_sse.inl (namespace styx::sse, not part of the API).

namespace styx {
  namespace sse {

    // The scalar product, ( ro + io ) + ( jo + ko ) in each lane as in the scalar code: io, jo and
    // ko are ai, aj and ak times b in the lane orders below, ro is ar times b, each with the
    // formula's signs. A subtraction is the addition of the negated
    // product, which gives the same bits.
    //   io = ai [ br -bk | bj -bi ], jo = aj [ bk br | -bi -bj ], ko = ak [ -bj bi | br -bk ]
    inline quat quat_mul( const quat &a, const quat &b ) {
      __m128d ai  = _mm_set1_pd( a.i );
      __m128d aj  = _mm_set1_pd( a.j );
      __m128d ak  = _mm_set1_pd( a.k );
      __m128d ar  = _mm_set1_pd( a.r );
      __m128d bs0 = _mm_shuffle_pd( b.h[0], b.h[0], 0x1 );   // [ bj bi ]
      __m128d bs1 = _mm_shuffle_pd( b.h[1], b.h[1], 0x1 );   // [ br bk ]
      __m128d hi  = helpers::signs_hi_pd();                  // [ 0 -0 ]
      __m128d io0 = _mm_xor_pd( _mm_mul_pd( ai, bs1 ), hi ); // [ ai br, -ai bk ]
      __m128d io1 = _mm_xor_pd( _mm_mul_pd( ai, bs0 ), hi ); // [ ai bj, -ai bi ]
      __m128d jo0 = _mm_mul_pd( aj, b.h[1] );                // [ aj bk, aj br ]
      __m128d jo1 = _mm_mul_pd( aj, b.h[0] );                // [ aj bi, aj bj ], negated
      __m128d ko0 =
        _mm_xor_pd( _mm_mul_pd( ak, bs0 ), helpers::signs_lo_pd() ); // [ -ak bj, ak bi ]
      __m128d ko1 = _mm_xor_pd( _mm_mul_pd( ak, bs1 ), hi );         // [ ak br, -ak bk ]
      __m128d ro0 = _mm_mul_pd( ar, b.h[0] );
      __m128d ro1 = _mm_mul_pd( ar, b.h[1] );
      quat    q;
      // ( ro + io ) + ( jo + ko ); jo + ko in the high half is ko - jo1.
      q.h[0] = _mm_add_pd( _mm_add_pd( ro0, io0 ), _mm_add_pd( jo0, ko0 ) );
      q.h[1] = _mm_add_pd( _mm_add_pd( ro1, io1 ), _mm_sub_pd( ko1, jo1 ) );
      return q;
    }

  } // namespace sse
} // namespace styx
