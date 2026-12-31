#pragma once

// Shared NEON helpers for ARM64 (namespace styx::neon, not part of the API).
// ARM64 NEON always includes hardware FMA (vfmaq_f32 / vfmaq_f64): note that NEON's
// vfmaq_f32(c, a, b) computes c + a * b (accumulator first), and vfmsq_f32(c, a, b) computes
// c - a * b. Every helper preserves styx's exact scalar-FMA rounding order and +0 unused lanes.

namespace styx {
  namespace neon {

    // ---- Lane builders & masks (fp32x4) -----------------------------------------------------

    inline float32x4_t make_f32x4( fp32 x, fp32 y, fp32 z, fp32 w ) {
      const float32x4_t r = { x, y, z, w };
      return r;
    }

    inline float64x2_t make_f64x2( fp64 x, fp64 y ) {
      const float64x2_t r = { x, y };
      return r;
    }

    inline uint32x4_t mask_xy_u32() {
      const uint32x4_t m = { 0xFFFFFFFFu, 0xFFFFFFFFu, 0u, 0u };
      return m;
    }
    inline uint32x4_t mask_xyz_u32() {
      const uint32x4_t m = { 0xFFFFFFFFu, 0xFFFFFFFFu, 0xFFFFFFFFu, 0u };
      return m;
    }

    // Clears unused lanes to +0.
    inline float32x4_t keep_xy_f32( float32x4_t x ) {
      return vreinterpretq_f32_u32( vandq_u32( vreinterpretq_u32_f32( x ), mask_xy_u32() ) );
    }
    inline float32x4_t keep_xyz_f32( float32x4_t x ) {
      return vsetq_lane_f32( 0.0f, x, 3 );
    }
    inline float64x2_t zero_hi_f64( float64x2_t x ) {
      return vsetq_lane_f64( 0.0, x, 1 );
    }

    // Sign-bit masks (-0.0 in the named lanes, +0.0 elsewhere).
    inline uint32x4_t signs_xy_u32() {
      const uint32x4_t s = { 0x80000000u, 0x80000000u, 0u, 0u };
      return s;
    }
    inline uint32x4_t signs_xyz_u32() {
      const uint32x4_t s = { 0x80000000u, 0x80000000u, 0x80000000u, 0u };
      return s;
    }
    inline uint32x4_t signs_u32() { return vdupq_n_u32( 0x80000000u ); }

    inline uint64x2_t signs_u64() { return vdupq_n_u64( 0x8000000000000000ull ); }
    inline uint64x2_t signs_lo_u64() {
      const uint64x2_t s = { 0x8000000000000000ull, 0ull };
      return s;
    }
    inline uint64x2_t signs_hi_u64() {
      const uint64x2_t s = { 0ull, 0x8000000000000000ull };
      return s;
    }

    inline float32x4_t xor_f32( float32x4_t x, uint32x4_t m ) {
      return vreinterpretq_f32_u32( veorq_u32( vreinterpretq_u32_f32( x ), m ) );
    }
    inline float64x2_t xor_f64( float64x2_t x, uint64x2_t m ) {
      return vreinterpretq_f64_u64( veorq_u64( vreinterpretq_u64_f64( x ), m ) );
    }

    inline float32x4_t ones_xy_f32() { return make_f32x4( 1.0f, 1.0f, 0.0f, 0.0f ); }
    inline float32x4_t ones_xyz_f32() { return make_f32x4( 1.0f, 1.0f, 1.0f, 0.0f ); }
    inline float32x4_t ones_f32() { return vdupq_n_f32( 1.0f ); }
    inline float64x2_t ones_f64() { return vdupq_n_f64( 1.0 ); }
    inline float64x2_t ones_lo_f64() { return make_f64x2( 1.0, 0.0 ); }

    // ---- FMA wrappers matching styx's exact scalar argument order ---------------------------
    // mul_add(a, b, c)  = fma(a, b, c)
    // mul_sub(a, b, c)  = fma(a, b, -c)
    // nmul_add(a, b, c) = fma(-a, b, c) = c - a * b

    inline float32x4_t mul_add_f32( float32x4_t a, float32x4_t b, float32x4_t c ) {
      return vfmaq_f32( c, a, b );
    }
    inline float32x4_t mul_sub_f32( float32x4_t a, float32x4_t b, float32x4_t c ) {
      return vfmaq_f32( vnegq_f32( c ), a, b );
    }
    inline float32x4_t nmul_add_f32( float32x4_t a, float32x4_t b, float32x4_t c ) {
      return vfmsq_f32( c, a, b );
    }

    inline float64x2_t mul_add_f64( float64x2_t a, float64x2_t b, float64x2_t c ) {
      return vfmaq_f64( c, a, b );
    }
    inline float64x2_t mul_sub_f64( float64x2_t a, float64x2_t b, float64x2_t c ) {
      return vfmaq_f64( vnegq_f64( c ), a, b );
    }
    inline float64x2_t nmul_add_f64( float64x2_t a, float64x2_t b, float64x2_t c ) {
      return vfmsq_f64( c, a, b );
    }

    // ---- Scalar-matching min/max: (a < b) ? a : b and (a > b) ? a : b -----------------------
    // Not vminq and vmaxq, which order -0 below +0 and let a NaN through from either side.
    inline float32x4_t emin_f32( float32x4_t a, float32x4_t b ) {
      return vbslq_f32( vcltq_f32( a, b ), a, b );
    }
    inline float32x4_t emax_f32( float32x4_t a, float32x4_t b ) {
      return vbslq_f32( vcgtq_f32( a, b ), a, b );
    }
    inline float64x2_t emin_f64( float64x2_t a, float64x2_t b ) {
      return vbslq_f64( vcltq_f64( a, b ), a, b );
    }
    inline float64x2_t emax_f64( float64x2_t a, float64x2_t b ) {
      return vbslq_f64( vcgtq_f64( a, b ), a, b );
    }

    // ---- Equality checks (exact IEEE: NaN != NaN) -------------------------------------------
    inline bool all_eq_f32( float32x4_t a, float32x4_t b ) {
      return vminvq_u32( vceqq_f32( a, b ) ) == 0xFFFFFFFFu;
    }
    inline bool all_eq_xy_f32( float32x4_t a, float32x4_t b ) {
      uint32x4_t eq = vceqq_f32( a, b );
      return vgetq_lane_u64( vreinterpretq_u64_u32( eq ), 0 ) == 0xFFFFFFFFFFFFFFFFull;
    }
    inline bool all_eq_xyz_f32( float32x4_t a, float32x4_t b ) {
      uint32x4_t eq = vsetq_lane_u32( 0xFFFFFFFFu, vceqq_f32( a, b ), 3 );
      return vminvq_u32( eq ) == 0xFFFFFFFFu;
    }
    inline bool all_eq_f64( float64x2_t a, float64x2_t b ) {
      uint64x2_t eq = vceqq_f64( a, b );
      return ( vgetq_lane_u64( eq, 0 ) & vgetq_lane_u64( eq, 1 ) ) == 0xFFFFFFFFFFFFFFFFull;
    }

    // ---- Shuffles / swizzles ----------------------------------------------------------------
    inline float64x2_t swap_f64( float64x2_t x ) { return vextq_f64( x, x, 1 ); }

    inline float32x4_t tbl1_f32( float32x4_t x, uint8x16_t idx ) {
      return vreinterpretq_f32_u8( vqtbl1q_u8( vreinterpretq_u8_f32( x ), idx ) );
    }
    inline float32x4_t tbl2_f32( float32x4_t a, float32x4_t b, uint8x16_t idx ) {
      uint8x16x2_t pair = { { vreinterpretq_u8_f32( a ), vreinterpretq_u8_f32( b ) } };
      return vreinterpretq_f32_u8( vqtbl2q_u8( pair, idx ) );
    }

    // [ x1 x2 x0 0 ] and [ x2 x0 x1 0 ] in a single tbl.16b (0xFF zeroes lane 3 for free).
    inline float32x4_t rot1_xyz_f32( float32x4_t x ) {
      const uint8x16_t idx = { 4, 5, 6, 7, 8, 9, 10, 11, 0, 1, 2, 3, 255, 255, 255, 255 };
      return tbl1_f32( x, idx );
    }
    inline float32x4_t rot2_xyz_f32( float32x4_t x ) {
      const uint8x16_t idx = { 8, 9, 10, 11, 0, 1, 2, 3, 4, 5, 6, 7, 255, 255, 255, 255 };
      return tbl1_f32( x, idx );
    }

    // ---- Exact dot products matching styx's FMA formulas ------------------------------------
    // vec2f: fma(a0, b0, a1 * b1)
    inline fp32 dot2_f32( float32x4_t a, float32x4_t b ) {
      return helpers::fmadd( vgetq_lane_f32( a, 0 ), vgetq_lane_f32( b, 0 ),
                             vgetq_lane_f32( a, 1 ) * vgetq_lane_f32( b, 1 ) );
    }
    // vec3f: fma(a0, b0, a1 * b1) + a2 * b2
    inline fp32 dot3_f32( float32x4_t a, float32x4_t b ) {
      fp32 s = helpers::fmadd( vgetq_lane_f32( a, 0 ), vgetq_lane_f32( b, 0 ),
                               vgetq_lane_f32( a, 1 ) * vgetq_lane_f32( b, 1 ) );
      return s + vgetq_lane_f32( a, 2 ) * vgetq_lane_f32( b, 2 );
    }
    // vec4f / quatf: fma(a0, b0, a1 * b1) + fma(a2, b2, a3 * b3)
    inline fp32 dot4_f32( float32x4_t a, float32x4_t b ) {
      float32x4_t even  = vuzp1q_f32( a, b ); // [ a0 a2 b0 b2 ]
      float32x4_t odd   = vuzp2q_f32( a, b ); // [ a1 a3 b1 b3 ]
      float32x2_t pairs = vfma_f32(
        vmul_f32( vget_low_f32( odd ), vget_high_f32( odd ) ), vget_low_f32( even ),
        vget_high_f32( even )
      );
      return vget_lane_f32( pairs, 0 ) + vget_lane_f32( pairs, 1 );
    }

    // vec2: fma(a0, b0, a1 * b1)
    inline fp64 dot2_f64( float64x2_t a, float64x2_t b ) {
      return helpers::fmadd( vgetq_lane_f64( a, 0 ), vgetq_lane_f64( b, 0 ),
                             vgetq_lane_f64( a, 1 ) * vgetq_lane_f64( b, 1 ) );
    }
    // vec3: fma(a0, b0, a1 * b1) + a2 * b2
    inline fp64 dot3_f64( float64x2_t a0, float64x2_t a1, float64x2_t b0, float64x2_t b1 ) {
      fp64 s = helpers::fmadd( vgetq_lane_f64( a0, 0 ), vgetq_lane_f64( b0, 0 ),
                               vgetq_lane_f64( a0, 1 ) * vgetq_lane_f64( b0, 1 ) );
      return s + vgetq_lane_f64( a1, 0 ) * vgetq_lane_f64( b1, 0 );
    }
    // vec4 / quat: (fma(a0, b0, a1 * b1) + a2 * b2) + a3 * b3
    inline fp64 dot4_f64( float64x2_t a0, float64x2_t a1, float64x2_t b0, float64x2_t b1 ) {
      float64x2_t p1 = vmulq_f64( a1, b1 );
      fp64        s  = helpers::fmadd( vgetq_lane_f64( a0, 0 ), vgetq_lane_f64( b0, 0 ),
                                       vgetq_lane_f64( a0, 1 ) * vgetq_lane_f64( b0, 1 ) );
      return ( s + vgetq_lane_f64( p1, 0 ) ) + vgetq_lane_f64( p1, 1 );
    }

    // ---- 2x2 block products for mat4f inverse (matches helpers/mat2_blocks.inl) -------------
    // Uses single-instruction vrev64 / vext / vqtbl1q_u8 and pre-negates the subtracted factor
    // so vneg executes off the vmul -> vfma critical path.
    inline float32x4_t mat2_mul_f32( float32x4_t a, float32x4_t b ) {
      const uint8x16_t i0303 = { 0, 1, 2, 3, 12, 13, 14, 15, 0, 1, 2, 3, 12, 13, 14, 15 };
      const uint8x16_t i2121 = { 8, 9, 10, 11, 4, 5, 6, 7, 8, 9, 10, 11, 4, 5, 6, 7 };
      float32x4_t      b0303 = tbl1_f32( b, i0303 );
      float32x4_t      b2121 = tbl1_f32( b, i2121 );
      float32x4_t      a1032 = vrev64q_f32( a );
      return vfmaq_f32( vmulq_f32( a1032, b2121 ), a, b0303 );
    }
    inline float32x4_t mat2_adj_mul_f32( float32x4_t a, float32x4_t b ) {
      const uint8x16_t i3300 = { 12, 13, 14, 15, 12, 13, 14, 15, 0, 1, 2, 3, 0, 1, 2, 3 };
      const uint8x16_t i1122 = { 4, 5, 6, 7, 4, 5, 6, 7, 8, 9, 10, 11, 8, 9, 10, 11 };
      float32x4_t      a3300 = tbl1_f32( a, i3300 );
      float32x4_t      a1122 = vnegq_f32( tbl1_f32( a, i1122 ) );
      float32x4_t      b2301 = vextq_f32( b, b, 2 );
      return vfmaq_f32( vmulq_f32( a1122, b2301 ), a3300, b );
    }
    inline float32x4_t mat2_mul_adj_f32( float32x4_t a, float32x4_t b ) {
      const uint8x16_t i3030 = { 12, 13, 14, 15, 0, 1, 2, 3, 12, 13, 14, 15, 0, 1, 2, 3 };
      const uint8x16_t i2121 = { 8, 9, 10, 11, 4, 5, 6, 7, 8, 9, 10, 11, 4, 5, 6, 7 };
      float32x4_t      b3030 = tbl1_f32( b, i3030 );
      float32x4_t      b2121 = vnegq_f32( tbl1_f32( b, i2121 ) );
      float32x4_t      a1032 = vrev64q_f32( a );
      return vfmaq_f32( vmulq_f32( a1032, b2121 ), a, b3030 );
    }

  } // namespace neon
} // namespace styx
