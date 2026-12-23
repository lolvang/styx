#pragma once

// direction_extremes' per-level choices, from the level's folder (each file included once).

#if defined( VECMATH_HAS_AVX )
#include "../avx/extremes_avx.inl"
#else
#if defined( VECMATH_HAS_SSE2 )
#include "../sse/extremes_sse.inl"
#else
#if defined( VECMATH_HAS_NEON )
#include "../neon/extremes_neon.inl"
#else
#include "../scalar/extremes_scalar.inl"
#endif
#endif
#endif
