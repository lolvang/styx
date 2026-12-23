#pragma once

// The level's lanes, which the algorithms in helpers/ are written over: the avx code from the avx
// level, the sse code at v1 and v2, else the scalar code. Each file is included once (the single
// header keeps only the first include of a file).

#if defined( VECMATH_HAS_AVX )
#include "../avx/lanes_avx.inl"
#else
#if defined( VECMATH_HAS_SSE2 )
#include "../sse/lanes_sse.inl"
#else
#if defined( VECMATH_HAS_NEON )
#include "../neon/lanes_neon.inl"
#else
#include "../scalar/lanes_scalar.inl"
#endif
#endif
#endif

// At AVX-512 also the wide lanes, for the scans that use them.
#if defined( VECMATH_HAS_AVX512 )
#include "../avx512/lanes_avx512.inl"
#endif
