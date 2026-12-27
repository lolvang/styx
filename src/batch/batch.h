#pragma once

// The batch API (namespace styx::batch): one operation over many elements, where the per-value
// types (vec3, mat4) compute one value at a time. Each function takes arrays of its input types
// and writes or returns its results; the arrays need not be of one length, and each function
// documents its layout (one array of vec3, separate x, y and z arrays, triangles as consecutive
// corners or as index triples). Results are the same as the per-value code's, bit for bit, at
// each level.
//
// Layout, as in vecmath: one header per operation or group of operations (its .inl holds the
// definitions), each algorithm written once in helpers/ over the level's lanes, and the lanes per
// level in avx/, sse/ and scalar/. A function with code of its own for a level puts it in that
// level's folder.

// No implicit fusion in the batch code either, as in vecmath (see the pragma there): its results
// must equal the per-value code's at every level, so only the lanes' fmadd and fmsub fuse.
#if defined( __clang__ ) && ( defined( __FMA__ ) || defined( __ARM_FEATURE_FMA ) )
#pragma float_control( push )
#pragma clang fp contract( off )
#define STYX_BATCH_CONTRACT_OFF
#endif

#include "distances.h"
#include "extremes.h"
#include "planes.h"
#include "triangles.h"
#include "wide.h"

#if defined( STYX_BATCH_CONTRACT_OFF )
#pragma float_control( pop )
#undef STYX_BATCH_CONTRACT_OFF
#endif
