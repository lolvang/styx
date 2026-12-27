#pragma once

// Hooks for programs that study the algorithms, such as the explorations: macros the code calls
// with a value or asks for a choice, as the arenas call STYX_MEM_FAIL. A program defines the ones
// it wants, before it includes styx, as a call to a function of its own, and keeps the state
// there. By default a hook is empty, or its usual answer. All files of a program must define them
// alike. They follow the code they sit in and may change without notice.

// The core's support function is called by GJK or EPA.
#if !defined( STYX_HOOK_SUPPORT_CALL )
#define STYX_HOOK_SUPPORT_CALL()
#endif

// Why EPA stopped: 1 no face, 2 lower bound fell, 3 passed the upper bound, 4 iteration cap,
// 5 converged, 6 horizon below 3 edges.
#if !defined( STYX_HOOK_EPA_EXIT )
#define STYX_HOOK_EPA_EXIT( why )
#endif

// Whether a float hull's scan computes in fp32 only.
#if !defined( STYX_HOOK_FP32_SCAN )
#define STYX_HOOK_FP32_SCAN() false
#endif

// The feature the manifold found on a hull's face: its normal, and its count of vertices in ids,
// which has room for all the hull's. The hook may change them.
#if !defined( STYX_HOOK_HULL_FEATURE )
#define STYX_HOOK_HULL_FEATURE( hull, feature )
#endif

// Whether the lean hull splits its faces of hull_split_from or more corners.
#if !defined( STYX_HOOK_SPLIT_FACES )
#define STYX_HOOK_SPLIT_FACES() true
#endif

// A phase of the lean hull's build ends: 1 split form, 2 copy, 3 lowering, 4 neighbours and edges,
// 5 start table; or 6, the float converter's lowering. 0 comes where the first of them begins.
#if !defined( STYX_HOOK_LEAN_PHASE )
#define STYX_HOOK_LEAN_PHASE( phase )
#endif

// A phase of Quickhull ends: 1 setup and the extremes, 2 the extremes added, 3 the first hand-out,
// 4 the steps, 5 merging, 6 writing. 0 comes where it begins.
#if !defined( STYX_HOOK_QUICKHULL_PHASE )
#define STYX_HOOK_QUICKHULL_PHASE( phase )
#endif
