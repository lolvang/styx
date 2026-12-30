#pragma once

#include "../batch/batch.h"
#include "../vecmath/vecmath.h"

// No implicit fusion in the geometric code either, as in vecmath (see the pragma there): the
// collision algorithms branch on floating-point results, so a level must not change them by
// contracting a * b + c where the compiler chooses.
#if defined( __clang__ ) && ( defined( __FMA__ ) || defined( __ARM_FEATURE_FMA ) )
#pragma float_control( push )
#pragma clang fp contract( off )
#define STYX_GEOMETRIC_CONTRACT_OFF
#endif

#include "axis_box.h"
#include "box_tree.h"
#include "cast.h"
#include "combined.h"
#include "contact.h"
#include "debug_mesh.h"
#include "gjk.h"
#include "hull.h"
#include "hull_cut.h"
#include "layout.h"
#include "manifold.h"
#include "mpr.h"
#include "scene_file.h"
#include "shape.h"
#include "shape_bytes.h"
#include "shape_cut.h"
#include "triangle.h"

#if defined( STYX_GEOMETRIC_CONTRACT_OFF )
#pragma float_control( pop )
#undef STYX_GEOMETRIC_CONTRACT_OFF
#endif
