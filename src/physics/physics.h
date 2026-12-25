#pragma once

// styx::physics: rigid bodies on top of the shapes and contacts of styx::geometric.
//
// So far a world of bodies and joints that can be filled, changed, dumped and restored, the search
// for its contacts, and a solver for them, the soft step. Joints are not solved yet.

// No implicit fusion here either, as in vecmath and geometric (see the pragma in geometric.h): a
// simulation must not change by the compiler's choice of what to fuse.
#if defined( __clang__ ) && ( defined( __FMA__ ) || defined( __ARM_FEATURE_FMA ) )
#pragma float_control( push )
#pragma clang fp contract( off )
#define STYX_PHYSICS_CONTRACT_OFF
#endif

#include "world.h"

#include "contacts.h"
#include "joints.h"
#include "soft_step.h"

#include "layout.h"

#if defined( STYX_PHYSICS_CONTRACT_OFF )
#pragma float_control( pop )
#undef STYX_PHYSICS_CONTRACT_OFF
#endif
