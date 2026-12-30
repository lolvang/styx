#pragma once

// styx::physics: rigid bodies on top of the shapes and contacts of styx::geometric.
//
// A world of bodies and joints (world.h, joints.h), and step (step.h), which moves it. The step's
// parts can be called on their own: the contact search (contacts.h), the pass that keeps bodies
// from catching on seams in the ground (seams.h), the two solvers (soft_step.h, avbd.h), waking and
// sleeping (sleep.h), and what happens at the borders of a world of which only a part is loaded
// (borders.h), storing the rest (storing.h) and swapping parts of it round a focus (grid.h).
// Searches from one body or shape are in queries.h, what hit what in a step in hits.h, and the
// bodies' poses copied out to be drawn in poses.h, a whole world copied out to be searched while
// the next step runs in still.h. Which bodies are close enough to look at is kept
// in each world by its broad phase (broad_phase.h).

// No implicit fusion here either, as in vecmath and geometric (see the pragma in geometric.h): a
// simulation must not change by the compiler's choice of what to fuse.
#if defined( __clang__ ) && ( defined( __FMA__ ) || defined( __ARM_FEATURE_FMA ) )
#pragma float_control( push )
#pragma clang fp contract( off )
#define STYX_PHYSICS_CONTRACT_OFF
#endif

#include "world.h"

#include "avbd.h"
#include "borders.h"
#include "contacts.h"
#include "grid.h"
#include "hits.h"
#include "joints.h"
#include "poses.h"
#include "queries.h"
#include "seams.h"
#include "sleep.h"
#include "soft_step.h"
#include "step.h"
#include "still.h"
#include "storing.h"

#include "layout.h"

#if defined( STYX_PHYSICS_CONTRACT_OFF )
#pragma float_control( pop )
#undef STYX_PHYSICS_CONTRACT_OFF
#endif
