#pragma once
#include "../geometric/debug_mesh_test.h"
#include "../geometric/gjk_test.h"
#include "../geometric/hull_test.h"

// After gjk_test.h, whose helpers they use (a blank line keeps clang-format from sorting them
// first).
#include "../geometric/axis_box_test.h"
#include "../geometric/box_tree_test.h"
#include "../geometric/cast_test.h"
#include "../geometric/combined_test.h"
#include "../geometric/contact_test.h"
#include "../geometric/hull_cut_test.h"

#include "../geometric/manifold_test.h"
#include "../geometric/mpr_test.h"
#include "../geometric/scene_file_test.h"
#include "../geometric/shape_bytes_test.h"
#include "../geometric/shape_cut_test.h"
#include "../geometric/shape_test.h"
#include "../geometric/triangle_test.h"
