#pragma once
#include "../geometric/debug_mesh_test.h"
#include "../geometric/gjk_test.h"
#include "../geometric/hull_test.h"

// After gjk_test.h, whose helpers it uses (a blank line keeps clang-format from sorting it
// first).
#include "../geometric/contact_test.h"

#include "../geometric/manifold_test.h"
#include "../geometric/mpr_test.h"
#include "../geometric/scene_file_test.h"
#include "../geometric/shape_bytes_test.h"
#include "../geometric/shape_test.h"
