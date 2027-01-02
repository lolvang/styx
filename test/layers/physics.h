#pragma once
// First those whose helpers the others use, in this order (blank lines keep clang-format from
// sorting them).
#include "../physics/world_test.h"

#include "../physics/joints_test.h"

#include "../physics/soft_step_test.h"

#include "../physics/step_test.h"

#include "../physics/avbd_test.h"

#include "../physics/broad_phase_test.h"

#include "../physics/borders_test.h"
#include "../physics/contacts_test.h"
#include "../physics/energy_test.h"
#include "../physics/hits_test.h"
#include "../physics/lanes_test.h"
#include "../physics/poses_test.h"
#include "../physics/queries_test.h"
#include "../physics/readme_test.h"
#include "../physics/seams_test.h"
#include "../physics/still_test.h"
#include "../physics/storing_test.h"
#include "../physics/threads_test.h"

// After storing_test.h, whose scene it uses
#include "../physics/grid_test.h"
#include "../physics/turns_test.h"

// After threads_test.h, whose comparisons it uses
#include "../physics/combined_test.h"
