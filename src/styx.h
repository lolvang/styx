#pragma once

// STYX_INCLUDE_WINDOWS_H: include the real <windows.h> before any of styx, as code that includes
// it first would (see os/helpers/win32.h). styx's tests define it.
#if defined( _WIN32 ) && defined( STYX_INCLUDE_WINDOWS_H )
#include <windows.h>
#endif

#include "vecmath/vecmath.h"

#include "batch/batch.h"

#include "os/os.h"

#include "util/utils.h"

#include "memory/memory.h"

#include "collections/collections.h"

#include "threads/threads.h"

#include "algo/algo.h"

#include "geometric/geometric.h"

#include "physics/physics.h"
