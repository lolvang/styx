// All tests, in one program. layers/ has a header with each layer's tests, and next to it a
// program of those alone. The clang build makes all tests from those programs' sources instead of
// this file (build.py).
#include "./setup.h"

#include "./layers/os.h"
#include "./layers/memory.h"
#include "./layers/collections.h"
#include "./layers/threads.h"
#include "./layers/util.h"
#include "./layers/vecmath.h"
#include "./layers/batch.h"
#include "./layers/algo.h"
#include "./layers/geometric.h"
#include "./layers/physics.h"

#include "./main.h"
