#pragma once

// styx::mem: memory for styx's higher-level code. styx never allocates behind the caller's back;
// code that needs memory takes it from an arena the caller owns.

#include "../os/os.h"

#include "arena.h"
#include "byte_stream.h"
#include "checksum.h"
#include "compare.h"
#include "copy.h"
#include "equal.h"
#include "region.h"
#include "set.h"
#include "typed_arena.h"
