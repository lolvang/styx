#pragma once

// styx::os: the OS calls styx is built on, one plain function per call, with a branch per
// platform (Windows, POSIX). All of styx's OS-specific code lives here; the rest of styx
// (the arenas in styx::mem, the Timer in styx::timer, the thread pool in styx::thr) is written against these functions.
// They are public: code outside styx may call them too.

#include "clock.h"
#include "memory.h"
#include "thread.h"
