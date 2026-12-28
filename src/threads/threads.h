#pragma once

// styx::thr: a thread pool, and jobs with types on top of it.
//
//   pool        threads that wait for work; run_pieces cuts a loop into pieces for them
//   start, start_all, run_all, wait, wait_all, is_done
//               a job is a function from an argument struct to a result, waited for like a promise

#include "pool.h"

#include "jobs.h"
