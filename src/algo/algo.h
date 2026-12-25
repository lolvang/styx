#pragma once

// styx::algo: algorithms on indices, keys and graphs, whose results are arrays from an arena the
// caller gives. Work over the elements themselves by SIMD is styx::batch, and containers that
// live on and change are styx::col.
//
//   disjoint_sets   union-find: which elements are connected, by pairs joined one at a time
//   key_groups      items grouped or sorted by a small key, and the edges at each node of a graph
//   insertion_sort, quick_sort, radix_sort, radix_sort_in_place
//                   for items almost in order, in any order, and many of them by a number

#include "disjoint_sets.h"
#include "key_groups.h"
#include "sort.h"
