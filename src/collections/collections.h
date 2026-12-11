#pragma once

// styx::col: collections on styx's arenas. They take their memory from an arena the caller
// owns, through mem::arena_ref, and never free it: what they leave behind stays until the
// arena's reset. Their operations are free functions, found by argument-dependent lookup;
// code that uses many of them can pull them in with `using namespace styx::col`.
//
//   slice<T>          a view of elements of any type: pointer and count
//   str_slice         a view of UTF-8 text: pointer and size in bytes, no zero byte promised
//   str               finished text: a str_slice whose byte after the end is zero
//   string_builder    appends text into an arena and finishes it as a str
//   fixed_array<T>    an array whose capacity is given when it is made
//   block_array<T>    an array that grows in fixed blocks behind a directory
//   (the dedicated array is mem::typed_growing_arena<T>, with view() for its slice)
//   hash_map<K, V>    a hash map with its entries in insertion order, erase by marking
//
// Bounds and lifetime checks run only under STYX_MEM_CHECK, as the arenas' own.

#include "../memory/memory.h"
#include "../vecmath/vecmath.h"

#include "array.h"
#include "map.h"
#include "slice.h"
#include "str.h"
#include "string_builder.h"
