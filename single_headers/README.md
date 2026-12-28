# Single headers

This folder holds the whole library in one file and each part of it with only what that part
needs, so code that wants the arenas or the vectors alone doesn't compile the rest. Copy the
header you want, or add this folder to the include path. Everything lives in namespace `styx`.

The headers are generated from `src/`. Never edit them: make the change in `src/` and
[regenerate](#regenerating).

```cpp
#include "styx_util.h"
#include "styx_vecmath.h"

#include <cstdio>

using namespace styx;

int main() {
  xor_shift::Rng32 rng( 1 );
  const vec3       v( rng.drand(), rng.drand(), rng.drand() );
  std::printf( "length %f\n", len( v ) );
  return 0;
}
```

## Which header

| header | for | holds |
|---|---|---|
| `styx.h` | everything | every layer below |
| `styx_os.h` | the clock, memory pages, threads and a semaphore | types, os |
| `styx_memory.h` | the arenas, copy, equal, compare | types, base, os, memory |
| `styx_collections.h` | slices, arrays, the hash maps, text | types, base, os, memory, collections |
| `styx_threads.h` | the thread pool and typed jobs | types, base, os, memory, collections, threads |
| `styx_util.h` | random numbers, the timer, CPU detection | types, os, util |
| `styx_vecmath.h` | vectors, quaternions, matrices, trigonometry | types, base, vecmath |
| `styx_batch.h` | the SIMD scans over arrays | types, base, vecmath, batch |
| `styx_algo.h` | algorithms on indices, keys and graphs (union-find, grouping by key, sorts) | types, base, os, memory, collections, util, algo |
| `styx_geometric.h` | shapes, hulls, GJK, EPA, MPR, manifolds | types, base, os, memory, collections, util, vecmath, batch, algo, geometric |
| `styx_physics.h` | a world of rigid bodies and joints | types, base, os, memory, collections, threads, util, vecmath, batch, algo, geometric, physics |

The layers are styx's parts in the order they build on each other. types are the number types
(int8 to uint64 of exactly their width, usize, isize, uintptr, fp32, fp64) and base the compiler
hints, the CPU level and `mem::copy`. styx's own code uses these names rather than the standard
library's (`usize` for `std::size_t`), so a search for `std::` finds real standard library use.

Each layer has a README of its own; [src/README.md](../src/README.md) links to them.

## Mixing headers

Any mix of the headers can be included, in one file or in several: each layer sits inside its own
guard (`STYX_LAYER_<NAME>`) and comes in once. So `styx_vecmath.h` and `styx_collections.h`
together share their types and base layers, and either with `styx.h` adds nothing twice.

Options such as the [CPU level](../src/vecmath/README.md#choosing-the-cpu-level) and the
[speed options](../src/vecmath/README.md#speed-or-exact-results) must be the same for every styx
header in a program, as they are for `src/`.

## Regenerating

`tools/single_header.py` generates the headers. `build.py` runs it before every run, so after a
change in `src/` any build step brings them up to date. To do it by hand, from the repository
root:

```sh
python tools/single_header.py
```

This tells whether they are up to date:

```sh
python tools/single_header.py --check
```

How the generator works is in
[Building and tools](../tools/README.md#regenerating-the-single-headers).

## Files

| File | What it is |
|---|---|
| `styx.h` | the whole library |
| `styx_<part>.h` | one part and the layers it needs (see [Which header](#which-header)) |
