# styx

A header-only C++17 library for simulating and measuring things in 3D: a world of rigid bodies and
joints at the top, and under it everything that world is built from, each usable alone.

- **Physics:** rigid bodies, joints with limits and motors, two solvers, sleeping, searches, and
  worlds too big for memory, stored and loaded in parts.
- **Geometry:** convex shapes and convex hulls, the distance between any two, whether they meet, and
  the points where they touch.
- **Vector math:** vectors, quaternions and matrices in double and in float, with hand-written SIMD
  for each level of CPU, next to plain code.
- **Memory and collections:** arenas, regions that can be dumped and restored, and arrays, rings,
  hash maps and text that live in arenas.
- **Threads:** a pool for short loops and for typed jobs that are waited for like promises.
- **Below and beside them:** SIMD scans over arrays, sorting and grouping, random numbers, a timer.

Physics and geometry compute in double precision; hulls can be stored in float to save memory.
Memory comes from arenas that the caller makes and passes in, so nothing in it calls `new` or
`malloc`. It needs nothing but the C++ standard library.

## A first program

A ball that falls on the ground:

```cpp
#include <cstdio>

#include "single_headers/styx.h"

using namespace styx;

int main() {
  // each arena starts at 1 MiB, grows by 1 MiB at a time and may take up to 1 GiB
  const usize        mib = 1 << 20, gib = 1 << 30;
  mem::growing_arena memory( mib, mib, gib ), scratch( mib, mib, gib );
  mem::growing_arena contacts_a( mib, mib, gib ), contacts_b( mib, mib, gib );
  mem::growing_arena resting( mib, mib, gib );

  // a world with room for 100 bodies and 10 joints
  physics::world w = physics::make_world( 100, 10, memory, contacts_a, contacts_b, resting );

  geometric::shape ground =
    geometric::make_box( vec3( 0, -1, 0 ), quat::identity(), vec3( 50, 1, 50 ) );
  geometric::shape ball = geometric::make_sphere( vec3( 0, 3, 0 ), 0.5 );

  physics::add_body( w, ground, 0, scratch ); // no density: it stands still
  physics::body_id id = physics::add_body( w, ball, 700, scratch ); // kg/m^3

  for( int i = 0; i < 180; ++i ) { // three seconds
    physics::step( w, nullptr, 1.0 / 60, physics::step_options{}, scratch );
    scratch.reset();
  }
  printf( "the ball lies at y = %.2f m\n", physics::find_body( w, id )->position.y );
}
```

It prints that the ball lies at y = 0.50 m. Compile it from the root of this repository:

```sh
clang++ -std=c++17 -O2 -march=native -I . ball.cpp -o ball
```

`-march=native` picks the CPU level, here the highest that this machine has.
[Choosing the CPU level](src/vecmath/README.md#choosing-the-cpu-level) tells how to choose another,
and how MSVC does it.

## The parts

Each part is a folder in `src/` with a README that says what it is for and how to use it. They
stand here from the top down: each builds only on parts below it.

| Part | Namespace | What it is for |
|---|---|---|
| [physics](src/physics/README.md) | `styx::physics` | a world of rigid bodies and joints: stepping it, searching it, storing it |
| [geometric](src/geometric/README.md) | `styx::geometric` | shapes, [convex hulls](src/geometric/hulls.md), [distance and contact](src/geometric/contact.md), [meshes and scenes to draw](src/geometric/drawing.md) |
| [algo](src/algo/README.md) | `styx::algo` | algorithms on indices, keys and graphs: sorts, grouping by key, disjoint sets |
| [batch](src/batch/README.md) | `styx::batch` | one operation over many points by SIMD, such as the furthest from a plane |
| [vecmath](src/vecmath/README.md) | `styx` | vectors, quaternions, matrices and trigonometry; the CPU levels and the speed options |
| [threads](src/threads/README.md) | `styx::thr` | a thread pool: loops in pieces, and typed jobs to start and wait for |
| [util](src/util/README.md) | several | random numbers, a timer, the CPU's features |
| [collections](src/collections/README.md) | `styx::col` | slices, arrays, rings, a heap, hash maps and text on arenas |
| [memory](src/memory/README.md) | `styx::mem` | arenas, regions and their dumps, copying and comparing bytes |
| [os](src/os/README.md) | `styx::os` | the few calls to the operating system: memory pages, the clock, threads |

[src/README.md](src/README.md) tells more of how the parts build on each other.

## Using it in a program

Include `single_headers/styx.h` for all of it, or the header of one part, such as
`single_headers/styx_memory.h`, which holds that part and what it needs. They can be mixed freely.
[single_headers/README.md](single_headers/README.md) lists them.

Two choices hold for a whole program, and must be the same for every file that includes styx:

- the CPU level, from the compiler's flags or a macro
  ([Choosing the CPU level](src/vecmath/README.md#choosing-the-cpu-level));
- results that follow the plain formulas to the bit, or the fastest ones
  ([Speed or exact results](src/vecmath/README.md#speed-or-exact-results)).

With gcc, compile with `-ffp-contract=off`.

## Where it runs

| System | CPU | Compilers |
|---|---|---|
| Windows | x86-64 | MSVC, clang |
| Linux | x86-64 | clang, gcc |
| macOS | ARM64 (Apple Silicon) | Apple clang |

On x86-64 there is SIMD code for SSE2, SSE4, AVX, AVX2 with FMA, and AVX-512; on ARM64 for NEON with
FMA. The clang used on Windows and Linux is the one that ships with zig. ARM64 Linux and Windows
builds are compiled, but have not been run.

## Building and testing

styx itself needs no build. `build.py` builds and runs the tests, benchmarks and the rest, with
Python 3 and one of the compilers:

```sh
python build.py test
```

```sh
python build.py test-all --release=fast -Dcompiler=msvc
```

`python zig.py` and `python msvc.py` are short for `python build.py` with clang and with MSVC.
[tools/README.md](tools/README.md) tells what to install and lists every step and option.

## The rest of the repository

| Folder | What is in it |
|---|---|
| [test/](test/README.md) | the tests, one folder per part |
| `validations/` | the tests' checks on much larger inputs, run by name |
| [benchmarks/](benchmarks/README.md) | how fast it is, per CPU level and against plain code |
| [explorations/](explorations/README.md) | the experiments behind the design, and what each one showed |
| [tools/](tools/README.md) | building, the single headers, Linux containers, the [benchmark kit](tools/kit/README.md) for other computers |

[ATTRIBUTIONS.md](ATTRIBUTIONS.md) names the outside sources that styx uses or learned from, and
their licences.
