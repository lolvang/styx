# Tests

The tests are quick checks of everything in styx. They use
[Catch2](https://github.com/catchorg/Catch2) v2, vendored here as `catch.hpp`, and are built from
`tests.cpp`, which includes `single_headers/styx.h` through `setup.h`. Every build is C++17.

The same checks at full size are the validations, the exhaustive checks, which run only when
named. See [Validations](#validations).

## Running the tests

All commands are run from the repository root. Build and run all tests:

```sh
python build.py test
```

One layer alone, while working in it. The layers are `os`, `memory`, `collections`,
`threads`, `util`, `vecmath`, `batch`, `algo`, `geometric` and `physics`:

```sh
python build.py test physics
```

This builds and runs `layers/<layer>.cpp` instead of the whole set: the same tests of that layer
alone, which compile and run faster. The layers above a changed one use it too, so finish with
`test needed`.

### Only what a change needs

`test needed` finds out by itself which layers to test, and at which CPU levels, from what has
changed since they last passed:

```sh
python build.py test needed
```

It preprocesses every layer's tests at every level and compares the text with the last passing
run's. A change to AVX code shows only at the levels that include it. A change to common code shows
at all of them alike, and then the highest level and scalar are run. Changed comments need no test.

A layer that builds on a changed one is tested at one level, to see that the two still fit. Errors
in the changed layer are for its own tests to find.

Each compiler and kind of build (mode, options, CPU) has its own record of what passed, so the first
run of each tests everything. A layer that fails is tested again next time. `-Dlevels=scalar,v4`
makes it choose from those levels only.

Code that is the same text at every level can still go wrong at just one of them, by its rounding or
its number of lanes. `test-all` is what finds that: run it now and then.

### CPU levels

`test` builds for the highest CPU level the target CPU has. Another level is picked with
`-Dlevel`, here with the oldest target CPU of that level too:

```sh
python build.py test -Dlevel=avx -Dcpu=sandybridge
```

`test-all` runs the tests at every level the target CPU has. It takes a layer name too, as does
`test-min-cpu`:

```sh
python build.py test-all
```

`test-min-cpu` builds each level with the oldest target CPU it runs on, which checks that no level
uses instructions it shouldn't. See
[Choosing the CPU level](../src/vecmath/README.md#choosing-the-cpu-level).

```sh
python build.py test-min-cpu
```

The compilers, the other options (`-Dcompiler`, `-Dfast-simd`, `-Dmem-poison`, `-Dasan` and more)
and the platforms are in [Building and tools](../tools/README.md).

### The single headers

`test-headers` builds and runs the programs in `single_headers/` here: each single header compiled
alone, and a few mixes of them. Each program uses every layer its headers hold once, so a missing
layer fails to compile. It builds them at `-Dlevel` and at scalar, and `styx.h` at every level.

Warnings are errors here, so that a program that includes styx gets none from it: `-Wall -Wextra`
with clang, `-W4` with MSVC.

```sh
python build.py test-headers
```

### The test program

The program prints which CPU level, trig, norm and SIMD modes it was built with, checks that the
CPU has those instructions, then runs every test. It takes Catch's arguments, which `-Dpargs`
passes on.

`build.py` runs a few tests per process and many processes at a time, so a test must not count on
another having run before it, or on being the only one to use a file. With `-Dpargs` each program
runs once, as if started by hand.

Two slower trig accuracy sweeps (10× the angles of the quick ones) are hidden. Run them by their
tag:

```sh
python build.py test vecmath -Dpargs='[trig]'
```

## How they are organised

The test headers are `*_test.h` files, grouped in folders like `src/`. A few (the math, trig,
random number and utility tests) lie directly in `test/`. Each layer has a header in `layers/`
that includes its test headers, and next to it a program of those alone.

`tests.cpp` includes `setup.h`, then every layer's header, then `main.h`. A layer's program,
`layers/<layer>.cpp`, is the same three with one layer. `setup.h` turns on what the tests always
build styx with: the real `<windows.h>` first, the alignment check, the arenas' index check, and a
full arena that throws instead of aborting.

With clang, each layer's tests are compiled as an object of its own, in parallel, and Catch
(`catch.cpp`) as one that it keeps, which halves the build time. The other builds compile
`tests.cpp` whole.

## Adding a test

A test goes in the `*_test.h` file of what it tests, as a Catch test case in namespace `styx`:

```cpp
#pragma once

namespace styx {
  namespace length_test {
    TEST_CASE( "vec3_length_of_1_2_2" ) { CHECK( len( vec3( 1, 2, 2 ) ) == 3 ); }
  } // namespace length_test
} // namespace styx
```

The test header includes neither styx nor Catch, since `setup.h` has done so before it.

A new test header also needs an include in its layer's header, such as `layers/vecmath.h`, which
puts it in both the layer's program and all tests. Test names must differ across all layers, since
they end up in one program. If a header uses helpers from another, the order of the includes
matters: see the comments in `layers/physics.h` and `layers/geometric.h`.

A new layer needs `layers/<name>.h`, `layers/<name>.cpp` and an include in `tests.cpp`. The build
finds the layer names from the `.cpp` files in `layers/`.

The code blocks of the [physics README](../src/physics/README.md) are repeated in
`physics/readme_test.h`: change both.

## Validations

The validations in [validations/](../validations/README.md) are the exhaustive checks: the tests'
own checks on much larger inputs, such as the grid hull against Quickhull on 3,000 points or every
collision pair in many poses. They run only by name, in release unless an optimize mode is given,
so the tests stay quick.

```sh
python build.py validate -l
python build.py validate hull-grid
```

A group name (`hull`, `collision`, `shape`, `memory`, `physics`, `vecmath`) or `all` runs several.
[validations/README.md](../validations/README.md) explains how to add one.

## Files

| File or folder | What it is |
|---|---|
| `tests.cpp` | all tests in one program |
| `setup.h` | what every test program starts with: styx's options, styx, printing, Catch |
| `main.h` | the test programs' `main` |
| `catch.hpp` | Catch2 v2, vendored |
| `catch.cpp` | Catch by itself, for the clang build |
| `math_test.h`, `trig_test.h` | math and trigonometry tests (part of the vecmath layer) |
| `random_test.h`, `utils_test.h` | random number and utility tests (part of the util layer) |
| `layers/` | per layer a header with its tests, and a program of those alone |
| `os/`, `memory/`, `collections/`, `threads/` | those layers' tests and helpers |
| `vecmath/`, `batch/`, `algo/` | those layers' tests |
| `geometric/`, `physics/` | those layers' tests |
| `single_headers/` | one program per single header and a few mixes (`test-headers`) |
