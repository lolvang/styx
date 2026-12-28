# Validations

Exhaustive checks of an algorithm's output: the tests' own checks run on much larger inputs, such
as the grid hull against Quickhull on 3,000 points or every pair of collision shapes in many poses.
The tests (`test/`) stay quick checks of everything; a validation runs only when named.

```sh
python build.py validate -l
python build.py validate hull-grid
python build.py validate hull-grid,mem-copy
python build.py validate collision
python build.py validate all -Dcompiler=msvc
```

A name can be one validation, a group (`hull`, `collision`, `shape`, `memory`, `physics`,
`threads`, `vecmath`) or `all`.
Arguments after the names go to Catch, such as `-d yes` for each case's time. The program is
built in release unless an optimize mode is given, at `-Dlevel` for the target CPU, into
`build/clang/validate/` or `build/msvc/validate/`. All of them take a few seconds.

## How it is built

`validations.cpp` includes `test/tests.cpp` with `STYX_VALIDATIONS` defined, which leaves out the
tests' `main`, and then the validation headers, one per area like `test/`. Each validation is a
Catch test case tagged `[validation][<group>][<name>]` that calls a check function of the tests
at a large size:

```cpp
TEST_CASE( "validation: hull, grid hull", "[validation][hull][hull-grid]" ) { hull_test::grid_hull_matches( 3000 ); }
```

The test calls the same function at a small size, so both run the same checks. `main` turns the
names into a Catch tag filter and runs only those cases.

## Adding a validation

1. Make the test's body a function of its size in the `*_test.h` file, and have the test call it
   small enough to take a few milliseconds in a debug build.
2. Add a test case calling it at the full size to the area's header here, tagged as above.
3. Add the name, group and a line on what it checks to the table in `validations.cpp`.
