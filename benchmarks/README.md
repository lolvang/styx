# Benchmarks

Programs that measure how fast styx is, so decisions about its implementation rest on numbers.
For example, they show whether an operation is worth a hand-written SIMD version. Each benchmark
has its own folder with its sources and a README. The README says what the
benchmark measures and how to read its results.

| Folder | Measures | Zig (clang) | MSVC |
|---|---|---|---|
| [`chains/`](chains/README.md) | real kernels (graphics, animation, physics, geometry, filtering) per level against scalar code, next to models from each operation alone and a fit of each operation's cost in them | `zig build bench-chains` | `python build.py bench-chains` |
| [`simd_paths/`](simd_paths/README.md) | every operation on every CPU level against scalar code for the same CPU | `zig build bench-simd-paths` | `python build.py bench-simd-paths` |
| [`mixed/`](mixed/README.md) | operations in random straight-line programs of mixed operations (per-value code), per level against scalar code | `zig build bench-mixed` | `python build.py bench-mixed` |
| [`simulation/`](simulation/README.md) | long-running simulations (many frames or timesteps) per level against scalar code, one at a time, each row reported alone; not part of `bench` | `zig build bench-simulation -Dsim=<names>` | `python build.py bench-simulation -Dsim=<names>` |

`chains` is the main benchmark. Its kernels are real problems, so an outlier comes with a concrete
piece of code to reason about, and it builds and runs in about half the time of `mixed`. Run
`simd_paths` and `mixed` as points of contrast: `simd_paths` for one operation alone, with nothing
around it, and `mixed` for an even mix of every operation in random orders. `simulation` is for
long jobs run one at a time, such as many timesteps of a physics world, and for comparing ways to
do one job.

`zig build bench` and `python build.py bench` run the suite benchmarks (all but `simulation`,
which runs only the simulations named with `-Dsim`); both builds take the same steps
and options. build.py finds Visual Studio itself and writes to `build\msvc\<step>`.

## Writing a benchmark

- Time release builds, and build everything you compare for the same CPU.
- Check with both compilers: clang vectorises plain scalar code far more than MSVC, so the two
  often disagree.
- Keep the optimiser from removing the work. The inputs must not be known at compile time, and
  every result must be used. `simd_paths/simd_paths.cpp` shows one way to do this.
- Time long enough for the clock: on Windows it ticks every 100 ns.

## Adding a benchmark

1. Add a folder here with the sources and a `README.md`.
2. In `build.zig`, add a `bench-<name>` step that builds it in release and runs it
   (`has_side_effects = true`, so results are never cached). Make the `bench` step depend on it.
   Add the same step to `build.py` (`STEPS`), so MSVC runs it too.
3. Add a row to the table above.
