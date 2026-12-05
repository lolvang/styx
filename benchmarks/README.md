# Benchmarks

Programs that measure how fast styx is, so decisions about its implementation rest on numbers.
For example, they show whether an operation is worth a hand-written SIMD version. Each benchmark
has its own folder with its sources, an MSVC build script and a README. The README says what the
benchmark measures and how to read its results.

| Folder | Measures | Zig (clang) | MSVC |
|---|---|---|---|
| [`simd_paths/`](simd_paths/README.md) | every operation on every CPU level against scalar code for the same CPU | `zig build bench-simd-paths` | `benchmarks\simd_paths\build_msvc.bat` |
| [`mixed/`](mixed/README.md) | operations in random straight-line programs of mixed operations (per-value code), per level against scalar code | `zig build bench-mixed` | `benchmarks\mixed\build_msvc.bat` |

`zig build bench` runs every benchmark. Run the MSVC scripts from a Developer Command Prompt (x64);
they write to `build\bench\<folder>`.

## Writing a benchmark

- Time release builds, and build everything you compare for the same CPU.
- Check with both compilers: clang vectorises plain scalar code far more than MSVC, so the two
  often disagree.
- Keep the optimiser from removing the work. The inputs must not be known at compile time, and
  every result must be used. `simd_paths/simd_paths.cpp` shows one way to do this.
- Time long enough for the clock: on Windows it ticks every 100 ns.

## Adding a benchmark

1. Add a folder here with the sources, a `README.md` and a `build_msvc.bat` that builds and runs it
   in release.
2. In `build.zig`, add a `bench-<name>` step that builds it in release and runs it
   (`has_side_effects = true`, so results are never cached). Make the `bench` step depend on it.
3. Add a row to the table above.
