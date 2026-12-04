# Benchmark: SIMD paths

`simd_paths.cpp` times styx's operations on every SIMD path and `compare.cpp` puts the runs side
by side, so you can see where a hand-written SIMD version is
faster than the scalar one and where it isn't. It covers vectors, quaternions and matrices, in
both precisions. Arithmetic, `dot`, `cross`, `len`, `norm` and `clamp` are timed, plus for matrices
`a*b`, `m*v`, `v*m`, `transpose`, `determinant` and `inverse`.

One build covers one float path and one double path, so three release builds cover all six:
`sse4` + `avx2`, `sse2` + `avx` and `float` + `double`. All three are built for the same CPU, so the
implementation is the only difference. `compare` then prints one table per precision and mode.
Each table shows the time on every path in ns per operation. It also shows each SIMD path's
speedup over the scalar path (scalar time / SIMD time): above 1 the SIMD version is faster, around
1 or below it gains nothing.

Every operation is timed in two modes:

- **batch**: the compiler may vectorise the loop over many elements, as in code that transforms
  arrays. Here the compiler can process several elements per instruction with the scalar code.
  It uses the widest vectors the CPU has, so the scalar path often wins.
- **single**: loop vectorisation is off, so each operation is computed on its own, as in code that
  transforms one vector or matrix at a time. This compares the implementations themselves.

How the work is kept from being optimised away is described at the top of `simd_paths.cpp`.

## Running

Zig (clang), from the repo root:

```sh
zig build bench-simd-paths                  # build for this machine's CPU, run, compare
zig build bench-simd-paths -Dcpu=x86_64_v3  # for another CPU (it must run on this one)
zig build bench-simd-paths -Dfast-trig      # with VECMATH_FAST_TRIG
```

MSVC, from a Developer Command Prompt (x64); the builds use `-arch:AVX2`:

```bat
benchmarks\simd_paths\build_msvc.bat
benchmarks\simd_paths\build_msvc.bat FAST_TRIG
```

The MSVC script writes its programs and the raw results (`SSE4-AVX2.txt` and so on) to
`build\bench\simd_paths`. A run takes about 10 seconds.

The two compilers give very different results: clang vectorises scalar code much more than MSVC.
Check both before deciding that a SIMD version isn't worth it. Close the heavier programs while
it runs; the time is the fastest of 15 runs, which removes most of the noise.
