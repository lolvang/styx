# Benchmark: SIMD paths

`simd_paths.cpp` times styx's operations on every SIMD path and `compare.cpp` puts the runs side
by side, so you can see where a hand-written SIMD version is
faster than the scalar one and where it isn't. It covers vectors, quaternions and matrices, in
both precisions. Arithmetic, `dot`, `cross`, `len`, `norm` and `clamp` are timed, plus for matrices
`a*b`, `m*v`, `v*m`, `transpose`, `determinant` and `inverse`.

One build covers one CPU level (see `src/vecmath/vecmath.h`), so one float path and one double
path. Four release builds cover all six: `v3` (`sse4` + `avx2`), `avx` (`sse4` again + `avx`),
`v1` (`sse2`; its double types use the scalar code, whose times are not kept) and `scalar`
(`float` + `double`). A path timed twice keeps its first time (`sse4` from `v3`). The SIMD levels'
builds and the scalar build each take their own CPU, i.e. the instructions the compiler may use:

- the same CPU for both compares the implementations with equal tools. Built for a path's own
  CPU (e.g. x86-64-v2 for `sse4`), this shows whether the hand-written version beats what the
  compiler makes of the scalar code with the same instructions;
- a newer CPU for the scalar build shows what the compiler gains from wider vectors, e.g. scalar
  code built for AVX-512 against the `sse4` path, which never uses more than SSE4.

`compare` then prints which CPUs were used and one table per precision and mode.
Each table shows the time on every path in ns per operation. It also shows each SIMD path's
speedup over the scalar path (scalar time / SIMD time): above 1 the SIMD version is faster, around
1 or below it gains nothing.

Every operation is timed in two modes:

- **batch**: the compiler may vectorise the loop over many elements, as in code that transforms
  arrays. Here the compiler can process several elements per instruction with the scalar code.
  It uses the widest vectors the CPU has, so the scalar path often wins.
- **single**: loop vectorisation is off, so each operation is computed on its own, as in code that
  transforms one vector or matrix at a time. This compares the implementations themselves. The
  loop is unrolled by hand into four operations per iteration, with a compiler barrier between
  them so they can't be packed into one vector operation. Otherwise the loop overhead and code
  placement decide cheap operations: MSVC unrolls the scalar build's loops but not loops of
  intrinsics, and a loop doing one cheap operation per iteration can run up to twice as slow
  depending on where it lands in the executable.

Each operation's inputs and results fit in 16 KB, so they stay in L1 and the time is the
operation's, not the cache's: a large type such as `mat4` uses fewer elements and more passes than
`vec2`, and every operation computes the same number of results per run.

How the work is kept from being optimised away is described at the top of `simd_paths.cpp`.

## Running

Zig (clang), from the repo root:

```sh
zig build bench-simd-paths                  # everything for this machine's CPU, run, compare
zig build bench-simd-paths -Dbench-cpu=x86_64_v2   # SIMD paths and scalar code for x86-64-v2
zig build bench-simd-paths -Dbench-scalar-cpu=x86_64_v4   # SIMD paths native, scalar AVX-512
zig build bench-simd-paths -Dfast-trig      # with VECMATH_FAST_TRIG
zig build bench-simd-paths -Dfast-norm      # with VECMATH_FAST_NORM
```

`-Dbench-cpu` is the CPU for the SIMD levels' builds, `-Dbench-scalar-cpu` the one for the scalar
build; each takes `native`, `baseline` or a zig CPU name (`x86_64_v2`, `sandybridge`,
`x86_64_v3`, `x86_64_v4`, `znver5`, ...; `zig targets` lists them). `-Dbench-cpu` defaults to the
target CPU (`-Dcpu`, default native), `-Dbench-scalar-cpu` to `-Dbench-cpu`. Paths that need
instructions `-Dbench-cpu` lacks are left out and named at the top of the output (e.g. `avx2` and
`avx` for `x86_64_v2`, where `v2` times `sse4` instead of `v3`). The CPUs must run on this machine.

MSVC, from a Developer Command Prompt (x64). The first argument is the instruction set for the
SIMD levels' builds, the second the one for the scalar build: `SSE2` (no `-arch` switch), `AVX`,
`AVX2` or `AVX512`. The first defaults to `AVX2`, the second to the first. MSVC compiles every
level for any of them.

```bat
benchmarks\simd_paths\build_msvc.bat
benchmarks\simd_paths\build_msvc.bat SSE2 SSE2
benchmarks\simd_paths\build_msvc.bat AVX2 AVX512 FAST_TRIG
benchmarks\simd_paths\build_msvc.bat SSE2 SSE2 FAST_NORM
```

The MSVC script writes its programs and the raw results (`V3.txt` and so on) to
`build\bench\simd_paths`. A run takes about 10 seconds.

## Reading the asm

The MSVC script also writes an asm listing per build (`bench-V3.asm` and so on), with the
source lines as comments. To find an operation, search it for its `BENCH(` line, e.g.
`BENCH( "mat4 inverse"`. The listings add about 3% to the build time.

Every timed loop is its own function, a lambda's `operator()` (`??R<lambda_...>`). That keeps
MSVC inlining the timed operation: when all loops were in one function it ran out of inlining
budget and timed some operations through a call. A `call` to a styx function inside a timed loop
means the operation wasn't inlined. On the scalar paths MSVC leaves `mat4 inverse` out of line,
as it would in user code.

The input arrays reach each loop as the lambda's parameters, not as captures. MSVC keeps the
lambda's body out of line, so captured pointers live in the lambda object, and since the stores to
the output could alias it as far as MSVC knows, it reloaded both pointers for every element of the
SIMD types: about 0.2 ns per operation, enough to put e.g. mat4 `v*m` at 0.8× when it really is
1×.

With clang, every timed loop ends with a `# bench: <batch|single> <operation>` comment. Compile one
CPU level to asm and search for it:

```sh
zig c++ -std=c++17 -O3 -march=x86_64_v3 -DNDEBUG -DVECMATH_V3 -S -masm=intel benchmarks/simd_paths/simd_paths.cpp -o bench.s
```

The loop is the last backward jump above the comment. Each operation name appears twice, once for
float and once for double.

The two compilers give very different results: clang vectorises scalar code much more than MSVC.
Check both before deciding that a SIMD version isn't worth it. Close the heavier programs while
it runs; the time is the fastest of 15 runs, which removes most of the noise.
