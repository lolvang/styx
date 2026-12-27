# Benchmark: SIMD paths

`simd_paths.cpp` times styx's operations on every CPU level and `compare.cpp` puts the runs side
by side, so you can see where a hand-written SIMD version is faster than the scalar one and where
it isn't. It covers vectors, quaternions and matrices, in
both precisions. Arithmetic, `dot`, `cross`, `len`, `norm` and `clamp` are timed, plus for matrices
`a*b`, `m*v`, `v*m`, `transpose`, `determinant` and `inverse`.

One build covers one CPU level (see `src/vecmath/level.h`), and each type runs the code its
files have for that level: the float vectors, quaternions and mat3f the sse files, mat2f and mat4f
the avx files from `avx` up, and the double types the sse files at `v1` and `v2` and the avx files
from `avx` up. `code_path.h` names that code per operation. By default every SIMD level (`v1`, `v2`, `avx`, `v3`, `v4`) is built for the oldest CPU it
runs on, next to a build of the scalar code (`VECMATH_SCALAR`) for the same CPU. Each such pair
is fair: the compiler gets the same instructions for the scalar code as the level's code may use,
so the pair shows whether the hand-written version beats what the compiler makes of the scalar
code. The CPUs can also be chosen, e.g. scalar code built for AVX-512 against every level, to see
what the compiler gains from wider vectors.

`compare` then prints which CPUs were used, the levels left out, and one table per precision and
mode. Each table has four columns per level: the code the operation runs (`code`), the time of
the scalar code of its pair (`scalar`) and of the level's code (headed with the level, e.g. `v3`),
both in ns per operation, and the level's speedup (`x`, scalar time / level time): above 1 the
SIMD version is faster, around 1 or below it gains nothing.

The code is named after its files and the newest instruction set whose branches it takes: `sse2`
or `sse4` for the sse files, `avx`, `avx2` or `avx512` for the avx files (only mat4f and mat4 have
AVX-512 branches), and `float` or `double` for the scalar code. At `v4`, for example, the float
table shows `sse4` for the vectors, `avx2` for mat2f and `avx512` for mat4f.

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

Every buffer sits in one 1 MB block aligned to 1 MB (`bench_block.h`, a styx arena), so every
run puts every buffer at the same address below 1 MB. With heap buffers some rows jumped between
runs: clang mat2f `transpose` and `a*s` took 15-25% longer in about 1 run in 3, exactly the runs
where an input and the output landed in different 1 MB blocks (Zen 5). `benchmarks/mixed` uses
the same block.

How the work is kept from being optimised away is described at the top of `simd_paths.cpp`.

## Running

clang, from the repo root:

```sh
python build.py bench-simd-paths                  # fair pairs: each level and scalar for its oldest CPU
python build.py bench-simd-paths -Dbench-cpu=native     # every level and the scalar code for this CPU
python build.py bench-simd-paths -Dbench-scalar-cpu=x86_64_v4   # every level against scalar AVX-512
python build.py bench-simd-paths -Dfast-trig      # with VECMATH_FAST_TRIG
python build.py bench-simd-paths -Dfast-simd      # with VECMATH_FAST_SIMD (and fast trig)
```

`-Dbench-cpu` is the CPU for every level's build (default: each level's oldest CPU),
`-Dbench-scalar-cpu` the one for the scalar builds (default: the CPU of the level each is paired
with); each takes `native`, `baseline` or a zig CPU name (`x86_64_v2`, `sandybridge`, `x86_64_v3`,
`x86_64_v4`, `znver5`, ...; `zig targets` lists them). Levels that need instructions `-Dbench-cpu`
or this machine lack are left out and named at the top of the output (e.g. `avx`, `v3` and `v4`
for `x86_64_v2`). A CPU named in either option must run on this machine, else the build stops
with an error.

MSVC takes the same step and options; a CPU maps to the `-arch` switch of its level (`x86_64`,
`x86_64_v2`: none, `sandybridge`: `AVX`, `x86_64_v3`: `AVX2`, `x86_64_v4`: `AVX512`, `native`: this
machine's highest):

```bat
python build.py bench-simd-paths -Dcompiler=msvc
python build.py bench-simd-paths -Dfast-trig -Dcompiler=msvc
python build.py bench-simd-paths -Dbench-cpu=x86_64_v3 -Dbench-scalar-cpu=x86_64_v4 -Dcompiler=msvc
python build.py bench-simd-paths -Dfast-simd -Dfast-trig=false -Dcompiler=msvc
```

The programs and their raw results (`bench-v3-x86_64_v3.txt`,
`bench-scalar-x86_64_v3.txt` and so on) go to `build\<compiler>\bench-simd-paths`.

## Reading the asm

The MSVC build also writes an asm listing per program, gzipped (`bench-v3-x86_64_v3.asm.gz` and so
on), with the source lines as comments. To find an operation, search it for its `BENCH(` line,
e.g. `rg -z -n "BENCH\( \"mat4 inverse\"" build\msvc\bench-simd-paths\bench-v3-x86_64_v3.asm.gz`, or
open it with `zless`.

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
