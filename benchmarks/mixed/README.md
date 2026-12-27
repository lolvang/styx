# Benchmark: mixed programs

`simd_paths` times one operation over and over: the batch use case. The per-value API is meant
for code like `n = norm( cross( b - a, c - a ) ); p = m * vec4( n, 0 );`, where each result feeds
the next operation and every operation runs among different neighbours. This benchmark times that
kind of code.

`generate.cpp` writes random straight-line programs of 4 to 8 operations each (by default 1920 of
them, from a fixed seed, so every compiler and level runs the same programs) into
`mixed_programs.inl`. `mixed.cpp` includes them, times every program whole and fits each
operation's cost by least squares:

    program time = sum of count * cost over the operations + loads * load cost
                   + stores * store cost + per-run cost

The fitted cost is what one more of the operation adds to a program, on average over random
neighbours. It is not a latency or a throughput but a mix of both, as in real code: the program
runs on 16 independent inputs, so the CPU overlaps them as far as its window allows. Fused or
folded operations show up as cheap (e.g. `a*s` that becomes part of the next operation's FMA).

The same pairs of builds as `simd_paths` are run (each level for the oldest CPU it runs on, next to
scalar code for the same CPU, and `-Dbench-cpu` / `-Dbench-scalar-cpu` with zig), and
`simd_paths/compare.cpp` prints them side by side: one table per precision with the code each
operation runs at the level (as in `simd_paths`, e.g. `avx512` for mat4 at `v4`; the rows in
parentheses get the code of the precision's vectors), the scalar code's and the level's cost in ns
per operation, and the level's speedup (scalar ns / level ns, above 1 = the level is faster).

## Reading the results

- **`(whole program)`** is the mean measured time of all programs, in ns per program run; its
  speedup is the SIMD level's gain over scalar code in mixed code. It is measured, not fitted, and
  the most reliable number here.
- **Operations**: the fit's standard error is about 0.03-0.2 ns per cost (the notes at the end
  print the range per build), and two different program sets (other seeds) give costs that differ
  by about 0.05 ns on average and up to 0.2 ns. So a speedup of an operation that costs 0.1-0.3 ns
  says little; the slower operations (matrix products, inverses, determinants, quaternions) are
  resolved.
- **A program run** is one pass of a program over one input index: its operations on one set of
  inputs, with its results stored. Every time in these tables is per program run (the measured
  time of NI inputs × PASSES passes, divided by both).
- The three fit terms that are not operations, in ns:
  - `(input load)`: what one more value read from the input pools adds (`const vec3 l0 = ...`).
  - `(result store)`: what one more result written to the output adds (`store( o + 64, t5 )`).
  - `(per program run)`: the fixed cost of a program run whatever its operations: the loop
    around it (counter, branch, output pointer) and anything else the same in every program
    (clang 2026-12-05: 0.3-1.0 ns at the SIMD levels).

  They absorb loop and memory costs and can trade time with the operations (in MSVC's scalar
  build the cheap vector operations fit to about 0, and their time shows up in `(input load)`),
  so they can come out at 0 or slightly negative: they are fit terms, not measurements.
- The notes give per build: the programs fitted, how many were left out (an output was inf, NaN or
  denormal; they also stay out of the fit), the mean program time, R^2 and the residual. R^2 is
  about 0.9: the rest is how operations interact, which no per-operation cost can capture.

Longer programs fit worse: with 24-40 operations each, the costs moved by 0.2-0.6 ns between
program sets and some came out negative, because the overlap between operations dominates. More
programs help little beyond 1920: with 3840 the gap between program sets fell only from 0.046 to
0.042 ns (float) and 0.066 to 0.049 ns (double), for twice the compile time.

## Running

- zig: `python build.py bench-mixed` (also part of `python build.py bench`, after `bench-simd-paths`).
- MSVC: `python build.py bench-mixed -Dcompiler=msvc`, with the same options (also part of `python build.py bench -Dcompiler=msvc`).
  Output goes to `build\msvc\bench-mixed`; `-Dbench-asm` also writes each program's asm listing,
  gzipped (70-100 MB each unzipped, about 6 s more build time per program).
- `generate <file> [<programs> [<seed> [<min ops> <max ops>]]]` writes another program set, e.g.
  to check how much the costs depend on it.

How the work is kept from being optimised away is described at the top of `mixed.cpp`: every
result is either the input of a later operation or a stored output, no computation appears twice,
the inputs are random and escape, a compiler barrier follows every pass, and the outputs are
checksummed.
