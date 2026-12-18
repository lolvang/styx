# Wider registers, measured again at the present alignments

Several wider-register versions of the matrix operations were ruled out before the matrices had their present alignment. On 2026-12-07 mat2f became 32-byte aligned, and mat2, mat3f and mat3 became 64-byte aligned (mat3f and mat3 with explicit padding up to 64 and 128 bytes). This exploration measures those versions again. It also tests whether taking rows out of a wide register was slow because of the alignment or the way the matrix was stored, or whether the extract itself costs.

Every candidate gives the library's bits (exact.cpp, 1,000,000 random inputs per candidate with zeros of both signs, denormals, infinities and NaNs, 0 differences on clang and MSVC at avx, v3 and v4).

```
python zig.py explore wide-aligned-exact -Doptimize=ReleaseFast
python zig.py explore wide-aligned-speed -Doptimize=ReleaseFast
python msvc.py explore wide-aligned-speed --release=fast
```

Measured on 2026-12-07 on Zen 5, clang (zig) and MSVC, each level built for its oldest CPU.

## How it is measured

speed.cpp runs each operation over 128 inputs (in L1) in four modes. In batch mode the compiler may overlap the operations (throughput). Single mode puts a compiler barrier between them, as benchmarks/simd_paths does. Chained mode feeds each result into the next operation (latency). Fresh mode first writes the input with a negation and then reads it, so a load that can't take its data from the store has to wait.

In fresh mode each variant gets a writer that stores the matrix the way the variant loads it: the library's negation for the library, and a zmm negation for the zmm candidates. Real code would need every writer to store that way.

The candidates store straight into the destination. A first run returned the candidates' results by value. The library's mat3f operator= then copied them with a 32-byte and a 16-byte store, and the zmm load right after waited 4-7 ns. Every zmm candidate looked far worse in fresh mode, and on MSVC in chained mode too.

## Results

ns per operation, the faster of the two runs; lower is better. lib = library, cand = candidate. batch is throughput, chained is latency, fresh includes the negation that writes the input.

### Whole matrix in zmm at v4

| Operation | Candidate | clang batch | clang chained | clang fresh | MSVC batch | MSVC chained | MSVC fresh |
|---|---|---:|---:|---:|---:|---:|---:|
| mat3f a + b | one zmm | 0.41 → 0.21 | 0.28 → 0.19 | 0.73 → 0.42 | 0.45 → 0.20 | 0.31 → 0.40 | 0.73 → 0.44 |
| mat3f a * b | one zmm | 0.78 → 0.51 | 2.74 → 2.56 | 1.15 → 0.68 | 0.77 → 0.50 | 2.68 → 2.74 | 1.08 → 0.66 |
| mat2 a + b | one zmm | 0.46 → 0.21 | 0.29 → 0.19 | 0.73 → 0.41 | 0.21 → 0.20 | 0.31 → 0.19 | 0.43 → 0.41 |
| mat3 a + b | zmm + ymm | 0.65 → 0.38 | 0.38 → 0.28 | 1.47 → 1.49 | 0.47 → 0.38 | 0.39 → 0.32 | 1.62 → 1.63 |
| mat3 a + b | two zmm (padding too) | 0.65 → 0.42 | 0.38 → 0.28 | 1.47 → 1.53 | 0.47 → 0.41 | 0.39 → 0.31 | 1.62 → 1.48 |

The ruled-out reasons no longer hold. mat2 in one zmm lost on 2026-12-05 because at 32-byte alignment every other matrix crossed a cache line. mat3 as zmm + ymm lost for the same reason. mat3f needed a masked 48-byte store, which doesn't forward to a later load (4.3 ns). With 64-byte alignment nothing crosses a line, and the padding lets mat3f use a plain zmm store.

MSVC already merged mat2's two ymm into one zmm at v4, so only clang gains there. mat3f a + b on MSVC is 0.09 ns slower in a chain.

### mat3f inverse divided in one zmm at v4

| Candidate | clang batch | clang chained | clang fresh | MSVC batch | MSVC chained | MSVC fresh |
|---|---:|---:|---:|---:|---:|---:|
| 16-byte row loads | 1.65 → 1.81 | 6.76 → 7.38 | 2.00 → 2.34 | 1.93 → 2.11 | 7.69 → 8.50 | 2.37 → 2.88 |
| rows out of a zmm | 1.65 → 1.81 | 6.76 → 7.36 | 2.00 → 2.35 | 1.93 → 2.34 | 7.69 → 7.82 | 2.37 → 3.21 |

Still slower on both compilers. On 2026-12-07 at 16-byte alignment, clang gained 10% with the zmm division. That gain came against a library that has since moved to one ymm division for rows 0 and 1.

### Rows taken out of the whole-matrix registers

The library's determinants read single rows with 16-byte loads (32-byte loads for mat4). The candidates load the matrix as the other operations do and extract the rows. Every matrix here is aligned, and in fresh mode a whole-matrix store wrote it, so the load gets its data from the store.

| Operation | Level | clang batch | clang fresh | MSVC batch | MSVC fresh |
|---|---|---:|---:|---:|---:|
| mat4f determinant | avx | 1.54 → 1.53 | 2.16 → 2.14 | 1.46 → 1.61 | 2.08 → 2.23 |
| mat4f determinant | v3 | 1.19 → 1.20 | 1.78 → 1.80 | 1.21 → 1.37 | 1.73 → 1.89 |
| mat4f determinant | v4 | 1.19 → 1.54 | 1.85 → 2.16 | 1.21 → 1.52 | 1.82 → 2.14 |
| mat3f determinant, rows 0-1 from the ymm | avx | 0.93 → 0.94 | 1.34 → 1.34 | 0.94 → 1.11 | 1.34 → 1.55 |
| mat3f determinant, rows 0-1 from the ymm | v3 | 0.86 → 0.86 | 1.42 → 1.42 | 0.89 → 0.95 | 1.27 → 1.41 |
| mat3f determinant, rows from a zmm | v4 | 0.85 → 0.86 | 1.35 → 1.34 | 0.86 → 1.06 | 1.22 → 1.61 |
| mat4 determinant, rows from two zmm | v4 | 1.68 → 1.68 | 2.20 → 2.20 | 1.52 → 1.73 | 1.94 → 2.10 |

The extracts cost even with aligned matrices that a whole store wrote, so the cost isn't about alignment or the way the matrix was stored. MSVC is 7-25% slower wherever it extracts. Clang is equal at avx and v3, probably because it turns an extract from a loaded register back into a narrower load. At v4 it keeps the zmm extract (vextractf32x4) and is 25-30% slower for mat4f. The library's 16-byte row loads stay.

## What it would take to adopt the zmm layouts

At v4 mat3f, mat2 and mat3 would hold the whole matrix in zmm (mat3: zmm + ymm), the way mat4f and mat4 already do. Every operation that writes one of them would have to store it the same way: constructors, copies and assignment included. A zmm load after narrower stores waits 4-7 ns (the first run above). The single-row readers (determinant, m * v, v * m) keep their narrow loads, which take their data from inside a whole store without waiting.

The fresh-mode times include a writer that stores the same way as the load, so they show what the change would give once every writer does that.

The padding would then go through the zmm arithmetic. Nothing reads it, and the negation test already skips it, so it can't change any result's bits. Today the constructors leave it uninitialised, though, and denormals there could hit slow paths. With the zmm layout the constructors would store zeros there, and every operation would keep it at zero, -0 or NaN, never a denormal. In this exploration the static arrays start at zero.

## What was adopted (2026-12-07)

All three layouts went into the library at v4, every writer storing whole, and were then measured in simd_paths and in the mixed benchmark. Only mat3f stays: one zmm `[ r0 | r1 | r2 | pad ]`, the padding kept +0 by the writers. mat2 and mat3 went back to their ymm rows, keeping the 64-byte alignment.

simd_paths times each operation in a loop where the iterations overlap, so it shows the writers' gain. The mixed benchmark chains operations, so each one waits for the one before it, and there the readers came out slower. A row load from a matrix just written by one zmm store, or a writer that first inserts its rows into a zmm, adds latency that the overlapping loop hides.

Mixed benchmark at v4, zmm layouts off → on, ns per operation, lower is better (two runs with the layouts on agreed to 0.01 ns; "–" is a change under 8%):

| Type | Operation | MSVC | clang |
|---|---|---|---|
| mat3f | a+b | 0.28 → 0.23 | 0.26 → 0.22 |
| mat3f | a*s | 0.39 → 0.28 | 0.29 → 0.25 |
| mat3f | a*b | – | 0.85 → 0.59 |
| mat3f | m*v | 0.83 → 0.93 | 0.50 → 0.58 |
| mat3f | transpose | 0.47 → 0.60 | – |
| mat3f | determinant | 1.23 → 1.46 | – |
| mat3f | inverse | 2.29 → 2.53 | – |
| mat2 | a*b | 0.45 → 0.65 | – |
| mat2 | transpose | 0.27 → 0.36 | 0.22 → 0.19 |
| mat2 | inverse | 1.03 → 1.19 | – |
| mat3 | a*b | 1.36 → 1.77 | – |
| mat3 | transpose | 0.38 → 0.53 | 0.30 → 0.36 |
| mat3 | determinant | 1.00 → 1.17 | 0.64 → 0.71 |

Whole programs, ns per program at v4: clang 2.7 float and 3.7 double with or without the layouts; MSVC float 3.0 both ways, MSVC double 4.1 → 4.2-4.3. mat3f keeps clang's a * b gain and leaves MSVC float programs unchanged; mat2 and mat3 lose more on their readers than they gain.

While mat2 was in zmm, MSVC with -arch:AVX512 merged two zero-extended 128-bit divisions into one zmm division by a vector whose upper lanes were undefined, so z and w came out NaN. Code that builds a row from a computed low half with a zero-extension can meet this; dividing the whole row by `[ s s 1 1 ]` avoided it.

## mat2 candidates removed (2026-12-07)

mat2 later became one packed 32-byte block, `[ m00 m01 m10 m11 ]` with no padding, so a whole matrix fits one ymm and the "one zmm" candidate above no longer has a layout to load. Its code was taken out of variants.h, exact.cpp and speed.cpp; the figures above stay as the record of the padded-row layout.
