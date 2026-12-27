# Exploration: strings on an arena

What a string builder that appends into a styx arena costs against `std::string`, how its growth strategies compare in time and in arena bytes, what number formatting costs inside such a builder, and what a plain slice (pointer and length) costs against `std::string_view` and `std::string` when parsing. It only measures prototypes; it decides nothing about the design (collections plan, step 2).

The workloads are modelled on styx's own code: the comma-separated name lists in `benchmarks/chains/chains.cpp`, the generated source lines in `benchmarks/mixed/generate.cpp`, and the tab-separated parsing in `benchmarks/simd_paths/compare.cpp`.

## Files

`speed.cpp` holds the prototypes and times them. The prototypes, all inside the file:

- `slice`: a pointer and a length, chars only, with free functions for equality, find, cut at a char, trim and starts_with.
- `str`: a finished, immutable string (pointer and length); its byte after the end is a zero only when it was finished with one.
- `builder`: appends into an arena (`append` of a slice or a char, `append_int`, `append_fixed3`, and `tail` / `commit` to format straight into its free space), then `finish` with or without a closing zero.
- `cat`: sized once, like Abseil's StrCat: sums the pieces' lengths, pushes once and copies; integers are first formatted into a small buffer per piece.

The builder's growth variants:

- `top_double`: grows in place when its buffer is still the arena's last allocation, else copies to a new block of twice the capacity (at least 32 bytes).
- `top_exact`: grows in place by exactly the missing bytes when on top, so it keeps no slack; when not on top it copies with doubling as `top_double`.
- `copy_double`: always copies to a new block of twice the capacity.
- `own_arena`: a `growing_arena` of its own, so it always grows in place (doubling) and never checks whether it is on top.
- `cat_once`: the sized-once `cat` above.
- `top_double mem::copy`: `top_double` appending with styx's `mem::copy`; every other arena variant copies with `std::memcpy`.
- `col::string_builder`: the library's builder, appending the separator as the literal `", "`; `col::string_builder slice` appends it as a `str_slice` instead, whose length the copy sees only at run time.
- `+zero`: the same variant finished with a closing zero.

How the builder knows it is on top: it keeps no arena of its own. After each of its pushes it records the arena's `pos()`. If `pos()` still has that value at the next grow, nothing was pushed since, and a push of the extra bytes with alignment 1 returns the bytes right after its buffer; the program checks that it does and aborts otherwise. The finished strings keep their builder's unused capacity: the arena has no public call to give the tail of the last allocation back.

The comparisons:

- `std_plus`: an `operator+` chain, as chains and generate do (`std::string( ", " ) + name`, `std::to_string` for integers).
- `std_append`: `+=` / `append` on one `std::string`; integers through `std::to_chars` into a stack buffer.
- `std_reserve`: the same after `reserve` (the exact total for joins, 64 bytes for a source line).
- `snprintf+copy`: a whole line formatted by `snprintf` into a stack buffer, then copied into the arena with its zero.
- For numbers: `snprintf` and `std::to_chars` straight into the builder's free space, a hand-written formatter, `std::to_string`, `std::to_chars` into a `std::string`, and `std::ostringstream`.
- For parsing: the same steps with `std::string_view`, and with `std::string`, whose `substr` copies.
- For hashing: FNV-1a 64 over a slice, `std::hash<std::string>` and `std::hash<std::string_view>`.

The workloads:

- Join: N names of 6 to 20 characters joined with ", " into one string, for N = 10, 300 and 100000. Also two lists built in turn from the same names on one arena, as chains builds two lists side by side; then neither builder stays on top for long (`own_arena` gives each list its own arena).
- Lines: 1000 source lines of 11 pieces each with two integers (`const <type> <name> = in.<pool>[<int>][<int>];`, about 46 bytes), each its own finished string. The `std::string` variants push them into a reserved `std::vector`, cleared at the start of each operation.
- Numbers: 10000 integers (1 to 10 digits, a quarter negative), or 10000 doubles from 0 to 1e6 as `"%.3f"`, each followed by a space, appended to one string.
- Fields: 2000 lines like compare's input (`precision \t path \t op \t time`, 31 bytes on average, the time padded with 0-2 spaces): split into four fields, look up the first three among 2, 4 and 24 known names, test starts_with "vec3_", trim the time and find its '.'.
- Hash: keys of 8, 24, 100 and 1000 bytes, 4096 keys or 256 KiB of them.

Every arena variant resets its arena at the start of each operation, so the arena bytes after one operation are its use. The program checks that every variant produces the same output as the group's first (except `std::to_string` for doubles, which prints six decimals) and prints a note if one differs. A sample is enough operations for at least 2 ms (Windows' clock ticks every 100 ns), the time is the fastest of 7 samples, and every group runs twice.

## Running

```sh
python build.py explore arena-string-speed
```

```bat
python build.py explore arena-string-speed -Dcompiler=msvc
```

Both build it in release. It runs in about 4 seconds.

## Results (2026-12-10)

Serial runs, each pinned to CPU 16 of a Ryzen 9 9950X3D (Zen 5; the CCD with the 32 MiB L3) with nothing else running, level v4. Every cell is clang / MSVC, the better of the two runs. Both runs were within 5% of each other except where noted below each table. No variant's output differed from its group's first, and the hand-written `%.3f` formatter matched `snprintf` on all 10000 doubles.

### Joining names

ns per name, lower is better; clang / MSVC. arena/output = arena bytes in use after one join / bytes of the joined string, for N = 10 / 300 / 100000; 1.00 = no waste, lower is better; the same on both compilers; "-" = no arena.

| method | N = 10 | N = 300 | N = 100000 | arena/output |
|---|---:|---:|---:|---:|
| top_double | 2.46 / 2.14 | 1.83 / 1.46 | 3.78 / 7.45 | 1.02 / 1.90 / 1.40 |
| top_double mem::copy | 3.37 / 4.00 | 3.05 / 3.55 | 11.83 / 12.31 | 1.02 / 1.90 / 1.40 |
| top_exact | 5.63 / 5.25 | 6.06 / 5.39 | 7.45 / 10.49 | 1.00 / 1.00 / 1.00 |
| copy_double | 2.64 / 2.51 | 1.94 / 1.76 | 4.04 / 8.08 | 1.78 / 3.80 / 2.80 |
| own_arena | 2.43 / 2.24 | 1.83 / 1.62 | 3.82 / 7.82 | 1.02 / 1.90 / 1.40 |
| cat_once | 2.25 / 3.43 | 2.16 / 2.28 | 3.92 / 7.45 | 1.00 / 1.00 / 1.00 |
| std_plus | 22.31 / 25.69 | 16.38 / 20.62 | 22.96 / 33.72 | - |
| std_append | 12.73 / 12.46 | 8.33 / 2.97 | 13.51 / 12.79 | - |
| std_reserve | 7.94 / 4.01 | 7.79 / 2.08 | 10.59 / 9.46 | - |

The joined string is 126 bytes at N = 10, 4.3 KB at 300 and 1.5 MB at 100000. Runs that moved more than 5%, MSVC: `cat_once` at 300 (2.28 / 2.60), and at 100000 `top_exact` (10.49 / 11.72), `std_plus` (33.7 / 35.9), `std_append` (12.8 / 13.8) and `std_reserve` (9.5 / 11.4).

### Two lists in turn

ns per name (both lists together), lower is better; clang / MSVC. arena/output = arena bytes in use / bytes of both lists, for N = 10 / 300 / 100000; 1.00 = no waste, lower is better; the same on both compilers.

| method | N = 10 | N = 300 | N = 100000 | arena/output |
|---|---:|---:|---:|---:|
| top_double | 3.26 / 4.04 | 2.12 / 3.50 | 4.16 / 9.62 | 2.32 / 2.65 / 2.62 |
| top_exact | 4.55 / 5.16 | 2.15 / 3.51 | 4.31 / 9.20 | 2.56 / 2.55 / 2.67 |
| copy_double | 3.40 / 3.85 | 2.18 / 3.49 | 4.21 / 8.97 | 2.58 / 2.84 / 2.80 |
| own_arena | 3.12 / 3.70 | 2.02 / 3.49 | 3.98 / 9.11 | 1.55 / 1.43 / 1.40 |
| std_append | 14.96 / 16.03 | 8.69 / 5.65 | 13.49 / 13.24 | - |

Runs that moved more than 5%, MSVC at 100000: `top_double` (9.62 / 10.43) and `top_exact` (9.20 / 9.76).

### Generated source lines

ns per line (about 46 bytes, 11 pieces), lower is better; clang / MSVC. arena/output = arena bytes in use after 1000 lines / bytes of the lines without zeros; 1.00 = no waste, lower is better; the same on both compilers; "-" = no arena.

| method | ns per line | arena/output |
|---|---:|---:|
| top_double | 19.17 / 20.51 | 1.85 |
| top_double mem::copy | 24.74 / 31.73 | 1.85 |
| top_double+zero | 19.64 / 20.60 | 1.85 |
| top_exact | 35.70 / 35.90 | 1.35 |
| top_exact+zero | 35.01 / 35.65 | 1.35 |
| copy_double | 20.26 / 22.77 | 2.99 |
| own_arena | 18.74 / 20.46 | 1.85 |
| cat_once | 26.75 / 33.78 | 1.00 |
| cat_once+zero | 26.85 / 34.03 | 1.02 |
| snprintf+copy | 134 / 140 | 1.02 |
| std_plus | 132 / 133 | - |
| std_append | 98.6 / 92.2 | - |
| std_reserve | 74.8 / 50.4 | - |

Runs that moved more than 5%, MSVC: `std_append` (92 / 98) and `std_reserve` (50 / 58).

### Numbers

ns per number (the number and a space appended), lower is better; clang / MSVC. Integers average 6.7 output bytes each, doubles 8.3; `std::to_string` of a double prints six decimals, 11.3 bytes.

| method | integers | doubles `%.3f` |
|---|---:|---:|
| builder_hand | 2.68 / 3.64 | 3.31 / 5.46 |
| builder_to_chars | 4.84 / 3.69 | 26.1 / 31.9 |
| builder_snprintf | 33.6 / 34.1 | 121 / 141 |
| std_to_string | 15.2 / 10.1 | 136 / 304 (`%f`) |
| std_to_chars | 12.0 / 8.19 | 32.1 / 33.5 |
| ostringstream | 36.6 / 117 | 447 / 292 |

Zig's libc++ has the floating-point `std::to_chars` (C++17), so both compilers run every row. Runs that moved more than 5%, integers: clang `builder_to_chars` (4.84 / 5.33); MSVC `builder_hand` (3.64 / 4.22), `std_to_string` (10.1 / 11.0) and `std_to_chars` (8.2 / 9.2).

### Parsing fields

ns per line (31 bytes), lower is better; clang / MSVC.

| method | ns per line |
|---|---:|
| slice | 30.7 / 34.2 |
| string_view | 32.7 / 42.5 |
| std_string | 53.0 / 69.1 |

Runs that moved more than 5%: clang `slice` (30.7 / 32.3); MSVC `slice` (34.2 / 53.7) and `string_view` (42.5 / 52.0).

### Hashing

ns per key, lower is better; clang / MSVC; columns are the key length in bytes.

| method | 8 B | 24 B | 100 B | 1000 B |
|---|---:|---:|---:|---:|
| fnv1a64_slice | 1.74 / 2.03 | 6.19 / 9.85 | 47.2 / 51.6 | 684 / 688 |
| std_hash_string | 1.91 / 1.90 | 2.61 / 7.58 | 8.19 / 48.7 | 36.6 / 686 |
| std_hash_string_view | 1.76 / 2.04 | 2.31 / 9.90 | 7.21 / 51.5 | 38.3 / 683 |

Runs that moved more than 5%, clang at 1000 bytes: `std_hash_string` (36.6 / 46.4) and `std_hash_string_view` (38.3 / 42.3).

## Observations

### The copy routine

The biggest single difference in the builder came from how it copies each small piece. With styx's `mem::copy` instead of `std::memcpy`, the same `top_double` builder took 1.4-3.1x as long to join names (pieces of 2 and 6-20 bytes) and 1.3-1.55x as long for source lines; at 100000 names on clang 11.8 against 3.8 ns per name. The prototypes therefore use `std::memcpy` everywhere else.

The likely cause: below 256 bytes the run-time `mem::copy` copies its tail by the bits of n, in pieces of 32, 16, 8, 4, 2 and 1 bytes, each behind a branch on n, and those branches mispredict on random short lengths; `memcpy` uses two overlapping moves per size class instead. This was not measured further.

Since 2026-12-11 `mem::copy` copies short lengths as zig's memcpy does, with overlapping blocks and one branch per factor of 4, as an out-of-line call (explorations/mem_copy). The `top_double mem::copy` row then took, in ns per name or line, clang / MSVC, lower is better (before → after):

| workload | clang | MSVC |
|---|---:|---:|
| join 10 names | 3.37 → 2.92 | 4.00 → 2.94 |
| join 300 names | 3.05 → 2.47 | 3.55 → 2.42 |
| join 100000 names | 11.83 → 4.61 | 12.31 → 4.78 |
| source lines | 24.74 → 23.25 | 31.73 → 22.93 |

Against `std::memcpy` (`top_double` in the same run) it is still 18-36% slower on clang and 9-47% slower on MSVC, except MSVC at 100000 names, where it is faster (4.78 against 7.82). The separator ", " is a constant 2 bytes; with `std::memcpy` the compilers can turn that copy into one 2-byte move, while `mem::copy` makes a call for it (not checked in the assembly).

The assembly confirmed it: with `std::memcpy` clang's join stores the separator as one 2-byte move, and with `mem::copy` it calls the out-of-line short copy for it. Since then (2026-12-11), on clang and gcc, `mem::copy` copies a length the compiler knows inline, as the blocks of that length (`__builtin_constant_p`); a run-time length still makes the call. ns per name or line on clang, one run of each build, lower is better; x = against `std::memcpy`'s `top_double` in the same run, below 1 = faster:

| workload | `top_double mem::copy` before → after | x before → after |
|---|---:|---:|
| join 10 names | 2.82 → 2.28 | 1.17 → 0.94 |
| join 300 names | 2.28 → 1.67 | 1.23 → 0.89 |
| join 100000 names | 2.31 → 1.73 | 0.59 → 0.45 |
| source lines | 22.87 → 19.68 | 1.16 → 0.99 |

MSVC has no such builtin, so there the call stays: against `std::memcpy` it is 12% slower at 10 names, 30% at 300, 3% for source lines, and 3.9x faster at 100000 names (2.03 against 7.90 ns).

### The library's builder on MSVC

For MSVC the length has to be in the type instead: `string_builder` gained an append for char arrays, which a literal is. It is forced inline, so a literal's `strlen` folds when compiling and only `mem::copy` of the array's length minus one remains, one 2-byte store for `", "`. An array whose text ends earlier is copied up to its zero, as before.

That alone was not enough. MSVC did not inline the builder's `room`, the capacity check, so every append made a call before copying anything. `room` is now forced inline, with the growth left to the compiler; forcing the growth out of line instead cost clang 0.2-0.6 ns per name.

ns per name, lower is better; each cell is the two runs of one build (2026-12-11). At styx a15f103 a literal still went through `str_slice`, so its separator was a run-time copy too; "now" is with both changes. The `std::memcpy` prototype is `top_double` in the same runs:

| join | compiler | memcpy prototype | a15f103 | literal now | slice now |
|---|---|---:|---:|---:|---:|
| 10 names | clang | 2.39-2.41 | 1.89-1.90 | 1.88-1.89 | 1.88-1.89 |
| 300 names | clang | 1.83-1.84 | 1.50 | 1.48-1.49 | 1.48-1.49 |
| 10 names | MSVC | 2.34 | 3.84-3.86 | 2.10-2.13 | 2.66-2.69 |
| 300 names | MSVC | 1.64-1.66 | 3.28-3.29 | 1.65-1.67 | 2.29-2.34 |

clang is unchanged: `__builtin_constant_p` already made the separator one store after inlining, and its builder beats the prototype by 19-21%. On MSVC the literal join went from 1.6-2.0x the prototype to 0.90-1.01x. A separator held in a `str_slice` is still 14-41% slower there, since that copy is a call.

---

### Growth variants

When the builder is alone on its arena, `own_arena` is within 11% of `top_double` and `copy_double` 6-21% slower; `copy_double` also costs more arena: 1.8-3.8x the joined string against 1.0-1.9x. The in-place variants still hold up to twice the string, because their capacity doubles and the finished string keeps the unused part.

`top_exact` keeps no slack, but pushes on nearly every append, and so took 1.4-3.7x as long as `top_double` for joins and 1.75-1.9x for source lines. Its source lines still use 1.35x their bytes, because formatting an integer asks for 20 free bytes first.

With two lists built in turn on one arena, the three variants that share the arena end up at 2.3-2.8x the output in arena bytes and about the same time (except `top_exact` at N = 10, 1.3-1.4x slower); checking whether the buffer is on top saved no copies worth measuring here. Giving each list its own arena brings the bytes down to 1.4-1.6x the output at about the same time.

`cat_once` uses exactly the output's bytes. For joins it took 0.9-1.2x `top_double`'s time on clang and 1.0-1.6x on MSVC; for source lines it was 1.4x (clang) and 1.65x (MSVC) slower than `top_double`, so building eleven pieces, two with integer buffers, and walking them twice cost more than growing a builder twice.

A closing zero cost 0-3% on source lines.

---

### Against std::string

`top_double` was faster than every `std::string` variant in every group, by 2.5-7x on source lines (19-21 against 50-133 ns per line). The closest case is MSVC with a known size: `std_reserve` joins 300 names at 2.08 ns per name against 1.46 for `top_double`, and there it beats `cat_once` (2.28).

The two standard libraries differ a lot on appends: joining 300 names with `append` takes 8.3 ns per name with clang's libc++ and 3.0 with MSVC's library, and `reserve` barely helps libc++ (7.8). `std_plus`, the form chains uses, is the slowest everywhere: 16-34 ns per name.

At 100000 names every method is slower per name than at 300 (the output is 1.5 MB); MSVC's builders took about twice clang's time there (7.5 against 3.8 ns), while the `std_append` and `std_reserve` rows were similar on both.

---

### Numbers

Formatting straight into the builder is the fastest. The hand-written integer formatter took 2.7-3.6 ns per number, `std::to_chars` into the builder 3.7-4.8; going through `std::string` adds about 4.5-7 ns per number (`std_to_chars` against `builder_to_chars`). `snprintf` costs 34 ns per integer and 121-141 per double: 7-9x `to_chars` for integers, 4.5x for doubles. `std::ostringstream` is the slowest: 37 / 117 ns per integer, 447 / 292 per double.

For doubles as `%.3f`, the hand formatter (scale by 1000, round, print as an integer with a point) took 3.3 / 5.5 ns against 26-32 for `to_chars`, and matched `snprintf` on all 10000 values tested. It only covers values below about 1e15 and was not checked on halfway cases.

---

### Slices

Parsing with the slice took 30.7 ns per line on clang and `std::string_view` 32.7 (7% more); on MSVC `std::string_view` took 24% longer (42.5 against 34.2), though both MSVC rows moved a lot between the runs. `std::string` with `substr` copies took 1.7x (clang) and 2.0x (MSVC) the slice's time, although the fields fit the small-string buffer, so none of its copies allocates.

---

### Hashing

FNV-1a 64 settles at about 0.69 ns per byte on long keys on both compilers: each byte waits for the previous byte's xor and multiply. MSVC's `std::hash` is FNV-1a too, and its times match the slice's within 10% at every length except 24 bytes, where `std::hash<std::string>` took 7.6 ns against 9.9 (not examined). libc++'s `std::hash` (its CityHash-based 64-bit hash, which reads 8 bytes at a time) is about as fast at 8 bytes, 2.4x faster at 24 bytes, 6x at 100 bytes and 19x at 1000 bytes. At 8 bytes all three cost about 2 ns per key.
