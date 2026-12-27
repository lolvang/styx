# atan2 exploration

How much `styx::atan2` (in `src/vecmath/atan2.inl`) costs against the C library's `std::atan2`. styx has its own so that results are the same bits on every machine of an FMA family, which the C library's aren't: MSVC's runtime switches to its own FMA code on CPUs that have it. The debug mesh uses it for the angles that weight its normals.

- `atan2_bench.cpp`: both functions over the same 65,536 points, the best of 25 runs, as throughput (independent calls, results stored) and as latency (each call's input moved by the result before, so the calls wait for each other). The points come in two orders: random angles round the circle, so styx's branches (the reduction's range and the quadrant) go either way unpredictably, and the same angles sorted, so they are predictable. Every result is compared with `std::atan2` afterwards.

## Running

From the repo root:

```sh
python build.py explore atan2-bench
python build.py explore atan2-bench -Dcompiler=msvc
```

---

## What it showed

2026-12-19, on the owner's machine, not pinned to a core; two runs of each build agreed within 0.1 ns, but a couple of single figures moved by up to 0.8 ns (clang's std sweep throughput, 5.1 to 5.9).

ns per call, lower is better. Ratio = styx ns / std ns: above 1 = styx slower. ulp = styx's largest difference from `std::atan2` over the points.

| build | order | std throughput | styx throughput | ratio | std latency | styx latency | ratio | ulp |
|---|---|---:|---:|---:|---:|---:|---:|---:|
| clang (zig, MinGW's C library) | random | 13.7 | 7.6 | 0.55 | 21.2 | 21.8 | 1.03 | 1 |
| clang | sweep | 5.3 | 4.4 | 0.84 | 14.2 | 17.7 | 1.24 | 1 |
| MSVC (its own C runtime) | random | 13.1 | 13.3 | 1.02 | 20.9 | 19.7 | 0.94 | 1 |
| MSVC | sweep | 5.9 | 4.0 | 0.69 | 17.1 | 15.5 | 0.91 | 1 |

styx's atan2 costs about what the C library's does: 0.55 to 1.24 times its time, and never more than 6.1 ns a call apart. Where calls can overlap it is as fast or faster (clang turns its branches into selects, so random order costs it nothing extra; MSVC keeps them as branches, so it pays for mispredictions as the C library does). One call alone is 3% (random) to 24% (sorted) slower than clang's C library, and 6 to 9% faster than MSVC's. The two C libraries are different code, so the std columns differ between the builds too.

For the debug mesh this is noise: a sharp corner takes one atan2 per triangle within 30 degrees round it, a few per corner, next to the support function's sampling.
