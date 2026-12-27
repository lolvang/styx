# Exploration: the support scan on vec3s

The bundled hull finds the manifold's face with the library's SIMD scan, `batch::furthest_along`, over its normals in separate x, y and z arrays. The polygon hull finds it with a scalar loop over vec3 normals. In the hull matrix the bundled hull's manifold was about 370 ns faster on a 968-face hull. This asks how much of that is the layout and how much the loop: a SIMD scan over one array of vec3 has its points in register-shaped pieces from the start, but takes 32 bytes a point against 24.

## Files

- `main.cpp`: the four scans, the check and the timing.

## Running

```sh
python build.py explore support-scan
python build.py explore support-scan small
```

```bat
python build.py explore support-scan -Dcompiler=msvc
```

It builds v1, v2, avx, v3 and v4, each for its oldest CPU.

## What it compares

Every scan returns the index of the point furthest along a direction, the lowest among equals, from the same formula, ( x dx + y dy ) + z dz with separate multiplies and additions, so all must agree bit for bit. A vec3 is [ x y z 0 ] in 32 bytes. "Products first" multiplies each vec3 whole by [ dx dy dz 0 ]; its unused lane adds 0 to z dz, which changes no comparison.

```
loop       the polygon hull's face search: one vec3 at a time, scalar
soa        the library's batch::furthest_along on x, y and z arrays (2 chains of index lanes)
aos        the same chains on the vec3s, 4 points (sse: 2) transposed by lanes::load_aos
           (avx: 4 unpacks, 3 lane swaps)
hadd       avx: products first, two hadds and two lane swaps per 4 points
hblend     avx: as hadd, then one lane swap and one blend
ublend     avx: as hblend with unpacks and an add for each hadd
halves     avx: 16-byte halves loaded into place ([ x0 y0 x2 y2 ] straight from memory), 3 unpacks
bcast      avx: as halves, each half broadcast from memory and two of them blended, 3 unpacks
soa512     v4: the arrays, 8 doubles a register
aos512     v4: 8 points, two a register, transposed by 4 permutex2var and 3 block shuffles
blend512   v4: products first, 4 permutex2var, one block shuffle and one blend per 8 points
gather512  v4: x, y and z of 8 points by 3 gathers
-b         blocks: no index lanes; each block of 128 points keeps only its largest value (one
           max per register instead of a compare, two selects and an add), and the first
           block with the overall largest is searched again for its index
```

The points are random unit vectors, the normals of a round hull. Each call's direction is chosen by the last call's answer, so the calls wait on each other as a support query's do. The time is the fastest of 15 passes, warm in cache.

## Results

2026-12-18, clang, the owner's Zen 5 machine, pinned to the second CCD, each level built for its oldest CPU. Every scan gave the loop's answer on every check: sizes 1 to 300 with 64 directions each, and 600 points that repeat every 13. v2 is within a few percent of v1 and v3 of avx, so they are left out.

ns per call, lower is better. avx:

| points | loop | soa | soa-b | aos | aos-b | hadd | hblend | ublend | halves | ublend-b |
|---|---|---|---|---|---|---|---|---|---|---|
| 8 | 7.9 | 11.1 | 9.1 | 11.2 | 9.7 | 12.9 | 12.8 | 12.7 | 11.1 | 11.4 |
| 32 | 20.2 | 13.9 | 11.9 | 14.8 | 16.1 | 18.0 | 18.0 | 17.9 | 14.5 | 19.3 |
| 128 | 68.7 | 25.0 | 24.8 | 35.4 | 48.0 | 39.5 | 38.8 | 38.7 | 35.7 | 51.4 |
| 1024 | 519.0 | 132.3 | 124.6 | 228.1 | 235.5 | 239.3 | 236.0 | 235.9 | 234.6 | 274.1 |
| 4096 | 2071.7 | 499.6 | 439.4 | 918.2 | 843.4 | 912.1 | 905.5 | 907.6 | 904.6 | 984.0 |
| 16384 | 8274.1 | 1980.6 | 1464.6 | 3617.4 | 3132.0 | 3609.0 | 3582.9 | 3606.3 | 3581.6 | 3719.3 |

v4 (the avx scans there are within a few percent of the table above):

| points | soa | soa-b | aos | soa512 | soa512-b | aos512 | aos512-b | blend512 | gather512 |
|---|---|---|---|---|---|---|---|---|---|
| 8 | 11.1 | 9.0 | 11.1 | 12.6 | 9.4 | 12.8 | 11.1 | 16.6 | 13.8 |
| 32 | 13.9 | 12.2 | 15.4 | 14.8 | 11.4 | 15.4 | 18.1 | 19.4 | 30.9 |
| 128 | 24.5 | 25.7 | 39.2 | 23.7 | 19.9 | 33.4 | 38.9 | 39.5 | 92.5 |
| 1024 | 125.9 | 108.6 | 235.7 | 76.8 | 79.0 | 150.6 | 172.0 | 154.1 | 634.1 |
| 4096 | 477.4 | 415.2 | 935.4 | 416.2 | 424.6 | 576.9 | 690.7 | 578.4 | 2609.1 |
| 16384 | 1859.9 | 1437.3 | 3687.1 | 1428.1 | 1480.4 | 2216.5 | 2544.0 | 2192.5 | 10314.4 |

v1:

| points | loop | soa | soa-b | aos | aos-b |
|---|---|---|---|---|---|
| 8 | 7.6 | 12.5 | 8.9 | 10.8 | 9.5 |
| 32 | 20.1 | 21.0 | 14.6 | 19.8 | 18.3 |
| 128 | 72.8 | 53.1 | 48.1 | 57.8 | 64.9 |
| 1024 | 588.0 | 371.1 | 209.1 | 423.5 | 317.3 |
| 16384 | 9285.2 | 5525.4 | 2546.8 | 6399.6 | 4082.1 |

Added afterwards, v3 only: bcast took 225.3 ns at 1,024 points and 3528.7 at 16,384, against 227.0 and 3644.1 for aos in the same run, so 1 to 3% faster, still with the others.

## What it shows

Most of the polygon hull's loss is the loop, not the layout. At 1,024 points the loop takes 519 ns at avx, a SIMD scan on vec3s 228 and the library's on arrays 132.

At avx and v3 every vec3 strategy ends up at the same speed, about 0.22 ns a point from 512 points: the transpose, hadd, the blends, the halves loaded into place and the halves broadcast and blended are within 3% of each other. Fewer shuffles don't help, so the shuffles alone aren't the limit; what all of them share is about 16 floating-point operations per 4 points (multiplies, adds, shuffles, and the index lanes' compare, two selects and add) against the arrays' 9, and Zen 5 runs about 4 a cycle. The plain transpose the library already has (lanes::load_aos) is as good as any, and the vec3 scan stays about 1.75 times the arrays' time.

AVX-512 narrows it. Two points a register, transposed by permutex2var (aos512), take 151 ns at 1,024 points, 1.2 times the library's scan of today (126) and below the vec3 scan at avx (236); products first with a blend is the same. Gathers are 4 to 5 times slower than anything else. But the arrays gain as much from 8 doubles a register (soa512: 77 ns), so against the same width the vec3 scan stays about twice the arrays' time.

Dropping the index lanes (the -b scans) pays where the per-point work is small. On the arrays it is 5 to 26% faster at avx from 1,024 points and up to 1.8 times faster at v1 (209 against 371 ns at 1,024), and it wins at every level below 32 points (9 against 11 ns at 8). On vec3s it only gains on large inputs (13% at 16,384), and at v4 the 8-wide scans gain nothing from it.

Below 32 points every SIMD scan is within a few ns of the others, and at 8 points the scalar loop is fastest (8 ns against 9 to 11).

No way of loading packs the values tighter. A load puts memory into lanes in order, so a vec3's unused fourth double always lands in a lane; only a gather can skip it, and gathers are the slowest here. Masked and expanding loads also read memory in order. So the fourth double is dropped by an operation after the load, and every such operation (shuffle, insert, blend) costs a floating-point slot. The transposes here are about as short as they can be: 4 registers of points must become 3 registers each holding a value from all 4, which takes 7 two-register shuffles at avx, and 7 per 8 points with AVX-512's two-register permutes.

### For the library

A furthest_along on an array of vec3 is worth adding, since the library's own values are vec3s: the plain transpose at sse and avx, the permutex2var transpose at v4, about 1.75 times the arrays' time at the same width (1.2 times today's library scan at v4), and 2 to 4 times faster than a loop from 64 points.

The arrays' scan itself has room: 8 doubles a register at v4 (1.6 to 1.7 times faster from 256 points), and blocks without index lanes at v1 and v2 (up to 1.8 times) and for large inputs at avx.

## In the library

The vec3 scan is now batch::furthest_along on an array of vec3, with the same formula and answer as the arrays' overload. Below a level's threshold it takes the arrays' max-then-search (the largest, then the first block of 4 that reaches it), above it the chains with index lanes on the load_aos transpose, 8 points a register at v4. The lean and polygon hulls' manifold face searches use it in place of their loops.

The threshold came from running this exploration with "lib", which times the loop, the arrays' scan and the library's vec3 scan with each half forced, from 2 points. On vec3s the search stays ahead of the chains up to about 64 points at avx and v4, and at v1 at every size (383 against 452 ns at 1,024 points), so the chains start at 64 points at avx, v3 and v4 and never at v1 and v2.

ns per call, lower is better, 2026-12-18 pinned as above; "lib" is the library's vec3 scan as chosen:

| points | v1 loop | v1 lib | avx loop | avx lib | v4 loop | v4 lib |
|---|---|---|---|---|---|---|
| 2 | 4.8 | 5.7 | 4.9 | 6.0 | 4.7 | 5.3 |
| 4 | 5.8 | 3.8 | 6.0 | 4.0 | 5.7 | 3.5 |
| 8 | 7.5 | 5.6 | 8.0 | 5.2 | 7.6 | 4.9 |
| 32 | 20.5 | 14.2 | 19.9 | 10.7 | 18.8 | 10.6 |
| 128 | 69.6 | 56.9 | 68.3 | 34.3 | 64.4 | 28.9 |
| 1024 | 513.8 | 383.0 | 519.1 | 221.1 | 528.2 | 144.9 |
| 16384 | 8752.5 | 6048.6 | 8372.8 | 3489.3 | 8405.5 | 2208.0 |

It beats the loop from 4 points at every level and loses about 1 ns at 2. In the same runs the arrays' scan took 11 to 15 ns from 8 to 24 points, more than the vec3 search, because its chains start at 8: under these warm, dependent calls the search would be faster there too.

## The plane query

The polygon and bundled hulls store the same planes two ways, so the operation that could still separate them is a scan over the planes rather than the normals alone: of m planes, the one a point lies furthest above, the largest ( ( nx px + ny py ) + nz pz ) - o and the lowest index among equals. Nothing in the library runs it at query time yet, but sphere or capsule against a hull, point inside, distance to a hull and SAT face queries would. Run with "planes", this times it for three layouts of the planes:

```
soa      four arrays nx, ny, nz and o, as the bundled hull keeps them
aos      vec3 normals and an offsets array, as the polygon hull keeps them
pk       packed: [ nx ny nz o ] in one 32-byte value, the vec3's unused lane holding the offset;
         avx 4 unpacks and 4 lane swaps per 4 planes, sse 4 unpacks per 2
-s, -c   with the library's search (largest, then the first block reaching it) or its chains
512      v4, 8 planes a register (packed: 4 permutex2var and 4 block shuffles per 8)
```

The planes are a round hull's (unit normals, offsets 1 to 1.05), the points random in a ball of radius 2, each call's point chosen by the last call's answer. Every variant gave the loop's answer at every level, on 1 to 300 planes and on 600 planes repeating every 13.

ns per call, lower is better, 2026-12-18 pinned as above; each layout at its faster of search and chains for the size:

| planes | avx loop | avx soa | avx aos | avx pk | v4 soa512 | v4 aos512 | v4 pk512 | v1 soa | v1 aos | v1 pk |
|---|---|---|---|---|---|---|---|---|---|---|
| 8 | 9.1 | 4.9 | 5.9 | 5.9 | 4.8* | 5.8* | 5.5* | 6.2 | 6.6 | 6.7 |
| 32 | 23.3 | 9.8 | 12.2 | 12.6 | 11.4* | 12.2* | 12.5* | 13.7 | 16.6 | 17.6 |
| 128 | 83.3 | 28.7 | 37.7 | 38.1 | 24.5 | 30.7 | 35.9 | 50.9 | 67.9 | 72.9 |
| 1024 | 650.8 | 157.0 | 241.8 | 249.9 | 83.8 | 156.8 | 168.0 | 312.6 | 457.7 | 506.2 |
| 16384 | 10382.5 | 2398.9 | 3836.2 | 3944.9 | 2004.3 | 2487.2 | 2506.9 | 4726.0 | 6905.8 | 7746.0 |

\* at v4 below 48 planes the 4-wide search is faster than the 8-wide chains, so these are the 4-wide search's times.

Packing the offset into the unused lane gains nothing: the packed planes are as fast as the vec3 normals with a separate offsets array, 2 to 10% slower. As with furthest_along, what costs is the transpose's shuffles, not the bytes: the packed transpose needs a fourth lane swap to bring out the offsets, which costs as much as loading them from their own array.

The four arrays stay ahead by about as much as on furthest_along: from 128 planes the vec3 layouts take 1.3 to 1.6 times the arrays' time at avx and 1.5 at v1, and at v4 with 8 a register about 1.9 times (84 against 157 ns at 1,024 planes). On few planes (8 to 32) the gap is 1.1 to 1.25 times, a nanosecond or two.

So the plane query tilts the same way as the face search, toward the arrays, and storing the offset in the vec3's spare lane doesn't change that. The polygon hull's case rests on its simpler per-face reads, not on scans.

A side note for the library's arrays scan: here too its search beats its chains up to about 64 planes at avx and v4 (14.7 against 19.4 ns at 64), as on the support scan, while furthest_along switches to the chains at 8.

## Outcome

On 2026-12-18 the owner chose the arrays: the polygon hull with vec3 normals was dropped and the bundled hull took its name. Above, "polygon hull" is the dropped vec3 layout and "bundled hull" today's polygon hull. batch::furthest_along on vec3s stays in the library for vec3 data, such as the lean hull's normals.
