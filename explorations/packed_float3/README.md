# packed float3 exploration

Whether styx should have a packed 12-byte `float3` beside `vec3f`, whose 16 bytes hold 12 of data. `vec3f` is an SSE register, 16 bytes aligned to 16 with the fourth lane unused, so an array of it is a quarter padding: charon's vertex buffers, `make_debug_mesh`'s positions and normals, any large point set. A packed type saves those bytes and pays a conversion at every load and store instead.

`main.cpp` measures both sides. First the debug mesh: its bytes, the time to build it, to copy it as it is (what charon does into a GPU buffer) and to convert it to packed arrays. Then three loops over arrays of points, at sizes that fit in L1 (1,024 points), in L2 (32,768) and only in main memory (8 M, 128 MB padded):

```
transform   out[i] = rotate( in[i], q ) + t        a real kernel: read, compute, write
sum         four running sums of in[i]             read only, as fast as the loads go
copy        out[i] = in[i] through a register      read and write, nothing else
```

Each runs with the points as `vec3f` (padded), and as packed `float3` loaded two ways:

```
packed 3    three float loads into a vec3f, three float stores: safe anywhere
packed 16   one unaligned 16-byte load (reading the next point's x, masked off) and one 16-byte
            store (writing into the next point, which the next store overwrites): the array
            needs 4 bytes of slack at its end, so it is no general load
```

## Running

From the repo root:

```sh
python build.py explore packed-float3
python build.py explore packed-float3 -Dcompiler=msvc
```

---

## What it showed

2026-12-19, on the owner's machine, not pinned to a core. Two clang runs agreed within 0.03 ns on every row.

### The debug mesh

ms, the best of 7 runs (lower is better); KB of positions and normals (the indices are 4 bytes a corner either way). Copy = both arrays copied as they are; to packed = both converted to `float3`. clang.

| shape | triangles | vertices | build ms | padded KB | packed KB | copy ms | to packed ms |
|---|---:|---:|---:|---:|---:|---:|---:|
| sphere, 65,536 budget | 32,768 | 16,386 | 4.56 | 512 | 384 | 0.006 | 0.006 |
| rounded box, 0.002 | 2,048 | 1,026 | 0.44 | 32 | 24 | 0.0002 | 0.0003 |

Converting the mesh to packed costs what copying it does, about a thousandth of building it, and saves a quarter of its position and normal bytes. A renderer that wants packed vertices can convert while it uploads, at no cost worth measuring; the mesh needn't change.

---

### The kernels

ns per point, the best of 7 runs (lower is better). Ratio = packed ns / padded ns: below 1 = packed faster.

| size | kernel | clang padded | packed 3 | ratio | packed 16 | ratio | MSVC padded | packed 3 | ratio | packed 16 | ratio |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| L1 | transform | 1.21 | 1.34 | 1.10 | 1.26 | 1.04 | 1.31 | 1.60 | 1.23 | 1.41 | 1.08 |
| L1 | sum | 0.09 | 0.19 | 2.11 | 0.11 | 1.22 | 0.10 | 0.19 | 1.96 | 0.12 | 1.17 |
| L1 | copy | 0.11 | 0.28 | 2.61 | 0.16 | 1.51 | 0.21 | 0.30 | 1.41 | 0.19 | 0.90 |
| L2 | transform | 1.22 | 1.33 | 1.09 | 1.29 | 1.05 | 1.31 | 1.61 | 1.22 | 1.43 | 1.09 |
| L2 | sum | 0.10 | 0.19 | 1.92 | 0.11 | 1.11 | 0.09 | 0.19 | 2.06 | 0.11 | 1.20 |
| L2 | copy | 0.16 | 0.25 | 1.56 | 0.28 | 1.72 | 0.19 | 0.29 | 1.49 | 0.29 | 1.48 |
| memory | transform | 1.23 | 1.34 | 1.09 | 1.28 | 1.04 | 1.33 | 1.63 | 1.22 | 1.43 | 1.07 |
| memory | sum | 0.28 | 0.22 | 0.77 | 0.21 | 0.75 | 0.28 | 0.22 | 0.76 | 0.21 | 0.75 |
| memory | copy | 0.79 | 0.58 | 0.74 | 0.58 | 0.73 | 0.79 | 0.60 | 0.76 | 0.58 | 0.73 |

Packed wins only where memory sets the pace: streaming through 128 MB, sum and copy take 0.73 to 0.77 of the time, the quarter fewer bytes. Wherever the data is in cache it loses: the safe load (packed 3) doubles the time of the bare loops and costs a real kernel 9-10% with clang and 22-23% with MSVC; the over-reading load (packed 16) costs 4-9% on the transform and 11-22% on the sum. And a real kernel is compute-bound even out of memory: the transform costs the same at every size, so packing its data only slows it.

---

## Conclusion

Not worth adding to styx now. vec3f stays the type for computing, and styx's own arrays of it (hull points, meshes) are small enough to sit in cache or are read once and dominated by the work done with them, so packing them would cost time, not save it. The one clear gain, a quarter of the bytes in a GPU buffer or a file, is a storage concern that the program writing the buffer can meet with a conversion that costs as much as the copy it already makes; charon can do that if its uploads ever matter.

Packed floats are a storage form, then, not a type to compute with: the place for them is a compact file, such as a binary version of the scene file for large objects and scenes, with float3 in the file and vec3f in memory, converted on reading and writing at the cost of a copy. The other case that would change this is a styx loop that streams large arrays of points through memory with little work per point (a broad phase over 100,000s of bodies, say), where the 25% would show.

One thing seen on the way: `vec3f`'s own copy assignment (for its alignment check) makes it not trivially copyable to the compiler, so clang warns on `memcpy` into an array of it unless the pointer is cast to `void *`.
