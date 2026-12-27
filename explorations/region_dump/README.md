# Region dumps: restore against rebuild, and the mapped restore

Step 5 of the fixed-address plan. The question: does a region dump bring a scene back exactly in
a new process, and how does restoring it compare with building it again? And is mapping the
dump file straight to the region's address (pages loaded only when touched) worth moving into
the library?

## What it does

The program builds a scene in a region at 27 TiB: hulls from random points in a ball, shapes on
a cubic lattice (spheres, boxes, capsules and hulls, about 1 across with spacing 1, so lattice
neighbours often touch), a hash map from shape ids to shapes, and the pairs of lattice
neighbours as ids. The scene object is the region's root, and everything it points at is in the
region. It runs a contact query on every pair, looking each id up in the map, and keeps a hash
of every result (status, distance and normal, bit for bit) in the scene.

It then writes the region two ways. The dump is `region::dump`: a header, the region's head and
each arena's used bytes. The image is for mapping: a 64 KiB block with the same header, then the
region's bytes at their offsets from its base, with the unused space left as holes (a sparse
file on Windows).

It starts itself twice. The restore child reads the dump with `region::restore`; the map child
maps the image at the address (Windows: a placeholder reservation from VirtualAlloc2 replaced by
a copy-on-write view from MapViewOfFile3; Linux: mmap with MAP_PRIVATE and MAP_FIXED_NOREPLACE),
checks the head with the same check the restore uses and clears the tracker links. Each child
runs the queries twice, compares both hashes with the one in the scene, and tries to grow an
arena past what was committed when the region was dumped.

```
python build.py explore region-dump
python build.py explore region-dump -Dcompiler=msvc
python tools/linux/linux.py explore -Dnames=region-dump
```

`region-dump small` runs the small scene only.

## Results

Ryzen 9 9950X3D, Windows 11 (pinned to CPUs 16-31) and Linux 6.6 under WSL2 in Docker, clang
release builds, 2026-12-21. The small scene has 1,000 shapes and 64 hulls of 64 points (2,889
pairs); the large one 64,000 shapes and 4,096 hulls of 256 points (190,359 pairs). The files were
just written, so they are read from the OS's file cache, not the disk.

Every restore and every mapping, on both systems and with both compilers, gave results identical
to the first run's, bit for bit, in both query passes.

Times in ms, lower is better: on Windows the middle of three runs, on Linux the mean of two. Build is making the hulls, shapes, map and
pairs; load is reading or mapping the file until the scene can be used; first and warm are the
two query passes after the load (the first pays for touching the pages).

| scene, system | build | dump | restore: load | restore: first queries | map: load | map: first queries | warm queries |
|---|---|---|---|---|---|---|---|
| small, Windows | 0.8 | 0.7 | 0.24 | 0.8 | 0.9 | 2.0 | 0.8 |
| small, Linux | 0.8 | 0.3 | 0.14 | 0.8 | 0.04 | 0.8 | 0.8 |
| large, Windows | 128 | 17 | 9.7 | 75 | 1.2 | 153 | 72-77 |
| large, Linux | 121 | 14 | 8.4 | 68 | 0.04 | 70 | 68 |

The large dump is 44.7 MiB, the region's used bytes only. The image is 1.5 GiB long, the sum of
the arenas' caps, but only its written parts take disk space.

### Restore against rebuild

Restoring the large scene takes 8 to 10 ms against 120 to 130 ms to build it, 13 to 15 times
faster, and almost all of the build is making hulls; a scene with costlier setup (convex
decomposition, a settled simulation) gains more. The restored queries run as fast as the
original ones from the first pass. The small scene builds in under a millisecond, so there is
nothing to gain there.

### The mapped restore

On Linux the mapping costs almost nothing: 0.04 ms to map, and the first query pass only 1 to
3 ms slower than a warm one, since the pages come from the file cache in large batches. Mapped,
the large scene is ready about 6 ms sooner than restored.

On Windows the mapping itself is fast (1.2 ms), but the first query pass takes twice as long,
about 78 ms more than a warm one: each page of a copy-on-write view is faulted in on its own,
about 11,000 faults for 45 MiB. In total the mapped restore is about 70 ms slower than reading
the dump.

Mapping also changes what the arenas can do. On Windows, committing pages inside a file view
fails, so an arena whose dumped committed end is reached can't grow: the map child's push past
it is refused, while the restored region grows normally (its map grew from 64,000 to 264,000
entries). On Linux the mapped arenas grow, since committing is a protection change there.

So the mapped restore doesn't pay clearly enough to move into the library: on Windows it is
slower and can't grow, and on Linux it saves a few milliseconds on a 45 MiB scene. It would be
worth another look for dumps much larger than memory, or kept on disk and opened often, where
loading only the touched pages matters more than the time to read; prefetching the view
(PrefetchVirtualMemory on Windows) would be the first thing to try. The plan's step 6 keeps
the library to dump and restore.
