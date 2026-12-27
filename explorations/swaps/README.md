# Swaps

What does it cost to take a part of a world out of memory and put another in? This measures the
library's own code (`storing.h`, `grid.h`), and is where the numbers in src/physics/README.md come from.

```
python build.py explore swaps
python build.py explore swaps grid
```

The parts are `hand`, `grid` and `origin`; without a name all run, in about 45 seconds.

The world is columns 3 m apart, each a tile of ground with a stack of four boxes on it. All of it
sleeps, unless a table says otherwise. One thread of a Ryzen 9 9950X3D, clang at v4, 2026-12-27. Other
programs were running.

## By hand

A third of the world is found, saved to bytes and removed, and then loaded again, 500 bodies per
step.

| Bodies | Taken out | Find | Save | Remove | Check | Load | Slowest load of 500 |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 10,125 | 3,375 | 0.06 | 2.0 | 0.43 | 0.90 | 6.1 | 1.8 |
| 99,405 | 33,135 | 0.78 | 20.3 | 4.7 | 8.3 | 71.3 | 7.2 |

Legend: ms, lower is better. The median of 9 times, and for the last column the slowest call in all
of them. A body takes 372 bytes, with its contacts.

Loading is the dear part, since the contacts are found again. MSVC's build takes 15 ms to save the
33,135 bodies and 68 ms to load them.

## The grid

A focus goes 290 m at 20 m/s over 52,500 bodies. It is 50 m from the centre of the middle cell to the
edge of the cells round it, less half a cell. At most 500 bodies are handled per step.

| N | Side (m) | Bodies in memory | Steps per swap, most | Mean call (ms) | Slowest call (ms) | Closest edge (m) | Places read |
|---:|---:|---:|---:|---:|---:|---:|---:|
| 3 | 50 | 12,545 | 25 | 0.065 | 1.5 | 36.7 | 70 |
| 5 | 25 | 8,806 | 11 | 0.064 | 1.1 | 44.2 | 264 |
| 9 | 12.5 | 7,217 | 5 | 0.058 | 0.9 | 47.3 | 874 |
| 17 | 6.25 | 6,339 | 2 | 0.068 | 0.7 | 48.7 | 3,220 |

Legend: a call is one `move_grid`. Lower is better, but for the closest edge, which is the shortest
way there was from the focus to the edge of what is loaded.

More and smaller cells keep less in memory and swap in fewer steps, at the same mean cost. The price
is more places to read, which is the caller's time and not counted here.

## Moving the origin

| Bodies | | `move_origin` | The step after it | A step without it |
|---:|---|---:|---:|---:|
| 6,480 | asleep | 0.13 | 0.001 | 0.000 |
| 6,480 | awake | 0.24 | 6.5 | 6.5 |
| 12,500 | asleep | 0.24 | 0.001 | 0.001 |
| 12,500 | awake | 0.54 | 14.1 | 14.0 |
| 100,820 | asleep | 6.1 | 0.012 | 0.002 |

Legend: ms, the median of 25, lower is better.

The grid does this once each time that its middle changes, so the slowest calls above have it in
them.
