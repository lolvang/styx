# Exploration: cutting a convex hull by planes

To break a body in the middle of a game, its hull has to be split into smaller hulls within a frame. A convex hull cut by a plane gives two convex hulls, so planes are all it takes: one plane for a clean break, or a handful round each piece to shatter something or carve a part out of it. The question here is whether cutting the hull's faces directly is worth its own code, or whether each piece can just be built again from its corner points with `make_hull_data`.

The direct cut takes a little over half the time of a rebuild for one plane, gives pieces that fit together exactly, and never failed. It also knows which faces are new, which a renderer needs to draw the inside of the stone differently from the outside.

## Files

`main.cpp` checks and times the cut, which is now in the library: `split_hull`, `clip_hull` and `clip_hull_cells` in `src/geometric/hull_cut.h`. It calls their steps in `helpers/hull_cut_helpers.inl`, to time each and to try other widths of the plane.

## Running

```
python build.py explore hull-cut check
```

```
python build.py explore hull-cut storm
```

```
python build.py explore hull-cut time
```

```
python build.py explore hull-cut shapes
```

The last one times the cuts of other shapes than hulls (`src/geometric/shape_cut.h`); its results are in the geometric layer's README.

## How the cut works

The hull is only read, never changed, since other bodies may use it. The work has three steps, so that several planes in a row cost only the middle one each:

```cpp
cut_faces  whole = hull_open( hull, scratch );
cut_faces  some  = hull_cut_faces( whole, plane, on, made, scratch ); // what is below the plane
hull_piece piece = hull_close( some, face_sources, out, scratch );
```

Opening lists the corners of each whole face, with the pieces of split faces put together again. Cutting walks those lists: each face is kept, dropped or shortened, and the edges left open along the plane are chained into the new face. Closing makes the finished hull with the library's own last steps: its mass, the split of big faces, the neighbours and the start table.

Corners closer to the plane than `on` count as lying on it and stay where they are. Without that, a plane that passes just beside a corner leaves an edge so short that rounding decides its direction.

A plane that only grazes the hull can cut off so little that no proper new face comes out. The cut is then left out: one side is the whole hull and the other is nothing. It happened in up to 3 of 3,000 cuts by planes nearly in one of the faces, and in none of the ordinary ones.

## The pieces

Each row is 3,000 cuts of boxes, prisms, balls and rocks about 2 across, at `on` = 1e-6, which the library uses, times the hull's mean width. All numbers are the worst of the row in the hulls' own units, lower is better. *Volume* is the two pieces' volume against the hull's, relative. *Bulge* is how far a corner stands outside a face. *Overlap* is the distance or depth between the two pieces put back where they came from. The last column is the volume again with both pieces built by `make_hull_data`, which leaves out corners within its tolerance of 1e-3.

| Plane | Volume | Bulge | Overlap | Volume, rebuilt |
|---|---|---|---|---|
| anywhere | 2e-15 | 1e-13 | 8e-15 | 2e-4 |
| through a corner | 2e-15 | 8e-14 | 8e-15 | 1e-4 |
| along an edge | 2e-15 | 8e-14 | 1e-14 | 5e-4 |
| just inside a face, by 1e-12 to 0.1 | 2e-15 | 4e-12 | 2e-13 | 6e-4 |
| turned 1e-12 to 0.1 from a face | 3e-6 | 9e-7 | 8e-6 | 2e-4 |

Every piece was a closed hull, and the support climb found the furthest corner every time.

### How wide `on` should be

At 1e-12 some slivers come out so thin that the climb stops at the wrong corner, up to 1.4 short on a hull 2 across. At 1e-9 and 1e-6 it never did.

At 1e-3 the pieces bulge, since a corner that far from the plane is still treated as part of a flat face. Cutting pieces again and again then breaks them: within 40 cuts in a row, a cut's two pieces could be off by 75% of the volume. So `on` can't be used to get rid of thin pieces. At 1e-6 the worst bulge after 40 cuts was 1.5e-7 of the piece's size, over 24,000 cuts.

1e-6 of the hull's size is the choice: far enough from rounding, and wider than the fp32 hulls' storage, about 1e-7.

Thin pieces that are valid hulls still come out, as thin as `on`. The library takes the thinnest piece wanted as an option, measured straight in from each new face.

## Time

The time to cut a hull by one plane and make both pieces, in ns on one thread of a Ryzen 9 at the v4 level, lower is better. The first three columns are the direct cut's steps, which add up to *direct*. *Speedup* is rebuild / direct, above 1 = the direct cut is faster.

| Hull | Corners | Open | Cut | Close | Direct | Rebuild | Speedup |
|---|---|---|---|---|---|---|---|
| box | 8 | 69 | 169 | 1,354 | 1,592 | 2,780 | 1.75 |
| prism, 16 sides | 32 | 452 | 685 | 5,482 | 6,619 | 13,326 | 2.01 |
| ball | 24 | 1,646 | 1,747 | 7,834 | 11,227 | 20,182 | 1.80 |
| ball | 64 | 4,780 | 3,740 | 16,682 | 25,202 | 47,144 | 1.87 |
| ball | 200 | 18,435 | 9,565 | 40,938 | 68,939 | 126,555 | 1.84 |
| rock | 23 | 1,630 | 1,692 | 7,864 | 11,186 | 19,514 | 1.74 |

Rebuild uses the same open and cut to find the pieces' points, so the difference is all in the last step. That last step is most of the time in both, and is where more could be won.

### Into many pieces

The hull broken into the cells round 4, 10 or 30 points inside it. Each cell is the hull cut by the planes halfway to the other points, the nearest first, until the next plane is too far away to reach what is left. The time is for the whole hull, all pieces finished, in us on one thread, lower is better.

| Hull | Cells | Cuts per cell | Direct | Rebuild | Speedup |
|---|---|---|---|---|---|
| box | 4 | 2.9 | 7.1 | 11.3 | 1.59 |
| box | 10 | 6.4 | 41 | 59 | 1.42 |
| box | 30 | 10.0 | 216 | 293 | 1.35 |
| rock, 23 corners | 4 | 2.9 | 27 | 41 | 1.54 |
| rock, 23 corners | 10 | 6.4 | 89 | 126 | 1.41 |
| rock, 23 corners | 30 | 10.0 | 346 | 451 | 1.30 |
| ball, 64 corners | 30 | 10.2 | 480 | 610 | 1.27 |

Taking the nearest points first saves little at 10 cells and about 40% of the cutting at 30. The pieces' volumes added up to the hull's to 1e-15 every time.

Each hull broken is independent of the others, and so is each cell, so the work can be spread over threads without changing the result.

## Conclusion

The direct cut is worth having: 1.7 to 2 times as fast as a rebuild for one plane and 1.3 to 1.6 times when shattering, exact where the rebuild moves the surface a little, and it tells new faces from old ones. A box shattered into 10 pieces takes about 40 us.
