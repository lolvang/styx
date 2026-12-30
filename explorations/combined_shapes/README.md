# Combined shapes

Several convex parts that move as one body: an L, a table, a bowl, or a block of rubble that still
holds together. This is a first step. It settles how the parts are kept and how to find which parts
of two bodies may touch. It doesn't yet simulate them.

```
python build.py explore combined-shapes
python build.py explore combined-shapes check     (or one, two, world, make)
```

## How the parts are kept

A shape is centred on its own centre of mass, and its pose says where that is. A combined shape
keeps that rule at both levels. Each part is an ordinary shape whose pose is in the combined
shape's own frame, and that frame's origin is the centre of mass of all the parts together. The
pose of a combined shape then means the same as the pose of a convex one.

Making one takes the parts in any frame, finds the common centre, mass and inertia, and moves the
parts to that centre. When a body breaks, each piece is a new combined shape with its own centre,
so its position and velocity must follow:

```
arm      = rotate( new centre, rotation )
position = position + arm
velocity = velocity + cross( spin, arm )
```

The checks break a spinning cube of 128 parts in two this way. No part jumps by more than 2e-15 m,
and the momentum and the spin are kept to 5e-16 of their size. The mass, centre and inertia of the
128 parts are the whole cube's, to 2e-16.

## Which parts may touch

Five ways were compared: every part's box in turn, balls or boxes eight at a time in a list, a tree
whose nodes hold eight boxes, and going down both bodies' trees at once. None of them misses a part
that touches; the checks compare each with contact() on every part.

### Boxes in one frame aren't enough

The parts' boxes lie along the axes of their own body. A floor seen from a tilted body is tilted
too, and the box round it in that frame covers everything. Every part is then found although one
touches, and the contacts cost far more than the search.

So a box that is found is also turned into the other shape's own frame and compared with its box
there. This is done at each node on the way down the tree, eight boxes at once. A floor is flat in
its own frame, and only the parts by its surface are left.

One convex shape that just touches a combined one, turned at random. Parts found: fewer is better,
about 1 of them touches. Time: ns for the search and for contact() on what it found, lower is
better.

| Combined | With | Parts found, one frame | Parts found, both | Time, one frame | Time, both | Speedup |
|---|---|---:|---:|---:|---:|---:|
| L, 2 parts | small box | 1.1 | 1.1 | 286 | 298 | 0.96 |
| L, 2 parts | floor | 2.0 | 1.0 | 360 | 261 | 1.4 |
| table, 5 parts | floor | 5.0 | 1.0 | 687 | 265 | 2.6 |
| rubble, 32 parts | small box | 3.3 | 2.8 | 650 | 647 | 1.0 |
| rubble, 32 parts | floor | 32.0 | 1.2 | 5,779 | 428 | 14 |
| rubble, 512 parts | small box | 8.7 | 4.7 | 1,237 | 1,003 | 1.2 |
| rubble, 512 parts | floor | 511 | 1.8 | 78,650 | 571 | 138 |
| bowl, 512 parts | floor | 511 | 23.7 | 55,471 | 3,624 | 15 |

Speedup = time with one frame / time with both, above 1 is faster.

### Two combined shapes

The search first asks which parts of the second body the whole of the first may reach, then looks
for each of them in the first body's tree. Going down both trees at once instead was tried
with boxes in one frame. Past 8 parts it is slower than the first way in both frames, always.

Two of the same, touching, and moved 10 cm apart, for bodies about 2 m across. Times are ns, lower
is better. The last column is contact() on the pairs that the search in both frames found.

| Combined | Where | Every pair of boxes | Tree, one frame | Tree, both | Contacts |
|---|---|---:|---:|---:|---:|
| L, 2 parts | touching | 23 | 59 | 84 | 284 |
| table, 5 parts | touching | 69 | 72 | 90 | 280 |
| rubble, 32 parts | touching | 1,141 | 298 | 210 | 875 |
| rubble, 128 parts | touching | 9,806 | 791 | 321 | 1,086 |
| rubble, 512 parts | touching | 146,734 | 2,064 | 371 | 1,281 |
| rubble, 512 parts | 10 cm apart | 122,496 | 1,143 | 53 | 7 |
| bowl, 32 parts | touching | 991 | 427 | 527 | 1,498 |
| bowl, 512 parts | touching | 116,252 | 6,127 | 5,035 | 5,507 |

For rubble the number of parts hardly matters: 512 cost 1.8 times what 32 do. Bowls are the hard
case, as one often lies inside the other's box, near many of its tiles. For the smallest shapes the
tree costs 20 to 60 ns more than trying every pair, against 300 ns for the contacts.

### List or tree

Up to eight parts a tree is a single node, which is the same as a list. At 32 they are about as
fast, and past that the tree wins. So the tree alone will do. Balls are quick to compare but leave
as many parts as the boxes do, and can't tell a floor from a ball.

## The box in the world

Turning the one box of all the parts takes 5 ns, and asking every part 19 ns each. The turned box
is exact for a cube of rubble, but 1.3 times as large as it need be for the L (at most 1.9) and
about 2.8 times for the bowls (at most 4.3), by volume. Turning the root's eight boxes takes 10 to
34 ns and makes it exact for the L; for the bowls it is still 2.1 to 2.8 times. How much that costs
the broad phase isn't measured.

## Making one

Breaking makes new ones in the middle of a game. ns, lower is better, for parts whose hulls are
made already; and the bytes that are kept.

| Combined | Mass | Boxes, list and tree | Bytes, parts | Bytes, tree |
|---|---:|---:|---:|---:|
| L, 2 parts | 56 | 44 | 256 | 224 |
| rubble, 32 parts | 631 | 1,569 | 4,096 | 1,120 |
| rubble, 128 parts | 2,481 | 7,669 | 16,384 | 5,600 |
| rubble, 512 parts | 9,981 | 33,719 | 65,536 | 16,352 |

About 85 ns a part in all, where breaking a box into hulls takes about 4 µs a piece
([hull_cut](../hull_cut/README.md)). The tree is one array without pointers, so it can be copied and saved as it is.

## Measured how

The numbers are clang's at v4, pinned to one die of a desktop CPU. MSVC at v4, v3 and v1 gives the
same picture: its search in both frames takes up to 1.8 times as long, and the choice of tree and
frames is the same. The shapes come in from a random direction with a random turn and stop where
they first touch, so about one part touches. A body that lies flat has more, which this doesn't
show.

## What it says

- Keep the parts as shapes in the body's own frame, with a tree of eight-box nodes in one array.
- Compare in both frames. That matters far more than the choice between list and tree.
- Where bodies touch, the contacts that are left cost more than the search. It is about even for
  two bowls of 512.

The library now has this as [`combined.h`](../../src/geometric/README.md#combined-shapes), and
physics has bodies of such parts. The scene `furniture` in [`scenes`](../scenes/README.md) shows
them. Not tried yet: contacts for the body as a whole.
