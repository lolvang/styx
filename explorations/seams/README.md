# Seams

A body sliding over ground made of several static bodies catches where two pieces meet. This
looks at why, and at a pass over a body's contacts that stops it.

The library has the pass since, as `physics::drop_covered_contacts` (`src/physics/seams.h`). It
differs in a few ways. A box's nearest point comes from a formula instead of GJK, which takes the
worst case below from 76 to 28 us. An edge higher than the limit is told by looking a little further
in on its piece, so 6 mm already stops a body, not only 10. When more than two contacts cover each
other in a ring, one is kept. Sleeping bodies aren't asked about again.

```
python build.py explore seams
python build.py explore seams slide real
```

The scenes are `slide`, `uneven`, `real`, `piles`, `hills` and `cost`; without a name all run, in
about a minute.

## Why it happens

A contact is found for two bodies at a time, and before they touch. As a box on piece 1 comes near
piece 2, the nearest parts of the box and piece 2 are two edges, and the normal between them is
diagonal. The solver pushes along it, which brakes the box and lifts it. Piece 1 hides that edge,
but the contact with piece 2 can't know. Both manifolds and both solvers do it.

## The pass

It runs after `find_contacts` and before the solver, and looks at all contacts of one moving body
together. Say the body touches pieces P and Q. A point of its contact with P is hidden by Q when:

1. it lies within 15 mm of Q, and no more than 5 mm above Q's surface;
2. a step of 1 cm along the contact's normal, from Q's surface, ends closer to Q than 1 cm: Q
   and not P is the nearest surface in that direction;
3. P doesn't rise above Q there, as a wall on a floor does.

A contact whose points are all hidden is taken out. Several pieces may share the points between
them, as where three tiles meet. All contacts are marked before any is taken out, so the order
doesn't matter. When two contacts hide each other, as when a ball is right over a seam, one stays,
with the normal between theirs.

The idea is Bepu's for the triangles of one mesh, where a contact is dropped when it leans into the
space above a neighbouring triangle. The tests here are between whole convex shapes, with point
queries, so they need no faces, no neighbours known in advance and no corners in common.

What the first tries missed, and what it took:

- **Small angles.** With a tolerance of 6 degrees, balls and capsules still lost up to 30 %: at 8 m/s
  a tilt of a few degrees is enough. The tests are now scaled by the angle.
- **Gaps.** The points of a contact lie up to 5 mm in from a piece's edge, so 5 mm of reach failed
  at a gap of 2 mm. The reach and the height above Q are now separate limits.
- **Three tiles.** At a corner where a long edge meets two short ones, no single piece hides all
  points.
- **Points down the side.** Some lie a few mm below the surface, so the tests start from Q's surface
  and not from the point.

## Results

Share of the speed lost at the slowest moment, %, and lift, mm, both lower is better; the worst of
0.5, 1, 2, 4 and 8 m/s, without friction, with the soft step. On one piece of ground every body
loses 0 and lifts 0.

| ground | body | lost, off | lift, off | lost, on | lift, on |
|---|---|---:|---:|---:|---:|
| row | box | 86 | 56 | 0 | 0 |
| row | rounded box | 57 | 274 | 0 | 0 |
| row | ball | 30 | 116 | 0 | 0 |
| row | capsule | 20 | 99 | 0 | 0 |
| row | hull | 90 | 51 | 0 | 0 |
| gaps of 2 mm | box | 79 | 54 | 0 | 0 |
| gaps of 2 mm | ball | 31 | 110 | 0 | 0 |
| tops 1 mm off | box | 75 | 56 | 0.2 | 1.4 |
| tops 1 mm off | ball | 31 | 127 | 3.0 | 72 |
| uneven bricks | box | 90 | 480 | 0 | 0 |
| uneven bricks | capsule | 49 | 161 | 1.2 | 4.6 |
| uneven bricks | hull | 88 | 367 | 0 | 0 |

AVBD is much the same. Tops 1 mm off are real bumps of up to 2 mm. A hard ball does hop on those at
8 m/s, so that row isn't expected to reach 0.

**Real edges still work.** Steps of 10 mm and up, a wall, a box leaning against the foot of a wall, a
valley of 60 degrees and a ledge give the same result with the pass as without. Steps of 5 mm and
less are now slid over. A box sliding onto a ramp of 10 degrees now climbs it, where the seam at
the foot sent it back before. A ridge of 20 degrees no longer catches the box under the soft step.

**Hills** of 1 m slabs, up to 9 degrees from one to the next, without friction: the bodies lose 7 to
16 % of their energy over 17 m, against 25 to 92 % before. Some loss is right, as a hard box does hit
the corners in the troughs.

**Piles** on 0.7 m tiles (a pyramid of 12 rows, a stack of 10, a brick wall, a pit) stand as high
and as still as without the pass. The soft step's brick wall falls over with and without it.

**Moving bodies as hiders** changes nothing in these piles and asks up to 75 times as many
questions, so only static pieces hide.

## Cost

us per step, lower is better; 200 boxes in stacks of two on 1 m tiles, clang at v4.

| boxes | find_contacts | the pass | soft step |
|---|---:|---:|---:|
| straight, over seams | 139 | 76 | 266 |
| turned | 108 | 37 | 290 |

That is the worst case, with every lower box over a seam. The search for pairs is in none of the
columns. The pass first cost 173 and 82: it ran GJK twice per question, and asked it of pieces far
from the point. Now the height and the piece's box are looked at before any GJK, with the same
results. What is left is three GJK queries per point against a piece; closed formulas for boxes, and
not asking again while a body rests, are the next things to try. A body that touches only one
static piece costs next to nothing.

## Open

- A contact that is taken out loses its impulses. When it comes back as a true one it starts cold.
- In a valley a skewed contact is dropped, not turned to its piece's own face, so a body can sink a
  few mm before the true contact is found.
- Whether the search should not make these contacts in the first place, which would save their
  manifolds too.
