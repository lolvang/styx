# Broad phase

Which structure should find the pairs of bodies whose boxes meet, before contacts are computed? The
physics layer compares every pair today, which takes about 2 seconds a step at 100,000 bodies.

```
python build.py explore broadphase
python build.py explore broadphase gas stirred
```

The scenes are `tiles`, `block`, `gas`, `sizes`, `asleep`, `waking`, `stirred`, `flying` and `wear`;
without a name all run, in about four minutes. Brute force makes the list each search is checked
against, for the first 20 steps, or 2 at 100,000 bodies. In `flying` every step is checked, against
the wide tree in which all bodies are searched for each step. All lists match with clang and MSVC.

## The searches

- **One axis** sorts all boxes along x, starting from the last step's order.
- **Grid** has cells of 2 m, found by hash. A box in more than 27 cells goes in a list of its own.
- **Kd-tree** splits space for the fixed bodies. The moving ones are in a wide tree.
- **Wide tree** has eight children per node, compared at once with AVX. The moving bodies' boxes are
  updated each step, and their tree is rebuilt every 32nd.
- **Binary tree, kept** and **wide tree, kept** give each moving body a larger box: 5 cm of margin,
  and room for 2 to 6 steps ahead at its speed. Pairs are kept from step to step, and only bodies
  that left their larger box are searched for again. The binary tree takes such a body out and puts
  it in anew; the wide one adjusts the boxes above it, and is rebuilt in place now and then.

Fixed bodies, which are static or asleep, are in a structure of their own. Two fixed bodies are never
a pair.

## What came out

| about 100,000 bodies | brute force | one axis | grid | kd-tree | wide tree | binary, kept | wide, kept |
|---|---:|---:|---:|---:|---:|---:|---:|
| tiles, stacks at rest | 2,162 | 88.4 | 1,432 | 11.3 | 6.3 | 0.27 | 0.63 |
| block, a dense pile at rest | 2,130 | 411 | 40.5 | 37.4 | 39.8 | 2.7 | 3.1 |
| gas, all flying at up to 17 m/s | 2,215 | 71.3 | 31.7 | 13.6 | 13.8 | 35.0 | 8.7 |
| sizes, 5 cm to 200 m, half moving | 2,593 | 7.6 | 22.8 | 4.6 | 4.6 | 11.3 | 3.5 |
| asleep, 95 % of the stacks | 2,202 | 67.6 | 74.1 | 0.64 | 0.23 | 0.02 | 0.02 |
| waking, 200 of them change each step | 2,228 | 70.2 | 75.8 | 9.7 | 30.1 | 0.30 | 0.15 |
| stirred, the pile thrown about | 2,074 | 269 | 57.2 | 29.7 | 31.0 | 152 | 45.0 |

Legend: ms per step, lower is better. One thread of a Ryzen 9 9950X3D, clang at v4, pinned to a core,
without the first step. Other programs were running, so the times are 10 to 25 % above those of an
idle computer; the same holds for the tables below.

| the wide tree, kept | 400 | 2,000 | 10,000 | 100,000 |
|---|---:|---:|---:|---:|
| tiles | 0.001 | 0.006 | 0.026 | 0.63 |
| gas | 0.017 | 0.096 | 0.59 | 8.7 |

Legend: ms per step by the number of bodies, lower is better.

**Keeping pairs matters most.** At rest it makes the search 10 to 13 times as cheap as the same wide
tree without it.

**The wide tree beats the binary one once bodies move**, 4 times in the gas. At rest the binary tree
is ahead, as almost nothing is searched for.

**Stirring is the worst case.** Every body jumps up to 10 cm about its place each step, so 9 of 10
leave their larger box and keeping pairs only adds work. Searching afresh is then 1.5 times as fast. A
real pile doesn't move like that, but a search could change over when most bodies left their boxes.

**The grid suffers from mixed sizes.** The 20 m tiles are too large for its cells, so every body is
compared with all of them. Several grids with cells of different sizes would help, and weren't tried.

## Rebuilding the kept tree

A body that moves keeps its place in the tree, so the boxes above it grow, and searching gets slower.
In the gas a step would take 280 ms after 300 steps without any rebuild. A full rebuild takes 26 to 41
ms, too long for one step. So the tree is mended in two ways.

**Strays are moved.** A body that stretched its node to more than twice the size it was made with is
taken out and put in anew.

**The tree is rebuilt in place**, over several steps, once its boxes have grown 1.5 times in all. This
follows the speed of the bodies by itself. The top is made anew first, with groups of up to 64 bodies
as its leaves, which puts groups that lie close together under the same nodes. Then the parts below,
of up to 4,096 bodies, are made anew, some in each step. They hold many groups, so a body can change
group. The tree can be searched and changed after every part.

| 100,000 bodies | 1.7 m/s | 17 m/s | 50 m/s | a tenth moving, 17 m/s |
|---|---:|---:|---:|---:|
| every body searched for in every step | 10.5 / 53 | 17.3 / 50 | 45.4 / 111 | 10.2 / 48 |
| all at once, grown 2 times | 5.0 / 8.1 | 10.0 / 58 | 15.9 / 64 | 1.9 / 2.9 |
| in place over 8 steps, 1.5 times | 4.9 / 8.1 | 13.2 / 21 | 20.7 / 32 | 2.1 / 7.2 |
| in place over 16 steps, 1.5 times | 5.1 / 7.8 | 13.9 / 23 | 22.9 / 35 | 2.1 / 5.4 |
| in place over 32 steps, 1.5 times | 5.3 / 7.5 | 13.1 / 22 | 26.5 / 39 | 1.9 / 5.2 |
| in place over 16 steps, always | 8.4 / 11 | 14.2 / 28 | 20.7 / 28 | 4.3 / 5.8 |

Legend: mean / worst ms per step over 150 steps without the first, lower is better. The speeds are the
highest in each scene. At 1.7 m/s, and for "all at once" with a tenth moving, no rebuild was due yet.

Rebuilding in place takes the worst step in the gas from 58 to about 22 ms, while the mean goes up by a
third, as the tree is worse in the meantime. At 5,000 bodies the worst goes from 2.2 to 0.65 ms.

**The room ahead has to differ between bodies.** With 4 steps for all, bodies that started together
left their boxes in the same step, every fifth, and that search took up to 40 ms.

Two other ways were tried and left out. Rebuilding only the parts that have stretched is enough while a
small part of the world moves, but when all bodies fly the stretching reaches the top. Building a
second tree beside the first and swapping it in does about as well as in place, but needs two trees.

## A tree filled body by body is worse

| searching 100,000 fixed bodies | binary | wide |
|---|---:|---:|
| built at once | not made | 4.2 |
| filled body by body | 15.8 | 51.8 |
| each then moved out and in, once | 20.6 | 64.4 |
| ten times each | 19.0 | 20.2 |

Legend: ms to search the tree for each of its bodies once, lower is better.

The wide tree's insertion takes the child whose box grows least and never repairs an earlier choice.
Filled tile by tile the tree gets 92 levels deep, against 6 or 7 when built at once, and is 12 times
slower to search. So whole groups of bodies should be built at once, and the insertion has to keep the
tree in balance. The tree of fixed bodies isn't rebuilt here at all.

## Not tried

The margin of 5 cm, the 2 to 6 steps ahead, and the sizes of groups and parts are guesses. Threads,
trees with four children, and searches for a single point or ray are left out too.
