# Batch: SIMD scans over arrays

`styx::batch` does one operation over many elements, where the vector types of
[vecmath](../vecmath/README.md) compute one value at a time: the point furthest along a direction
or from a line or plane, the extremes of a point set, the plane each point lies above, the planes
of a fan of triangles. These are the loops that convex hulls, support functions and contacts spend
their time in.

Include `src/batch/batch.h` or the single header `single_headers/styx_batch.h`. The layer builds
on [base](../README.md#base) and [vecmath](../vecmath/README.md). It takes no memory: every
function reads arrays you give and returns its result, or writes into arrays you give.

## Contents

- [A first example](#a-first-example)
- [When to use it](#when-to-use-it)
- [CPU level and exact results](#cpu-level-and-exact-results)
- [Arrays](#arrays)
- [Furthest along a direction](#furthest-along-a-direction)
- [Extremes of a point set](#extremes-of-a-point-set)
- [Furthest from a line, plane or point](#furthest-from-a-line-plane-or-point)
- [Points against planes](#points-against-planes)
- [Planes of a fan of triangles](#planes-of-a-fan-of-triangles)
- [Lanes for a kernel of your own](#lanes-for-a-kernel-of-your-own)
- [Files](#files)

## A first example

```cpp
#include "styx_batch.h"
#include <cstdio>

using namespace styx;

int main() {
  const vec3 points[5] = {
    vec3( 0, 0, 0 ), vec3( 2, 0, 0 ), vec3( 0, 3, 0 ), vec3( 0, 0, 1 ), vec3( 1, 1, 1 )
  };

  const uint32 top = batch::furthest_along( points, 5, vec3( 0, 1, 0 ) );
  printf( "furthest up: point %u\n", top ); // 2

  const batch::furthest_point f =
    batch::furthest_from_plane( points, 5, vec3( 1, 0, 0 ), 0.5 ); // the plane x = 0.5
  printf( "furthest from the plane: point %u at %g\n", f.index, f.distance ); // 1 at 1.5
}
```

## When to use it

Use a batch function where you would loop over many elements to do one of the things below. It
gives the same answer as the loop with the vector types (see the next section), so one can
replace the other.

Several functions take points either as an array of `vec3` or as separate x, y and z arrays, with
the same answers. Separate arrays are faster for the larger scans. If your data is already an
array of `vec3`, pass it as it is: copying it into arrays for one or two scans costs more than it
saves.

## CPU level and exact results

The code is picked when you compile, by the same CPU level as vecmath, set by a define or taken
from the compiler's target (see
[Choosing the CPU level](../vecmath/README.md#choosing-the-cpu-level)). There is no check of the
CPU at run time. The scalar build uses plain doubles, `V1` and `V2` work on two doubles a
register, `AVX` and up on four, `V4` on eight in some of the scans, and NEON has its own code.

At each level the results equal the per-value code's, bit for bit. Across levels it depends on
whether the formula fuses a multiply and an add (FMA, which rounds once instead of twice):

| Function | Same bits |
|---|---|
| `furthest_along`, `extents_along`, `direction_extremes`, `furthest_planes` | at every level |
| `furthest_from_...`, `largest_triangle`, `furthest_at_sides`, `fan_planes` | among the levels with FMA, and among those without |

[Speed or exact results](../vecmath/README.md#speed-or-exact-results) says which levels have FMA.
`furthest_along_in_fp32` is an experiment and outside this promise.

`furthest_along` and `furthest_planes` use separate multiplies and additions. A loop of your own
that you compare them with may be fused by the compiler (clang does this by default on a target
with FMA) and then differ in the last bit. With gcc, compile with `-ffp-contract=off`.

## Arrays

Arrays of `fp64` and `fp32` need no alignment. Arrays of `vec3` need the alignment `vec3` has
anyway (32 bytes, see [Alignment](../vecmath/README.md#alignment)).

Only `fan_planes` asks for padding. The other functions take any count and don't read or write
past it.

Where several points tie, the lowest index wins (`furthest_at_sides` keeps its starting point).
Indices are `uint32`.

---

### Furthest along a direction

```cpp
uint32 furthest_along( const fp64 *x, const fp64 *y, const fp64 *z, usize n, const vec3 &d );
uint32 furthest_along( const fp32 *x, const fp32 *y, const fp32 *z, usize n, const vec3 &d );
uint32 furthest_along( const fp32 *x, const fp32 *y, const fp32 *z, usize n, const vec3 &d,
                       fp32 bound );
uint32 furthest_along( const vec3 *points, usize n, const vec3 &d );
uint32 furthest_along_in_fp32( const fp32 *x, const fp32 *y, const fp32 *z, usize n,
                               const vec3 &d, fp32 bound ); // experiment
```

Each returns the index of the point with the largest `( x * d.x + y * d.y ) + z * d.z`, and 0
when n is 0. `d` need not have length 1. This is the support function of a convex shape's
vertices.

The `fp32` form widens each value to `fp64` as it loads, so its answer is exactly that of the
`fp64` form on the widened values. With `bound`, which must be at least every `|x[i]|`, `|y[i]|`
and `|z[i]|`, it first narrows the points down in `fp32` and decides them in `fp64`. The answer
is the same, and from a few hundred points it takes a third to a half of the time. It slows down
when many points are almost equally far, as on a large flat face seen along its normal.

`furthest_along_in_fp32` computes in `fp32` only and may pick a point a little short of the
furthest.

The `vec3` form is slower than the arrays (about 1.75 times at the `AVX` level).

```cpp
const fp32   x[4] = { 0, 1, 0, -1 };
const fp32   y[4] = { 1, 0, -1, 0 };
const fp32   z[4] = { 0, 0, 0, 0 };
const uint32 a = batch::furthest_along( x, y, z, 4, vec3( 1, 0.5, 0 ) );       // 1
const uint32 b = batch::furthest_along( x, y, z, 4, vec3( -1, 0, 0 ), 1.0f ); // 3, bound 1
```

When you want how far the points reach and not which one does, along three directions and against
them, `extents_along` finds all six in one pass:

```cpp
extents_res extents_along( const fp64 *x, const fp64 *y, const fp64 *z, usize n, const mat3 &m );
extents_res extents_along( const fp32 *x, const fp32 *y, const fp32 *z, usize n, const mat3 &m );
extents_res extents_along( const vec3 *points, usize n, const mat3 &m );
extents_res extents_along( const vec3f *points, usize n, const mat3 &m );
```

The directions are the rows of `m`, so with a rotation the points, turned by it, lie in the box from
`least` to `most`. The values are those of `furthest_along`'s formula, and `n` must be above 0.
`fp32` and `vec3f` points are widened to `fp64` as they load.

---

### Extremes of a point set

```cpp
constexpr uint32 direction_pairs = 13;
vec3 direction_of_pair( uint32 k );

struct direction_extremes_res {
  uint32 along[direction_pairs];
  uint32 against[direction_pairs];
};

direction_extremes_res direction_extremes( const vec3 *points, usize n,
                                           uint32 pairs = direction_pairs );
direction_extremes_res direction_extremes( const fp64 *x, const fp64 *y, const fp64 *z, usize n,
                                           uint32 pairs = direction_pairs );
```

The 26 directions with components -1, 0 or 1 form 13 pairs of opposites. For each pair this
finds the first point furthest along its direction and the first furthest against it, as for the
first simplex of a hull or a bounding box.

n must be above 0. Ask for 3 pairs (the axes), 7 (with the corner diagonals) or 13; the entries
of the pairs not computed are 0. `direction_of_pair` gives pair k's direction, for k below 13.
Pairs 0, 1 and 2 are the z, y and x axes, in that order.

```cpp
const vec3 p[3] = { vec3( -1, 0, 0 ), vec3( 4, 1, 0 ), vec3( 0, -2, 5 ) };
const batch::direction_extremes_res e = batch::direction_extremes( p, 3, 3 );
// the x axis is pair 2: the box runs from p[e.against[2]].x = -1 to p[e.along[2]].x = 4
```

---

### Furthest from a line, plane or point

```cpp
struct furthest_point {
  uint32 index;
  fp64   distance;
};
struct side_points {
  uint32 index[6];
};
```

Each function has the two layouts. Below, `POINTS` stands for either `const vec3 *points` or
`const fp64 *x, const fp64 *y, const fp64 *z`.

```cpp
furthest_point furthest_from_line( POINTS, usize n, const vec3 &a, const vec3 &u,
                                   fp64 *distances = nullptr );
furthest_point furthest_from_plane( POINTS, usize n, const vec3 &a, const vec3 &normal,
                                    fp64 *distances = nullptr );
furthest_point furthest_from_plane( POINTS, usize n, const vec3 &normal, fp64 offset );
furthest_point largest_triangle( POINTS, usize n, const vec3 &a, const vec3 &b );
furthest_point furthest_from_point( POINTS, usize n, const vec3 &c, const fp64 *values,
                                    fp64 floor );
side_points    furthest_at_sides( POINTS, usize n, const vec3 &c, const fp64 *side,
                                  const uint32 *from );
```

| Function | Measures | `distance` returned |
|---|---|---|
| `furthest_from_line` | from the line through `a` along `u` (length 1) | the distance |
| `furthest_from_plane` with `a` | from the plane through `a` with `normal` (length 1), either side | the distance |
| `furthest_from_plane` with `offset` | from the plane `dot( normal, p ) = offset`, either side | `fabs( dot( normal, p ) - offset )` |
| `largest_triangle` | the largest triangle `a`, `b`, p | `len_sqr( cross( b - a, p - a ) )` |
| `furthest_from_point` | from `c`, only points with `values[i] >= floor` | the squared distance |

When there is no point to return (n = 0, no value reaching the floor, or points that aren't
numbers) the result is index 0 and distance -1. With `distances`, the first two also write every
point's distance there (n values).

```cpp
const vec3 p[4] = { vec3( 0, 0, 0 ), vec3( 4, 0, 0 ), vec3( 1, 1, 0 ), vec3( 2, -3, 0 ) };

fp64                        d[4];
const batch::furthest_point l =
  batch::furthest_from_line( p, 4, vec3( 0, 0, 0 ), vec3( 1, 0, 0 ), d ); // index 3, distance 3
const batch::furthest_point t =
  batch::largest_triangle( p, 4, p[0], p[1] ); // index 3, distance 144: ( 4 * 3 ) squared
```

`furthest_at_sides` answers six questions at once: for each side of a box, the point furthest
from `c` among those on that side or beyond it. The sides are `x <= side[0]`, `x >= side[1]`,
`y <= side[2]`, `y >= side[3]`, `z <= side[4]` and `z >= side[5]`. `from[k]` is the index of a
point to start side k from, and it stays unless another is strictly further from `c`. Below 16
points it runs a plain loop.

```cpp
const vec3   q[3]    = { vec3( 0, 0, 0 ), vec3( -5, 0, 0 ), vec3( 3, 0, 0 ) };
const fp64   side[6] = { -1, 1, -1, 1, -1, 1 };
const uint32 from[6] = { 0, 0, 0, 0, 0, 0 };

const batch::side_points s = batch::furthest_at_sides( q, 3, vec3( 0, 0, 0 ), side, from );
// s.index is 1 2 0 0 0 0
```

---

### Points against planes

```cpp
void furthest_planes( const fp64 *xyz, usize stride, usize n,
                      const fp64 *nx, const fp64 *ny, const fp64 *nz, const fp64 *no, usize m,
                      fp64 floor, uint32 *plane, fp64 *distance, bool few_above = false );
```

For each of n points it finds, among m planes, the one the point lies furthest above, if it lies
more than `floor` above it. This is how Quickhull hands points to faces.

Point i is `xyz[i * stride]` and the two doubles after it. The stride is in doubles: 4 for an
array of `vec3`, or the size of any record that starts with x, y and z. Plane k is `nx[k]`,
`ny[k]`, `nz[k]`, `no[k]`, and a point's distance above it is
`( nx * x + ny * y ) + nz * z - no`.

It writes the plane to `plane[i]` and the distance to `distance[i]`, n of each. A point above no
plane gets `plane[i] = m` and `distance[i] = floor`.

`few_above` changes the speed only. Set it when most points lie below every plane; leave it off
when most lie above one.

```cpp
const vec3 p[2]  = { vec3( 3, 0, 0 ), vec3( 0, 0, 0 ) };
const fp64 nx[2] = { 1, -1 }, ny[2] = { 0, 0 }, nz[2] = { 0, 0 };
const fp64 no[2] = { 1, 1 }; // the planes x = 1 and x = -1, both facing out

uint32 plane[2];
fp64   distance[2];
batch::furthest_planes( &p[0].x, 4, 2, nx, ny, nz, no, 2, 0.0, plane, distance );
// plane is 0 2 and distance 2 0: the second point is inside, above neither
```

---

### Planes of a fan of triangles

```cpp
constexpr usize pad = 4;

void fan_planes( const vec3 *points, const uint32 *edges, usize stride, uint32 c, usize n,
                 vec3 *normals, fp64 *offsets );
```

This computes the planes of n triangles that share the corner `points[c]`. Triangle i has the
corners `points[edges[i * stride]]`, `points[edges[i * stride + 1]]` and `points[c]`. The stride
is in `uint32`s: 2 for a plain list of edges, more to read edges in place from larger records.

`normals[i]` is the unit normal `cross( B - A, C - A )` divided by its length, and 0 for a
triangle without area. `offsets[i]` is `dot( normal, A )`.

The three arrays are padded: they are read or written up to n rounded up to a multiple of
`batch::pad`. Give them that room, repeat the last edge in the padding and ignore what is written
there.

```cpp
const vec3   p[4] = { vec3( 1, 0, 0 ), vec3( 0, 1, 0 ), vec3( -1, 0, 0 ), vec3( 0, 0, 1 ) };
const uint32 edges[2 * batch::pad] = { 0, 1, 1, 2, 1, 2, 1, 2 }; // 2 edges, the last repeated

vec3 normals[batch::pad];
fp64 offsets[batch::pad];
batch::fan_planes( p, edges, 2, 3, 2, normals, offsets ); // corner p[3], 2 triangles
// normals[0] points along ( 1, 1, 1 ), normals[1] along ( -1, 1, 1 )
```

---

### Lanes for a kernel of your own

`batch::wide` has the lane types that the solvers of [physics](../physics/README.md) are written
over: `f64x4`, four doubles, at every level, and `f64x8`, eight, at `V4`. Write the kernel once as
a template over the lane type.

```cpp
// The lengths of F::width vectors, 0 for those shorter than `least`.
template <class F> void lengths( const vec3 *const *p, fp64 least, fp64 *to ) {
  const batch::wide::vec3x<F> v    = batch::wide::take_vec3<F>( p );
  const F                     size = root( dot( v, v ) );
  const F                     kept = only( above( size, F( least ) ), size );
  for( uint32 i = 0; i < F::width; ++i ) {
    to[i] = lane( kept, i );
  }
}

const vec3  a( 3, 4, 0 ), b( 0, 0, 0.5 ), c( 0, 2, 0 ), d( 1, 2, 2 );
const vec3 *p[4] = { &a, &b, &c, &d };
fp64        to[4];
lengths<batch::wide::f64x4>( p, 1, to ); // 5, 0, 2, 3
```

Comparing gives a mask, and `only` and `pick` choose by it, so a kernel needs no branches. The
comment at the top of `wide.h` lists the operations. There are also quaternions (`quatx`) and
symmetric matrices (`sym3x`) in lanes. `lane` and `set_lane` reach one lane, for building the
lanes and storing them back, not for the loops.

`mul_add` and `mul_take` fuse at the levels with FMA, so results differ in the last bits between
those levels and the others. The number of lanes doesn't change what each lane gets.

## Files

| File or folder | What it holds |
|---|---|
| `batch.h` | includes the five below |
| `extremes.h`, `.inl` | `furthest_along`, `extents_along`, `direction_extremes` |
| `distances.h`, `.inl` | furthest from a line, plane or point, the largest triangle, the box sides |
| `planes.h`, `.inl` | `furthest_planes` |
| `triangles.h`, `.inl` | `fan_planes` |
| `wide.h` | the lane types `f64x4` and `f64x8`, and vectors in lanes |
| `helpers/` | each algorithm written once over the level's lanes; internal |
| `scalar/`, `sse/`, `avx/`, `avx512/`, `neon/` | the lanes and level choices of each level; internal |
