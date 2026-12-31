# Physics

`styx::physics` is a world of rigid bodies and joints that fall, collide, stack, swing and come to
rest. More is on its way, and the types may still change.

It holds the world, its joints, two solvers, sleeping, searches, and the storing and swapping of
parts of a large world. Include `src/physics/physics.h`, or the single header
`single_headers/styx_physics.h`. It builds on the shapes and contacts of
[geometric](../geometric/README.md), with [vecmath](../vecmath/README.md),
[memory](../memory/README.md), [collections](../collections/README.md),
[threads](../threads/README.md) and [algo](../algo/README.md) under it. With gcc or clang on Linux,
compile with `-pthread`.

- [A first world](#a-first-world)
- [Bodies](#bodies), also of [several parts](#bodies-of-several-parts)
- [Joints and motors](#joints-and-motors)
- [Stepping](#stepping)
- [Drawing](#drawing)
- [Several threads](#several-threads)
- [Sleeping](#sleeping)
- [Big worlds](#big-worlds)
- [Choosing a solver](#choosing-a-solver)
- [The parts of a step](#the-parts-of-a-step)
- [The broad phase](#the-broad-phase)
- [Searches](#searches)
- [Memory and copies](#memory-and-copies)
- [Files](#files)

## A first world

A world takes its memory from [arenas](../memory/README.md) that you give it. In the example,
`arena` holds the bodies and joints, `contacts_a`, `contacts_b` and `resting` hold the contacts, and
`scratch` is for what a call needs only while it runs. The shapes are those of
[geometric](../geometric/README.md).

```cpp
using namespace styx;

// room for bodies and joints, and three arenas of their own for the contacts
physics::world w = physics::make_world( 1000, 100, arena, contacts_a, contacts_b, resting );
geometric::shape ground =
  geometric::make_box( vec3( 0, -1, 0 ), quat::identity(), vec3( 50, 1, 50 ) );
geometric::shape ball = geometric::make_sphere( vec3( 0, 3, 0 ), 0.5 );

physics::body_id  a = physics::add_body( w, ground, 0, scratch );    // no density: static
physics::body_id  b = physics::add_body( w, ball, 700, scratch );    // kg/m^3
physics::joint_id j = physics::add_ball( w, a, b, vec3( 0, 5, 0 ) ); // held at a world point

physics::find_body( w, b )->velocity = vec3( 1, 0, 0 );
physics::remove_body( w, b );                      // and its joints
bool gone = physics::find_body( w, b ) == nullptr; // true, also when a new body takes its place
```

## Bodies

A body and a joint are plain structs with public fields, and `bodies` and `joints` are plain arrays.
A body keeps its place for as long as it lives. An id is that place and a generation, which goes up
each time the place is freed, so an old id finds nothing instead of someone else's body. In a loop
over all of them, skip those whose `used` is false.

The mass and the inertia come from the shape and the density. A hull with rounded edges gets an
estimate of its inertia, off by about 0.5% when the radius is 5% of the hull's reach and by 1.3% at
10% ([geometric](../geometric/README.md) has the table). To use the exact one, or any other, give it
to `add_body` yourself. It is per unit density, so bodies of the same hull and radius can share it:

```cpp
geometric::mass_properties m = geometric::shape_mass_properties( rock, scratch );
physics::body_id c = physics::add_body( w, rock, m, 2600, scratch );
```

To add many bodies, such as the pieces of one that broke, give them all to `add_bodies`. Each can
have its speed, its friction and its mass from the start:

```cpp
for( uint32 i = 0; i < count; ++i ) {
  pieces[i] = physics::new_body{ piece[i], 700 }; // kg/m^3; the rest has values of its own
  pieces[i].velocity = fling;
}
physics::add_bodies( w, pieces, count, made, scratch ); // their ids go to `made`
```

The world comes out the same to the bit as with `add_body` for each in turn, also with a thread of a
pool as the last argument.

| World | Added | one by one | at once | at once, 8 threads |
|---|---|---|---|---|
| empty | 200 | 490 | 310 | 170 |
| empty | 20,000 | 400 | 260 | 95 |
| 4,000 bodies | 200 | 390 | 370 | 300 |
| 4,000 bodies | 20,000 | 450 | 290 | 110 |
| 30,000 bodies | 200 | 460 | 460 | 360 |
| 30,000 bodies | 20,000 | 500 | 480 | 230 |

Legend: ns per added body, a hull with 24 vertices, lower is better; clang, v4, on one half of a
Ryzen 9 9950X3D, the threads kept awake. At once is faster when the added are more than about half
of what is there, as their tree of boxes is then made once.

To remove many bodies, such as a part of the world that is left behind, give them all to
`remove_bodies`. It goes through the world's joints and contacts once instead of once per body:

```cpp
physics::remove_bodies( w, ids, count, scratch );
```

### Bodies of several parts

A body has one shape. It can be a
[combined one](../geometric/README.md#combined-shapes), of several convex parts that hold together:

```cpp
geometric::shape parts[5];
parts[0] = geometric::make_box( vec3( 0, 0.95, 0 ), quat::identity(), vec3( 0.8, 0.05, 0.5 ) );
for( uint32 i = 0; i < 4; ++i ) {
  const vec3 leg( i & 1 ? 0.7 : -0.7, 0.45, i & 2 ? 0.4 : -0.4 );
  parts[1 + i] = geometric::make_box( leg, quat::identity(), vec3( 0.05, 0.45, 0.05 ) );
}
geometric::shape table = geometric::make_combined( parts, 5, arena, scratch );
physics::body_id d     = physics::add_body( w, table, 600, scratch );

table.position = table.position + vec3( 3, 0, 0 );
physics::add_body( w, table, 600, scratch ); // another one, of the same parts
```

It is one body, with one mass and one place, so nothing holds the parts together and they can't come
loose. The body borrows them as it does a hull. `part_count` and `shape_of( b, part )` give its
shapes where they are, to draw them.

Two bodies have one contact for each direction in which they touch, however many of their parts do:
a table stands on the floor with one, whose points are under its legs. Bodies slide over the seams
between a body's parts as they do over [ground in pieces](#ground-in-pieces). The
[searches](#searches) say which part they found.

With `enabled` off in the contact options' `cap.merged` (or `face.merged`) there is a contact for
each two parts instead, seams and all, and `contact_key` says which. That is slower to solve.

| 160 bodies in a heap | contacts | islands and seams | solver | whole step | worst step |
|---|---:|---:|---:|---:|---:|
| soft step, 1 thread | 0.56 | 0.00 | 0.14 | 0.71 | 3.6 |
| soft step, 8 threads | 0.12 | 0.00 | 0.15 | 0.28 | 1.3 |
| AVBD, 1 thread | 0.56 | 0.00 | 0.11 | 0.69 | 3.9 |
| AVBD, 8 threads | 0.12 | 0.00 | 0.09 | 0.22 | 1.0 |

Legend: ms per step of 1/60 s, the mean of 20 s and the worst, lower is better; clang, v4, on one
half of a Ryzen 9 9950X3D. The bodies have 2,320 parts: tables, corners, bowls of 48 tiles and
blocks cracked into 48 pieces. They are the scene `furniture` in
[`scenes`](../../explorations/scenes/README.md). How the time grows with the parts is in
[`body_contacts`](../../explorations/body_contacts/README.md).

## Joints and motors

Besides `add_ball` there are `add_spring` and `add_hinge`, whose limits are fields of the joint. Two
joined bodies don't collide, and neither do bodies of the same `group`.

Joints turn freely unless they get friction, the most torque they hold against turning with:

```cpp
physics::find_joint( w, j )->friction = 2; // N m
```

It holds up a load that is lighter and brakes a heavier one. Without it a limp figure's joints keep
swinging, and it never comes to rest.

On a hinge it can drive instead of hold. Give it a speed, and the hinge is a motor with the friction
as the most torque it has, such as a wheel's:

```cpp
physics::joint &m = *physics::find_joint( w, axle );
m.friction        = 500; // N m
m.motor_speed     = 12;  // rad/s, B against A about the hinge's axis
```

It can also turn to a target and hold it there, a hinge to an angle and a ball joint to a pose. It
slows down on its way, so that a door shuts softly and an arm stops where it should, as long as its
torque is enough for what it carries:

```cpp
physics::joint &e = *physics::find_joint( w, elbow ); // a hinge
e.friction        = 40;  // N m
e.target_time     = 0.1; // s, in which it closes about two thirds of what is left
e.target_angle    = 1.2; // radians, from how it stood when made

physics::joint &h = *physics::find_joint( w, shoulder ); // a ball joint
h.friction        = 80;
h.target_time     = 0.1;
h.target_pose     = quat::rotation_z( 0.8 ); // the arm's rotation in the chest's frame
```

A ball joint can also be held to the reach of a neck, a shoulder or a hip. Give it the axis along
the limb and the middle of the cone that the axis is to stay in, then set how far it may tilt from
there and how far it may twist about itself:

```cpp
const physics::joint_id neck = physics::add_ball( w, chest, head, point, up, up );
physics::joint         &n    = *physics::find_joint( w, neck );
n.tilt_limit                 = true;
n.most_tilt                  = 0.9; // radians, any way
n.limit                      = true;
n.lower                      = -1.2; // the twist, from how it stood when made
n.upper                      = 1.2;
```

`tilt_angle` and `twist_angle` tell how it stands.

## Stepping

`step` moves the world, and what hit what in it can be asked for afterwards:

```cpp
physics::step_options o; // 22 substeps, resting bodies fall asleep
physics::hit_options  which;
which.speed = 3; // m/s

for( uint32 frame = 0; frame < 60; ++frame ) {
  physics::step( w, nullptr, 1.0 / 60, o, scratch ); // nullptr: see the solvers

  const usize                    mark = scratch.pos();
  const col::slice<physics::hit> hits = physics::find_hits( w, which, scratch );
  for( usize i = 0; i < hits.count; ++i ) {
    const physics::hit &h = hits.data[i];
    // a sound at h.point, or damage to h.a and h.b by h.impulse, N s
  }
  scratch.pop( scratch.pos() - mark );
}
```

A hit is a contact whose bodies closed at least that fast, and that gave at least the options'
impulse. With a speed of 0, bodies that are pressed together count too: a force F gives F dt in a
step. A body that lands and stays is one hit and not one in each step. AVBD may take two steps to
stop it: then `h.again` marks the second's, whose impulse is that of both.

`which.speed_below` sets an upper limit. With one search for 1 to 5 m/s and another for 5 and up,
soft and hard blows can be treated apart, and no hit is in both. A step keeps its contacts by speed
(`col::scan_array`), so a search reads little but the hits: among 4,000 contacts it takes 5 us to
find 50 and 0.5 us to find 17, where looking at all of them took 17 to 30.

There are no callbacks. All that touched is in `w.contacts`, with what each point gave. A joint's
`impulse` holds what it gave over the step in the same way, for joints that should break.

What is known about a contact is split into arrays, so that a loop reads only what it needs. Contact
i has place i in all of them, and `contact_at` puts one together whole:

```cpp
fp64 pushed = 0; // what holds b up, N s
for( uint32 i = 0; i < w.contacts.count; ++i ) {
  const physics::contact_key &c = w.contacts.keys[i]; // which bodies, and how many points
  for( uint32 k = 0; k < c.count; ++k ) {
    pushed += c.a == b.slot || c.b == b.slot ? w.contacts.blows[i].given[k] : 0;
  }
}
```

| Array | What it holds |
|---|---|
| `keys` | the bodies, the number of points, and which contact of the step before it continues |
| `manifolds` | the normal and the points, in the world |
| `anchors` | the same on the bodies |
| `impulses` | what the next step starts from |
| `blows` | what each point gave, and how fast the bodies closed there |
| `sleeps` | how a sleeping body was touched when it fell asleep |
| `hits` | the speed and impulse of each blow, for `find_hits` |
| `histories` | what the next search starts from |

### Ground in pieces

Static bodies laid side by side act as one surface: a body slides over the
seams between them without catching. It also slides over gaps of a centimetre and edges up to 5 mm
high. `o.seams.step` sets that height, and `o.seams.enabled = false` turns it off. Higher edges and
walls stop a body as they should.

## Drawing

Steps are of a fixed length, and frames come whenever the screen wants one, so a frame falls between
two steps. Copy the poses out of the world after each step, and draw each body on its way from the
last copy but one to the last:

```cpp
physics::body_poses before = physics::make_poses( 1000, arena ); // as many as the world's
physics::body_poses latest = physics::make_poses( 1000, arena );

// each step
util::swap( before, latest );
physics::step( w, nullptr, 1.0 / 60, o, scratch );
physics::copy_poses( w, latest );

// each frame, with `along` from 0 to 1 between the two
for( uint32 i = 0; i < latest.count; ++i ) {
  const physics::body_pose &b = latest.bodies[i];
  if( b.generation != 0 ) { // not a free slot
    const physics::pose at = physics::pose_between( before, latest, i, along );
    // draw what b.lasting_id stands for at at.position, turned by at.rotation
  }
}
```

A body that is new is drawn where it is. When the origin has moved between the two, as a
[grid](#a-grid-of-cells) does, the way is told from the new one, so use the camera's place there.

The copies have nothing to do with the world any more, so the next step can run while a frame is
drawn. That takes a third copy, for that step to fill. How many there are, and on which threads what
runs, is up to you.

| Bodies | `copy_poses` | `pose_between`, all move | all lie still |
|---|---|---|---|
| 1,000 | 6 | 4 | 1 |
| 10,000 | 43 | 27 | 10 |
| 50,000 | 280 | 190 | 60 |

Legend: µs for all bodies on one thread, lower is better; clang, v4, on one half of a Ryzen 9
9950X3D.

## Several threads

Everything runs on the thread that calls it, unless you give `step` a thread of a
[pool](../threads/README.md). The pool's threads then share the search for pairs and contacts,
and the solver:

```cpp
thr::pool p( arena ); // once, a thread per CPU
physics::step( w, nullptr, 1.0 / 60, o, scratch, &p.outside );
```

From a job in the pool, pass the worker that the job was given. `find_pairs`,
`find_contacts`, `soft_step`, `avbd_step` and `update_boxes` take one in the same way. The rest of
the step still runs on one thread: which bodies sleep and wake, the seams, and moving boxes in their
trees.

No more threads take part than the work is worth. The soft step goes through the contacts one colour
at a time, a colour being contacts that share no moving body, and each colour is shared on its own.
So a small world gains little: most of its colours are too few contacts for a second thread. Joints
go in rounds in the same way, where those of one round share no moving body. Joints in one long
chain are solved one by one, and those of many short ones side by side.

AVBD shares its bodies in the same way, a colour being bodies that don't touch. Bodies that joints
hold together are solved as one, so a thread takes a whole chain or ragdoll, and one large machine
gains nothing. Some of what comes before and after the solving is still done on one thread, such as
pushing overlaps apart and choosing the colours, though only for the bodies that touch something or
have a joint. AVBD therefore gains less than the soft step in large worlds, and more in small ones,
where it calls the threads together less often.

**The world moves the same to the bit**, with a pool or without, and with any number of threads. The
one condition is that your own thread has the usual floating-point settings, as the pool's threads
have. If you have turned on flushing of tiny numbers to zero, results may differ.

| world | part | alone | 2 threads | 4 | 8 | 16 |
|---|---|---:|---:|---:|---:|---:|
| 384 bodies of every kind | pairs and boxes | 0.027 | 0.019 | 0.017 | 0.015 | 0.015 |
| | contacts | 0.15 | 0.10 | 0.07 | 0.04 | 0.04 |
| | soft step | 0.43 | 0.39 | 0.37 | 0.34 | 0.35 |
| | AVBD | 0.30 | 0.25 | 0.24 | 0.23 | 0.21 |
| | whole step, soft step | 0.61 | 0.51 | 0.45 | 0.40 | 0.40 |
| | whole step, AVBD | 0.47 | 0.37 | 0.32 | 0.29 | 0.26 |
| 3,000 in a heap | pairs and boxes | 0.60 | 0.38 | 0.31 | 0.23 | 0.19 |
| | contacts | 4.5 | 2.7 | 1.6 | 0.85 | 0.45 |
| | soft step | 3.6 | 2.5 | 1.8 | 1.1 | 0.75 |
| | AVBD | 4.2 | 3.3 | 2.4 | 1.6 | 1.1 |
| | whole step, soft step | 8.7 | 5.6 | 3.7 | 2.1 | 1.4 |
| | whole step, AVBD | 9.3 | 6.4 | 4.3 | 2.7 | 1.8 |
| stacks, 10,000 | pairs and boxes | 0.46 | 0.31 | 0.31 | 0.24 | 0.20 |
| | contacts | 2.0 | 1.5 | 1.2 | 0.91 | 0.73 |
| | soft step | 9.2 | 6.0 | 4.2 | 2.3 | 1.3 |
| | AVBD | 6.5 | 4.2 | 3.7 | 2.8 | 2.2 |
| | whole step, soft step | 11.7 | 7.8 | 5.7 | 3.4 | 2.2 |
| | whole step, AVBD | 9.0 | 5.9 | 5.2 | 3.9 | 3.1 |
| 10,000 in a storm | pairs and boxes | 1.6 | 1.0 | 0.83 | 0.63 | 0.53 |
| | contacts | 4.7 | 2.6 | 1.5 | 0.82 | 0.46 |
| | soft step | 4.1 | 2.4 | 1.6 | 1.0 | 0.61 |
| | AVBD | 1.5 | 0.90 | 0.71 | 0.47 | 0.33 |
| | whole step, soft step | 10.4 | 6.1 | 3.9 | 2.5 | 1.6 |
| | whole step, AVBD | 7.9 | 4.6 | 3.0 | 1.9 | 1.3 |

Legend: ms per step, lower is better, with the threads kept awake; clang, v4, on one half of a Ryzen
9 9950X3D (8 cores with 16 threads). The whole step is the sum of the pairs, the contacts and one of
the solvers, without sleep and seams. From
[`physics-threads`](../../benchmarks/simulation/README.md#several-threads).

The contacts of boxes at rest in stacks gain the least: they are quick to compute, and reading and
writing them takes most of the time. At 2,164 bytes each, those of this step and the last one don't
fit in the cache. So the places without points are not copied, and a search on one thread asks for
the memory of the contacts ahead of it.

## Sleeping

Bodies that touch or are joined, and have all been slow for half a second, fall asleep together. A
step doesn't look at them again, so 100,000 sleeping bodies cost about a microsecond. Only joints
between them still take time, about 0.5 ms for 60,000. While bodies sleep, their contacts are in
`w.resting` and not in `w.contacts`. They wake when something hits them, or when a body or joint
that held them is removed.

One body that moves keeps only those near it awake, not a whole heap or row of dominoes: a body that
has been slow for a second sleeps once all that it touches is slow too. It wakes when something
pushes it harder, or when it leaned on something that goes away. With `o.sleep.gentle_speed = 0`
they only sleep all together.

Call `wake` on a sleeping or a static body before you move, turn or reshape it or change its mass.
Steps don't look at such bodies by themselves, so without the call others would collide with it
where it was. `find_unreported( w )` finds a forgotten call, for debugging. Wake the bodies that
rest on it too when you move a static body away, and all of them after changing gravity.

## Big worlds

A world can be larger than what is in memory. Borders freeze what reaches outside the loaded part,
bodies are stored as bytes and loaded again, and a grid of cells does both as a focus moves.

### Borders

Say which part of the world is there, and time stands still for all
that reaches outside:

```cpp
const fp64 endless = physics::unbounded;
w.loaded = geometric::axis_box{ { -500, -endless, -500 }, { 500, endless, 500 } };
```

A body that reaches over the border is frozen where it is, `frozen` in the body, and so is
everything joined to it. What hits it bounces off, and what lies on it lies still. Move the borders
between steps as more is loaded: once all of a body and of what it is joined to is inside, it goes
on with the speed it had. Put the borders far from where anyone looks, since things may pile up
against what is frozen. A thousand moving bodies take about 4 us more per step, and a world without
borders none.

---

### Storing bodies

Bodies leave the world as bytes and come back from them, with their joints, their speeds and what
the contacts of the sleeping ones gave, so a pile stands as it did:

```cpp
// out: all that lies wholly outside the borders
const col::slice<physics::body_id> out = physics::find_outside( w, w.loaded, arena, scratch );
const physics::saved_bodies cell =
  physics::save_bodies( w, out.data, uint32( out.count ), hulls, arena, scratch );
if( cell.status == physics::storing_ok ) {
  physics::remove_bodies( w, out.data, uint32( out.count ), scratch );
}

// in: 500 bodies per step, so that no step takes long
physics::body_load load = physics::start_load( cell.bytes, hulls, arena );
while( physics::load_some( w, load, 500, o.contacts, scratch ) ) {
  physics::step( w, nullptr, 1.0 / 60, o, scratch );
}
```

Move the borders in before the bodies go, and out after they came. `load_bodies` loads them all at
once. Bytes that are damaged or cut short are refused (`load.status`), and the world is then left as
it was. Files, compression and what is loaded when are up to you.

Ids change when a body comes back. Give it a number of your own in `lasting_id`, which stays. Ground
that isn't among the bytes needs one too, so that a pile finds what it stood on.

Hulls are yours, so they are not among the bytes either. `hulls` is a table with a number for each
that you use, and must be there when the bodies are loaded. It is empty when there are none:

```cpp
const geometric::named_hull                  table[] = { { 1, rock.core } }; // a shape with it
const col::slice<const geometric::named_hull> hulls{ table, 1 };
```

What bodies of several parts are made of is yours too, and has numbers in the same table.

ms per 1,000 sleeping boxes on their ground, in a world of 100,000; lower is better:

| Find | Save | Remove | Check | Load |
|-----:|-----:|-------:|------:|-----:|
| 0.03 | 0.65 |   0.15 |  0.26 |  2.2 |

They take 434 bytes per body, with their contacts.

---

### A grid of cells

A grid round a focus does all of that for you. The world is cut into cells, as many as you like,
and those round the focus, such as the player, are in memory: N x N of them for any odd N, or
N x N x N with `go.cubes`. When the focus moves into another cell, the row behind leaves and the one
ahead comes in, at most `go.bodies_per_step` bodies per step:

```cpp
physics::grid_options go;
go.side             = 50; // of a cell, m
go.around           = 2;  // cells on each side of the middle one: 5 x 5
physics::cell_grid g = physics::make_grid( go, grid_memory );

// before each step
const physics::grid_work now =
  physics::move_grid( w, g, focus, hulls, o.contacts, swapped, scratch );
focus += now.shift; // and the camera, and other positions that you keep
for( const physics::stored_place &s : now.stored ) {
  // add s.bytes at the end of what the store has for s.place
}
for( const physics::place_id &p : now.wanted ) {
  // read what the store has for p, now or over the next steps, and then
  physics::give_place( g, p, bytes ); // no bytes when it has nothing
}
for( const physics::done_place &d : now.done ) {
  // the bytes given for d.place can go, and if d.result is place_came, so can what is stored
}
swapped.reset(); // an arena of its own for what is returned
```

The grid sets `w.loaded`, so what isn't there yet stands still. A place that is slow to read delays
nothing else, and `now.to_edge` says how far the focus is from the closest border. A place that
nothing was ever stored for is asked for too, which is where to generate the world as it is
explored. Set `g.closing` to store all of it, as when the game is saved, and go on until
`now.settled`.

The centre of the middle cell is always the origin, so positions are short, and as precise a million
kilometres out as at the start. When the grid moves, everything in the world is shifted by whole
cells, and `now.shift` is what was added: 0 in most steps. A shift wakes nothing and takes 0.3 ms
for 12,500 sleeping bodies. What is stored is relative to its own cell. Save `g.middle` with the
game and start from it with `go.start`; `physics::place_centre` says where a place is now.

What lies over the border between two cells has a place of its own, and comes in with whichever is
loaded first, so nothing is stored twice. Cells should be larger than anything that moves, with all
that it is joined to. Larger things, such as ground under the whole world, stay in memory.

Smaller cells and more of them load less for the same distance to the edge, and swap less at a time
but more often. Here the focus moves at 20 m/s over stacks of boxes that sleep, with 50 m from
the middle cell to the edge and up to 500 bodies per step. Lower is better, except for the closest
the focus came to an edge:

| N | Side (m) | Bodies in memory | Steps per swap, most | Slowest move_grid (ms) | Closest edge (m) |
|---:|---:|---:|---:|---:|---:|
| 3 | 50 | 12,545 | 25 | 1.5 | 36.7 |
| 5 | 25 | 8,806 | 11 | 1.1 | 44.2 |
| 9 | 12.5 | 7,217 | 5 | 0.9 | 47.3 |
| 17 | 6.25 | 6,339 | 2 | 0.7 | 48.7 |

The price is more places to read: 70 of them over 290 m with N = 3, and 3,220 with N = 17, most of
them empty. These times are from [explorations/swaps](../../explorations/swaps/README.md).

## Choosing a solver

There are two solvers, and `o.solver` picks one.

The soft step, the default, is Box3D's: contacts and joints are damped springs, and the step is cut
into substeps. More of them make both stiffer and take longer. Four contacts are solved at once, or
eight with `o.soft.lanes = 8` at the v4 level. That is faster in piles, and solves the contacts in
another order, so the results differ a little.

AVBD solves the whole step at once, by moving each body in turn to where the forces on it balance.
It holds up large differences in mass better, such as a heavy box on a light one. Bodies on joints
are solved a whole chain at a time, so long chains don't stretch, and one that swings freely keeps
its energy. AVBD remembers more of each contact, joint and body than the world does, in a state of
its own that `step` then takes:

```cpp
physics::avbd_state state = physics::make_avbd_state( w, arena, avbd_a, avbd_b, avbd_resting );
o.solver                  = physics::solver_avbd;
physics::step( w, &state, 1.0 / 60, o, scratch );
```

It goes through the bodies `o.avbd.iterations` times, fewer where they have come to rest. Where
bodies hit each other it takes three times as many passes in that step (`o.avbd.hit_passes`), so
that the push gets through a row or a pile of them. What still pushed two bodies unequally when the
iterations end is evened out in their speeds, so a ball that breaks a wall gives the bricks the
momentum it loses, within a few per cent. The same goes for a few bodies that speed up without a hit,
such as a crate that tips a plank over an edge, until their pushes differ by less than a tenth of
gravity. Bodies that touch only each other, such as two that meet in the air, keep what they have
together to rounding. The soft step always does.

What a hard hit gives bodies too much of is taken back at the end of an AVBD step: see
[energy from nowhere](#energy-from-nowhere).

The solver may change from one step to the next, in either direction: AVBD starts from the impulses
that the soft step left, and the other way round. Sleeping bodies sleep on. Bodies rest a little
deeper in each other under AVBD, so a pile that is awake settles by a few millimetres at a change.
Change when the player enters another level or region, for example, and not back and forth on its
border.

What decides how things behave belongs to the bodies and the world, so both solvers follow it: a
body's `friction`, `restitution` and `rolling` (rolling resistance, 0 from `add_body`), and the
world's `gravity` and `restitution_threshold`. The solvers' own options only say how well and how
fast they solve.

### Energy from nowhere

Contacts, friction and joints only take energy out. Bodies that touch or are joined can therefore
have no more after a step than if only gravity had acted on them. After a hard hit the iterations of
AVBD may be far from done, and could send a light body or a heavy block off at any speed. So its
step ends with a check of each such group. Where one has more than twice what it could have, its
speeds, or its moves, are scaled down to that.

Smaller faults are left alone, up to 1 m/s for the whole group, and so are groups with a spring or a
motor, which do give energy. A light body can still get too much of what a heavy one beside it has.

Most such steps come from bodies that start out deep in each other, and with AVBD from long bodies
that are joined, turn fast and hit something in steps as long as 1/20 s.

Two macros, defined before styx is included and alike in all files, choose what is done:

```cpp
#define STYX_PHYSICS_ENERGY_CAP 0 // takes nothing back; 1, the default, does
#define STYX_HOOK_ENERGY_RISE( w, body, count, had, has, moved ) \
  energy_rose( body, count, had, has, moved ) // a function of yours
```

The hook is called for each group with too much, before anything is taken back, and tells of the
soft step's too, which has no cap. It gets the world, the lowest slot of the group's bodies and how
many they are. The energies are in J: what they could have, what their speeds hold, and what their
moves would hold as speeds. Use it to find the steps that need a closer look. With the cap off and
no hook nothing is computed.

## The parts of a step

The parts of a step are functions of their own, for a caller who wants to do something in
between:

```cpp
physics::freeze_outside( w, scratch ); // only for a world with borders
const col::slice<physics::body_pair> pairs =
  physics::find_pairs( w, o.contacts.reach, 1.0 / 60, scratch );
physics::find_contacts( w, pairs, o.contacts, 1.0 / 60, scratch );
const uint32 *island = physics::wake_islands( w, scratch );
physics::drop_covered_contacts( w, o.seams, scratch );
physics::soft_step( w, 1.0 / 60, o.soft, scratch ); // or avbd_step
physics::sleep_islands( w, island, 1.0 / 60, o.sleep, scratch );
physics::update_boxes( w, scratch ); // for the searches further down
```

`find_pairs` gives the pairs whose bounding spheres and boxes come within the reach, sorted by
slot. A search of your own can replace it, if it gives the pairs in the same order.

`find_contacts` makes a manifold for each pair. It keeps the contacts of the search before in
`last_contacts`, and each new contact says which old one it continues, point by point, and starts
with that one's impulses.

Both look ahead by the time they are given, which `step` makes the step's own length. A fast body
that would only touch another during the step gets its contact now, as the two will meet, so the
solver stops it at the surface. Otherwise it is found when it is already inside the other, or not at
all where it goes through a thin wall in one step.

Two moving bodies less than 5 cm apart also get a contact if they would touch in case one of them
was stopped. The rows of a pile that falls don't close on each other, so none of them would meet as
they move now. But when the lowest lands, the next falls on into it, and the one after that, and the
solver then throws the top of the pile out again. The contact does nothing while neither is stopped.

Both take one query: `find_contacts` tells `manifold` how the two bodies move, and gets back how far
apart they are, unless they are too far apart to meet either way.

With 0, or `look_ahead` in the contact options off, only bodies that are within reach of each other
now get contacts.

`drop_covered_contacts` looks at all contacts of one body together, and takes out those with an edge
in the ground that another piece covers. That costs next to nothing on ground without seams. With
200 boxes over seams it takes 28 us, where `find_contacts` takes 140.

## The broad phase

The broad phase decides which bodies are close enough to compare. Every world has one, and keeps it
by itself: two trees of boxes, one of the static bodies and one of the others. A moving body has a
box a little larger than it needs, and as long as it stays inside, nothing is searched for again.
The pairs, and so the whole simulation, are the same to the bit as when every body is compared with
every other. A world can do that instead:

```cpp
physics::broad_phase_options all;
all.enabled      = false;
physics::world s = physics::make_world( 100, 0, arena, all_a, all_b, all_c, all );
```

Its last three arenas are its own, as every world's are: nothing else may push to them while their
world lives.

That takes less memory, and is as fast up to a couple of hundred bodies:

| bodies | at rest, with | without | flying at 2 m/s, with | without |
|---:|---:|---:|---:|---:|
| 1,000 | 0.03 | 0.17 | 0.08 | 0.14 |
| 10,000 | 0.32 | 14 | 0.73 | 14 |
| 100,000 | 5.1 | - | 9.0 | - |

Milliseconds per step for all of `find_pairs` and `update_boxes`, lower is better, on one thread of
an AMD Ryzen 9 9950X3D at v4 with clang. At rest: stacks of 4 boxes on ground in pieces, awake.
Asleep, 100,000 take 0.7 ms. Flying: every body moves, none touch for long. -: not measured. The
figures are from [`physics-worlds`](../../benchmarks/simulation/README.md#many-bodies), one of the
simulations that `build.py simulate` runs.

The options also say how much larger the boxes are, and in how many steps a tree is rebuilt once its
boxes have grown too large or many bodies came one by one.

## Searches

Searches from one body or shape ask the world between steps, or in the middle of one. The shape
need not be a body:

```cpp
physics::body_filter solid;
solid.kinds = physics::body_kinds_static;

// is there room for another ball here?
geometric::shape place = geometric::make_sphere( vec3( 3, 0.6, 0 ), 0.5 );
bool room = physics::find_within( w, place, 0, physics::body_filter(), scratch ).count == 0;

// the ground under a point, at most 10 m away
geometric::shape      point = geometric::make_point( vec3( 3, 4, 0 ) );
physics::closest_body under = physics::find_closest( w, point, 10, solid );
fp64                  height = under.slot == physics::no_body ? 10 : under.d.distance;

// everything one body touches where it is now, found again
const col::slice<physics::contact_pair> touched =
  physics::find_contacts_of( w, b, o.contacts, arena, scratch );

// the first body that a shot hits, and where
const physics::ray_body shot =
  physics::cast_ray( w, muzzle, 200 * aim, physics::body_filter() );

// how far a character can walk before something is in the way
const geometric::shape_motion walk  = geometric::make_motion( character, vec3( 0.1, 0, 0 ) );
const physics::cast_body      ahead = physics::cast_shape( w, character, walk, solid );
fp64                          share = ahead.hit.time; // 1 when nothing is
```

`find_near` gives the bodies whose bounds come within a reach of the shape, `find_within` those that
are, `find_closest` the closest one and where, and `find_pairs_of` and `find_contacts_of` what
`find_pairs` and `find_contacts` would give for one body. `cast_ray` and `cast_shape` give the first
body that a ray or a moving shape meets, with the bodies standing still where they are. They all ask
the broad phase which bodies are close: 0.1 to 1 us at 10,000 bodies and little more at 100,000, on
the same processor. Without one each goes through all bodies, 25 to 60 us at 10,000. A ray of 50 m
among 10,000 bodies takes 1.1 us, a ball that goes as far 1.4 and a box that also turns 3.7; at
100,000 they take 1.5, 1.7 and 4.2, and a ray that has to try all of those 2,400. The broad phase
knows where the last step left the bodies, and of those added and removed since. If you moved a body
yourself, call `update_boxes` before you search; `step` needs no such call.

### While a step runs

The world must be left alone while it is stepped. What a game asks meanwhile, such as what a shot
hits, it can ask a still world: a copy of the poses, the shapes and the broad phase's trees, without
masses, joints or contacts. The first five searches take one in the place of a world, and give what
the world would have given when it was copied:

```cpp
physics::still_world still = physics::make_still_world( 1000, arena ); // as many as the world's

// each step
physics::step( w, nullptr, 1.0 / 60, o, scratch );
physics::copy_world( w, still );

// while the next one runs, from any thread
const physics::ray_body hit =
  physics::cast_ray( still, muzzle, 200 * aim, physics::body_filter() );
```

It has the poses to [draw between](#drawing) too, in `still.poses`, so a program that
keeps still worlds needs no `copy_poses`. Hulls are not copied: they must live for as long as a copy
has a body with them. What was found is acted on in the world, between
steps.

| Bodies | `copy_world` | `copy_poses` alone |
|---|---|---|
| 10,000 | 64 | 43 |
| 100,000 | 1,330 | - |

Legend: µs for all bodies on one thread, lower is better; clang, v4, on a Ryzen 9 9950X3D. -: not
measured. The searches themselves are as fast as in the world.

### From a body to the game's own data and back

Keep the `body_id` in the game's own struct, and the struct's index or address in the body's
`lasting_id`, a 64-bit number that nothing in here reads:

```cpp
crate.body = physics::add_body( w, shape, 600, scratch );
physics::find_body( w, crate.body )->lasting_id = crate_index;

// from a search to the game's data
if( hit.slot != physics::no_body ) {
  crates[still.poses.bodies[hit.slot].lasting_id].health -= 10;
}

// from the game's data to the body, in the still world or, between steps, in the world
const physics::body_pose *seen = physics::find_body( still, crate.body );
physics::body            *body = physics::find_body( w, crate.body ); // nullptr when it is gone
```

A body that is [stored](#storing-bodies) and comes back has a new id and the same `lasting_id`,
so write the new id into the struct then.

## Memory and copies

Bodies and joints take their memory once, in `make_world`: 1,527 bytes for each body there is room
for, 614 of them the broad phase's, and at most 633 for each joint. Contacts take 2,164 bytes each,
in two arenas by turns, with room for up to 5/4 of the pairs that the search is given. Those of
sleeping bodies take 2,240 in the third. There is no limit but the arenas' own, and nothing else may
push to those. AVBD's state takes 224 bytes more for each body, 320
for each joint and 512 for each contact, the contacts' again in three arenas of their own. The
scratch arena holds the most in the solver: about 1.3 KB per contact with the soft step and 2.7 KB
with AVBD. With several threads the contact search puts up to 2,048 contacts there too, and each
thread makes its manifolds in its own scratch arena. Each function's comment says what it takes.

A world can be moved but not copied. It points only into its arenas and at the hulls of
its shapes, so one in a `mem::region` can be dumped and restored if the hulls are there too. Pass
`physics::layout_fingerprint()` as the layout.

## Files

| File or folder | What it holds |
|---|---|
| `physics.h` | includes all the headers below |
| `world.h` | the world and its bodies, adding and removing them, `wake`, `move_origin` |
| `joints.h` | ball joints, hinges and springs, and their angles |
| `step.h` | `step`, which moves the world, and its options |
| `contacts.h` | `find_pairs` and `find_contacts` |
| `poses.h` | the bodies' poses copied out, and blended between two steps to be drawn |
| `still.h` | a whole world copied out, to be searched while the next step runs |
| `hits.h` | `find_hits`: what hit what in a step, and how hard |
| `seams.h` | keeps bodies from catching on seams in the ground |
| `soft_step.h` | the soft step solver |
| `avbd.h` | the AVBD solver and its state |
| `sleep.h` | islands, falling asleep and waking |
| `queries.h` | searches from one body or shape |
| `borders.h` | what happens at the borders of the loaded part |
| `storing.h` | bodies as bytes, saved and loaded |
| `grid.h` | a grid of cells round a focus |
| `broad_phase.h` | which bodies are close enough to compare |
| `layout.h` | `layout_fingerprint`, for a world in a region |
| `*.inl` | the headers' implementations |
| `helpers/` | the internals, namespace `styx::physics::helpers` |
