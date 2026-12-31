# Scenes

Thirteen larger scenes on the physics layer, each run by the soft step and by AVBD, and by both
again with fine steps of 1/960 s to compare with. They are there to look at: a page plays the runs
side by side.

Everything goes through the library as a caller would use it, with the default options, but that
AVBD's fine run never stops its iterations early. The solver exploration's scenes are small and ask
one question each; these mix joints, motors, many shapes and sleeping bodies.

```
python explorations/scenes/playback.py
```

This records every scene and writes `build/scenes.html`, one file that opens in any browser. It takes
four to six minutes. `--only hills,bridge` records just those and keeps the rest, `--clock` takes the
times again, and `--page` writes the page from the last recording. `--threads 8` gives the steps a
[pool](../../src/threads/README.md) of 8 threads, for the times each tied to a core of its own. Take
no more than the computer has cores. The motion is the same to the bit, only the times differ.

```
python build.py explore scenes
python build.py explore scenes wrecking mixer
python build.py explore scenes threads=8 cores
```

This prints a table instead: what each part of a step took, the widest joint gap, the deepest overlap
and the scene's count.

```
python build.py explore scenes trees
```

This prints how good the broad phase's [trees of boxes](../../src/geometric/README.md) are in each
scene: how full the nodes are, and how many of them a search visits. The motion doesn't depend on
the trees, so the figures have no noise, and small scenes tell as much as large ones.

Visits are what to compare two ways of making the trees by. The load says why one is better, but
fuller nodes can also have larger boxes that are visited more. With another size of nodes a visit
costs something else, so then only times will do.

## The ladder

A game that has too little time for its steps gives up quality: fewer passes over the contacts, then
longer steps. A solver that converges with the default options may not do so then, and a change that
is better with the defaults, such as a stiffer joint, can make it fail badly there.

```
python explorations/scenes/ladder.py
```

So this runs every scene on each rung of such a ladder, with the working tree's `src/` and with the
last commit's, and compares them. Do it for every change to how a solver works.

| Solver | Rungs, passes at steps a second |
|---|---|
| Soft step, by its substeps | 22, 16 and 11 at 60, 22 at 45, then 22, 16 and 11 at 30 |
| AVBD, by its iterations | 6 at 60, 45, 30 and 20, and 3 at 60 |

AVBD's 3 iterations are fewer than a game should take, as piles then don't come to rest. They are
there to show early what breaks when it doesn't converge.

It tells failures and quality apart. Failures are scenes that blow up, bodies flung off, steps that
gave bodies energy, also when the energy cap took it back, and joints torn apart. A change must not
cause more of them on any rung. Quality is the joints' gaps, the overlaps and how things come to
rest. It should get better everywhere, but a little worse on a low rung can be worth it.

Failures are rare, and each scene has only five starts. Before believing a few more or fewer, run
that scene and rung with many:

```
python explorations/scenes/ladder.py --only stairs --rungs 10 --starts 200
```

The scene `hanging` always has some steps that seem to give energy. The hose there falls on the
limits of its joints, which stop it and then spring back, and the check knows only of speeds and not
of what a joint has stored. Only more of them than before means something.

## The scenes

| Name | Moving bodies | What happens |
|---|---:|---|
| `wrecking` | 332 | an iron ball of 24 tonnes on a chain swings into a brick house of two storeys |
| `dominoes` | 320 | two spirals of dominoes fall towards ten pins each |
| `hills` | 55 | three sprung trucks, two with crates, drive over hills of 1408 static hulls |
| `bridge` | 70 | two trucks with plows cross a hanging bridge of planks with crates on it |
| `hanging` | 191 | what joints hold: a heavy ball, a loaded shelf, a mobile and more, on chains |
| `landslide` | 549 | 500 rocks and balls slide down between posts, into a wall of crates |
| `stairs` | 250 | 20 figures of 11 capsules and balls fall down a flight of stairs, and balls and cubes bounce after them |
| `dance` | 37 | two of the same figures waltz, jump and lift, pulled by springs after scripted points |
| `mixer` | 241 | a column of blocks and rocks falls on a cross that spins above an open floor |
| `rubble` | 600 | a thick, slowly turning disc of rocks gathers into clumps by its own gravity |
| `pyramid` | 1,015 | a pyramid of boxes settles and falls asleep, and is then blown up from inside |
| `furniture` | 160 | tables, corners, bowls and cracked blocks fall in a heap with balls, and are blown up |
| `journey` | 489 | a ball rolls round a loop wider than what is in memory, through walls and heaps |

A truck's chassis, bed, cab and plow are one body of several parts, and so is the mixer's cross. A
body has one friction, so the trucks with plows are smooth all over; the sides of the bed keep the
crates in.

The trucks' wheels and the mixer's cross are driven by motors on their hinges. The library has no
gravity between bodies, so in `rubble` the scene does that between the steps, by changing
velocities: every body pulls every other, summed directly.

In `wrecking` the ball hits once. As it first swings back, the hook that it hangs from is drawn away
from the house at about the same pace. Otherwise it would swing into the rubble every six seconds and
wake it, and the time a run takes would say more about that than about the solver.

`hanging` has one of each thing that joints can do, under a frame: a ball 250 times as heavy as the
links of its chain, a shelf with crates on four chains, a chain drawn out nearly level that a heavy
crate falls on, a mobile whose chains branch, a carousel on a motor, plates on hinges that fold only
so far, a ring of links on a crate on a spring, and a stiff hose of ball joints with limits and
friction. Its count is how far the two sides of all 183 joints are apart, in all.

In `dance` only seven points of each figure are scripted (`dance.h`): the ends of the hips, the head,
the hands and the feet. A spring pulls each of them after its point, and the joints find where the
elbows, knees, chest and shoulders go, within the limits of a body. So the joints do the work of
inverse kinematics.

Where the two hold each other, a spring joins them, and the script lets go of the hand that is led.
It then goes where the partner takes it.

The strings' other ends are moved between the steps. A spring's damping doesn't know that they move,
so the points go 40 ms ahead to make up for it. They must also stay within reach: an arm that is
pulled further locks straight and then swings through.

A leg that carries is all but straight, as it is in people, so the hips go as high as the feet on
the floor let them. In a jump the legs push from a crouch until they are straight, and are nearly
straight again as they touch the floor. From there they fold to brake the fall, the more the faster
it is. In the leaps the arms swing along: back in the crouch, up with the push, and out to land.

In the jumps and leaps the strings let go. Motors in the figures' joints then drive them to the pose
that the script's points ask for (`limbs.h`), and the dancers push off from the floor with their
hips and knees, up to 750 N m each alone and 900 together. How high they get is up to the legs, the
solver and gravity. Together they jump higher and swing half around each other, held only by their
hands.

Their feet are round ends without ankles, which can't balance a body or give it a spin. So the scene
helps while they are on the floor: a level push and a torque keep the dancer upright, and brake what
spin is left after a landing. As the feet leave the floor it also sets the level speed and the spin
that will take the dancer to where the script lands, and stops any tumbling. None of this lifts
them, and in the air nothing acts on them but gravity and the partner's hands.

In `pyramid` the boxes start with 2 cm between the rows and some more to the sides, so they have to
come to rest before they can sleep. The blast is the scene's own: it wakes every box and gives it a
speed away from a point low inside, less the further off it is.

In `furniture` all but the balls are bodies of several parts (`parts.h`), 2,320 in all: tables of
five boxes, corners of two, bowls of 48 tiles, and blocks broken into 48 pieces that fill them. They
land on each other's legs and in each other's bowls. The balls bounce and have nothing that brakes
their rolling, so some roll on in their bowls or over the floor and stay awake for long.

Two scenes have things that bounce: the balls in `furniture`, and the balls and cubes in `stairs`,
which spin as well and keep 0.8 of their speed.

In `journey` only a part of the world is in memory: 5 x 5 cells of 6 m round the ball, of a world 72
m across (`grid.h`). What the ball leaves behind is stored as bytes and removed, and comes back when
the ball does. On its second lap it meets what it knocked over on the first.

The view goes along with the ball, and an orange line is the edge of what is loaded. What is outside
is drawn faintly where it was last. What reaches over the edge is frozen and drawn light blue: it
stands still, and goes on with the speed that it had once the edge has moved past it. `roaming.h`
has the store, and shows what a caller of the grid has to do.

## How far each scene gets

Each scene has a count that says how far it has got, to compare the runs by: bricks moved by more
than 0.5 m, dominoes and pins fallen, how far the trucks have driven, rocks and figures at the
bottom, how far the blocks lie from the cross and the boxes or furniture from the blast, how far the
dancers are from their moves, how far joints have opened, clumps of five rocks or more, and things
moved by more than 0.5 m, in memory or not. The clumps first grow in number and then fall, as they
swallow each other. The dancers' count rises in the jumps, where they only aim for the script's
points.

The page draws the count over the graph of times, with the same solver's fine run dashed beside it.
Where the two part, the steps are too long. Under a fine run the dashed line is the other solver's.
Where those part, one of the solvers is wrong, whatever its steps, or it is chance.

One run is one sample. In the landslide the crates knocked over at the bottom went from 7 to 23
between two soft step runs whose rocks started with slightly different speeds, so small differences
say nothing.

## Whether what sleeps would stay

After its last frame every run wakes everything and goes on for a second without sleep. The table,
the page and `playback.py` say how many of the bodies that slept then went further than 10 mm, and
the furthest way. A body that slept with nothing below it falls, so this finds faults in the rules
for sleeping, whichever change they came from.

Something may also hit a sleeper in that second. `playback.py` therefore only says to look at a run
where one went further than 100 mm.

## The recording

The motion and the times come from separate runs. The scenes' motion is recorded several at a time;
the times are taken one scene after another, so that they don't slow each other down.

A recording is lines of text with binary frames between them; the comments in `main.cpp` have the
format. A frame holds each body's position in mm, its rotation in 1/10000, and whether it is awake,
asleep or gone. Each number is stored less its straight course from the two frames before, which is
mostly 0 and packs well.

## The page

Drag to turn, drag with shift held to move, and use the wheel to zoom; all runs share one view.
Maximize shows one run alone, and the same button brings the others back. Sleeping bodies are paler.

Save video writes the whole run to an MP4 file, with the view, speed and panels as they are then.
Numbers in video writes each run's numbers above its picture.

The graph under each run shows what every frame's step took, and a click in it goes there.

The scenes are chaotic, so after a while no two runs agree. A fine run is only one way that it
could have gone.
