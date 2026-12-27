# Bodies that leave the world and come back

A world too big for memory keeps only the part near the player loaded. What must be stored about a
body so that it can come back without harm? A stored contact takes 2.3 KB with what AVBD remembers
of it, several times the body itself, so the question is mostly whether contacts can be left out.

```
python build.py explore streaming
python build.py explore streaming sleeping heap
python build.py explore streaming moving
```

It runs in about ten seconds on 16 threads.

## Sleeping piles

Six kinds of pile are built and simulated until they sleep: stacks of ten boxes, a pyramid, a brick
house, a heap of boxes and rocks, boards that lean on a wall, and a heap of jointed figures. All
bodies are then taken out of the world and put back asleep, in one of these ways:

- **never left**: nothing is done, to compare with
- **no contacts**: bodies and joints only, in the same slots or in others
- **contacts found on arrival**: the same, and one search for contacts as they come
- **and impulses stored**: the same, and each contact gets back the impulse that it had
- **AVBD's memory lost**: nothing left, but AVBD starts from the impulses, as after another solver

Then all are woken, or one of the lowest is, or a ball falls on them, or one of the lowest is taken
away. Six runs of each, with other places at the start.

### Without contacts, what rests on a removed body hangs in the air

A body that is removed wakes what it touched. It knows that from the contacts, also those of
sleeping bodies. Without them nothing wakes: with a box taken from a stack, the nine others stay
where they are, in the air. Finding the contacts on arrival is enough to set that right.

### The impulses are worth storing

The bodies' highest speed after all are woken:

| all woken | solver | never left | no contacts | found on arrival | and impulses |
|---|---|---:|---:|---:|---:|
| stacks of 10 | soft | 0.001 | 0.030 | 0.030 | 0.001 |
| pyramid | soft | 0.000 | 0.017 | 0.017 | 0.001 |
| brick house | soft | 0.001 | 0.033 | 0.033 | 0.001 |
| heap | soft | 0.087 | 0.087 | 0.087 | 0.087 |
| figures | soft | 0.007 | 0.022 | 0.022 | 0.022 |
| stacks of 10 | AVBD | 0.022 | 0.173 | 0.161 | 0.037 |
| pyramid | AVBD | 0.003 | 0.224 | 0.156 | 0.027 |
| brick house | AVBD | 0.004 | 0.321 | 0.183 | 0.028 |
| heap | AVBD | 0.070 | 1.117 | 0.718 | 0.176 |
| figures | AVBD | 0.036 | 0.294 | 0.131 | 0.130 |

Legend: m/s, the highest of any body in six runs over 4 s, clang at v4. Lower is better.

The soft step hardly needs them: without contacts nothing in the first three moves more than 0.1 mm.
AVBD gives a pile that starts from nothing a kick. Stacks and walls still stay within 3 mm, but in
the heap a body rolled half a metre, and the heap took 3 s to sleep again instead of 0.6. With the
impulses the furthest went 45 mm.

They are few numbers: four along the normal, three of friction, one of twist and three of rolling
resistance, 44 bytes as floats. The rest of the contact is found anew.

They don't help everywhere. A heap of which one body is woken is quiet in all ways, and there one
run with the impulses had a body go 163 mm under the soft step.

### Hit by a ball

After a hit the piles that came back move about as far as those that never left, in all ways, but
for the heap under AVBD: 2.7 mm on average if it never left, 6.3 without contacts, 4.8 with contacts
found on arrival and 3.7 with the impulses.

At first the figures did not: under AVBD they moved three times as far, at up to 12 m/s. The fault
was in the library, in how a joint starts from another solver's impulses. Its limits got the same
high stiffness as the point that holds the bodies together, 100 times the bodies' mass over the step
squared, where joints that have been running have about 0.5. They now start at 1.

### Other slots do no harm

Bodies that come back in other slots than they had move as far as those in the same ones. The bits
differ, as the solvers go through the bodies in another order.

## Bodies that move

Sliding boxes, rolling balls, sliding stacks, and heaps and figures in the middle of a fall are
taken out and put back at once, at full speed, without contacts. They are compared with the same
scene in which nothing was done.

There is no jolt. The energy never rises by more than 0.02 % in a step, and after the first step it
is within 0.6 % of the other scene's. Boxes and balls end within 0.11 mm of it after a second, and
sliding stacks within 8 cm. Heaps and figures end elsewhere, as they do after any small change.
