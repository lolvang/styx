# Drawing shapes

This page covers the two ways to see what the geometry does: triangle meshes of single shapes, for
a program's own debug drawing (`debug_mesh.h`), and whole scenes written as text for a separate
renderer (`scene_file.h`). Back to [the geometric layer](README.md).

## Debug meshes

`make_debug_mesh` turns a shape's core into a triangle mesh for drawing, in the core's own space
(draw it with the placed shape's position and rotation). Positions and normals are float, the
mesh goes to one arena and the work memory to another; passing the same arena for both fails
through `STYX_MEM_FAIL`, and all the work memory is given back before it returns.

```cpp
struct debug_mesh {
  col::slice<vec3f>  positions;
  col::slice<vec3f>  normals; // length 1, one per position
  col::slice<uint32> indices; // three per triangle, counter-clockwise seen from outside
};

debug_mesh make_debug_mesh( const shape_core &core, fp64 max_error, mem::arena_ref out,
                            mem::arena_ref scratch, uint32 max_triangles = 1 << 16 );
```

An unrounded hull with faces needs no sampling: its mesh is its faces, each as a fan with the face's
normal. Every other mesh comes from the support function alone. The vertices of a sphere mesh are
directions, each maps to the shape's furthest point in it, and the sphere's triangles are kept.
Points that land on the same spot are merged, which collapses a box's corner regions onto its faces,
and triangles that collapse are dropped. Smooth parts get the sampling direction as their normal. At
sharp points (edges, corners, flat faces, rims) a triangle's corner gets the mean of the normals of
the triangles there within 30 degrees of its own, weighted by their angles: a box's faces keep their
own normals, and the side of a cylinder or cone, whose points all lie on its two sharp rims, is
shaded smooth round the axis.

The sphere is refined evenly until every edge is within the error of the shape. Most kinds start
from an octahedron. Segments, discs, ellipses, cylinders and frustums use a latitude and longitude
grid round their axis instead: on a sphere whose rings don't line up, every direction above a flat
face lands on its curved rim and the triangles there would overlap. On the grid the rim's resolution
is the number of azimuths, and an unrounded cap comes out as one fan. The mesh is bit-identical
across the levels of one FMA family.

With T the triangle budget (at least 128), `out` gets at most 84 · T + 256 bytes, about 28
bytes per triangle in practice. `scratch` needs about 22 KB at least, then up to about 165
bytes per triangle of T when the error drives refinement to the budget. An unrounded hull's mesh
takes at most 36 bytes per entry of its face lists, plus 256.

## Scene files

A scene file is a scene as text, for looking at a simulation's setup in a renderer: its shapes
with a colour each, marks drawn over them (dots, lines and arrows, such as a manifold's points
and normal), contacts for the renderer to find, and optionally a camera and a sun, in frames.
The simulation builds a `scene_file` and writes it, the renderer reads it at run time, so a new
setup needs no rebuild of the renderer. Both directions are in styx so the format is defined in
one place. The library does no file I/O: the text is built in an arena and read from a slice.

```cpp
scene_file f; // frame 0 exists from the start
uint32 add_object( scene_file &f, const shape &body, const vec3 &colour = vec3( 0.7, 0.7, 0.7 ),
                   bool casts_shadow = true, scene_style style = scene_solid );
                   // the object's index in its frame; style: scene_solid, scene_see_through,
                   // scene_outline_only
void add_dot( scene_file &f, const vec3 &at, ... );           // colour, radius in pixels
void add_line( scene_file &f, const vec3 &from, const vec3 &to, ... );   // colour, width
void add_arrow( scene_file &f, const vec3 &from, const vec3 &to, ... );  // colour, width, head
void add_contact( scene_file &f, uint32 a, uint32 b ); // objects of the frame, for the reader
void add_manifold( scene_file &f, const manifold_res &m, fp64 normal_length = 0.35, ... );
void set_camera( scene_file &f, const vec3 &eye, const vec3 &target, fp64 fov_degrees = 40 );
void set_frame_camera( scene_file &f, const vec3 &eye, const vec3 &target, fp64 fov_degrees = 40 );
void set_sun( scene_file &f, fp64 azimuth, fp64 elevation ); // degrees, 0 behind the camera
void next_frame( scene_file &f );
void set_title( scene_file &f, col::str_slice title ); // the last frame's, for a label

col::str write_scene_file( const scene_file &f, mem::arena_ref a, mem::arena_ref scratch );
scene_file_read_res read_scene_file( col::str_slice text, mem::arena_ref scratch );
                                    // { file, error (null when it read), line }
scene_frame_items frame_items( const scene_file &f, uint32 frame ); // the frame's slices
```

The format is a line per item, its fields separated by spaces; blank lines and lines starting
with `#` are skipped, and the first line is `styx-scene 1`, the format's version. Numbers are
written as the shortest text that reads back exactly, so a scene reads back as it was written.
Optional fields follow the required ones, a word and its numbers each, in any order; left out,
they take their defaults.

```
styx-scene 1
camera eye 0 3.4 7 target 0 0.2 -0.4 fov 40
sun -70 40
frame
title the library's manifold
box 0 -0.25 -1  0 0 0 1  0  7 0.25 4  colour 0.3 0.28 0.25 noshadow
point -3.2 0.5 0.6  0 0 0 1  0.5  colour 0.8 0.18 0.12
hull_data 0  4  0 0 0  1 0 0  0 1 0  0 0 1
hull 2 0.5 0  0 0 0 1  0  0  colour 0.6 0.25 0.7
dot -3.2 0 0.6 colour 1 0.85 0.05 radius 5
arrow -3.2 0 0.6 -3.2 0.35 0.6 colour 0.95 0.95 0.95 width 2 head 12
contact 1 0
```

A shape's line is its kind, then its position, rotation (a quaternion, x y z w), radius and the
core's sizes (`shape_params`), so the sizes are the core's and not the `make_*` call's: a sphere
is a `point` with a radius, and a frustum's sizes are its core's bottom and top. `scene_file.h`
lists every kind's sizes.

A hull's vertices take about 60 bytes each as text, so a hull is written once however many
objects and frames use it: a `hull_data` (or `polygon_hull_data`) line gives its vertices under
an id, and a `hull` shape's only size is that id. The writer numbers the hulls in the order the
objects first use them and writes them all before the first frame; the reader rebuilds each
once, with no simplification, which gives the same hull, and the shapes naming it share it.

A `frame` line starts a frame; items before the first one are in frame 0. A `title` line gives
the frame a title, the rest of the line, for a renderer to label the frame with. A `camera`
line before the first frame line is every frame's; after a frame line it is that frame's alone,
for a close-up in a sheet of frames. A shape's `see_through` or `outline_only` asks the renderer
to draw it faint or as its outline only, so a ground can stay in a picture of the contacts
under the shapes on it. A renderer may draw a
sequence as separate pictures or tile them. Binary versions can come later if text proves too
slow or large.
