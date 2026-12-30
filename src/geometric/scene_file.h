#pragma once

#include "../collections/collections.h"
#include "../memory/memory.h"
#include "hull.h"
#include "manifold.h"
#include "shape.h"

namespace styx {
  namespace geometric {

    // A scene as text: shapes, marks drawn over them (dots, lines, arrows), contacts to show, and
    // optionally a camera and a sun, in frames. A simulation writes one to look at its setup in a
    // renderer, which reads it at run time; both directions are here, so the format is defined
    // in one place.
    //
    //   scene_file f;
    //   add_object( f, ground, vec3( 0.3, 0.28, 0.25 ), false );
    //   add_object( f, box, vec3( 0.9, 0.55, 0.1 ) );
    //   add_manifold( f, manifold( box, ground, scratch ) );
    //   const col::str text = write_scene_file( f, arena, scratch ); // then fwrite it
    //
    //   const scene_file_read_res r = read_scene_file( text, scratch );
    //
    // The library does no file I/O: the text is built in an arena and read from a slice.
    //
    // ---- The format ----
    //
    // Text, a line per item, its fields separated by spaces; blank lines and lines starting with
    // # are skipped. The first line is "styx-scene 1", the format's version. Numbers are written
    // as the shortest text that reads back exactly. Optional fields follow the required ones,
    // each a word and its numbers, in any order.
    //
    //   camera eye X Y Z target X Y Z fov DEGREES    where the picture is seen from: before the
    //                                                first frame line for every frame, after a
    //                                                frame line for that frame alone
    //   sun AZIMUTH ELEVATION                        degrees: azimuth round the vertical, 0
    //                                                behind the camera, 90 the picture's right;
    //                                                elevation above the horizon (once)
    //   frame                                        starts a frame; items before the first
    //                                                frame line are in frame 0
    //   title TEXT                                   the frame's title, the rest of the line
    //                                                (for a renderer to label it with)
    //
    //   KIND  PX PY PZ  QX QY QZ QW  RADIUS  SIZES...  [colour R G B] [noshadow]
    //                                                  [see_through | outline_only]
    //                                                a shape: its position, rotation (a quat),
    //                                                radius and the core's sizes, by kind:
    //     point                                        (none)
    //     segment       half_length
    //     rectangle     half_x half_z
    //     disc          disc_radius
    //     ellipse       radius_x radius_z
    //     box           half_x half_y half_z
    //     ellipsoid     radius_x radius_y radius_z
    //     cylinder      half_height disc_radius
    //     frustum       bottom_y top_y bottom_radius top_radius
    //     hull          ID                             a hull_data line's id
    //     polygon_hull  ID                             a polygon_hull_data line's id
    //   The colour is linear, 0 to 1; noshadow: it casts no shadow (a ground); see_through and
    //   outline_only: how a renderer draws it (scene_style).
    //
    //   hull_data ID COUNT X Y Z ...                 a hull's vertices, in its own space, under
    //   polygon_hull_data ID COUNT X Y Z ...         an id (a whole number) that shapes name;
    //                                                above the shapes that use it
    //
    //   dot X Y Z [colour R G B] [radius PIXELS]     a point
    //   line X Y Z X Y Z [colour R G B] [width PIXELS]
    //   arrow X Y Z X Y Z [colour R G B] [width PIXELS] [head PIXELS]
    //   contact A B                                  the contact of the frame's objects A and B
    //                                                (counted from 0), for the reader to find
    //
    // The sizes are the core's (shape_params), so a shape reads back exactly as written; a
    // frustum's are its core's bottom and top, not make_frustum's height. A hull is written once,
    // however many objects and frames use it: the writer gives each hull's data an id, in the
    // order the objects first use them, and writes them all before the first frame. The reader
    // rebuilds each from its vertices with no simplification (tolerance 0), which gives the same
    // hull, and the shapes naming it share it.
    //
    // A float hull (hull_dataf, polygon_hullf) is written as the double kind of its layout, its
    // points widened (exactly), so it reads back as a double hull rebuilt from those values.

    // How a renderer is to draw an object: solid, see-through (faint, so what is behind or
    // under it shows, such as the contacts under a shape seen through the ground), or only its
    // outline.
    enum scene_style : uint32 {
      scene_solid        = 0,
      scene_see_through  = 1,
      scene_outline_only = 2,
    };

    struct scene_object {
      shape       body;
      vec3        colour       = vec3( 0.7, 0.7, 0.7 ); // linear
      bool        casts_shadow = true;
      scene_style style        = scene_solid;
    };

    enum scene_mark_kind : uint32 {
      scene_dot   = 0,
      scene_line  = 1,
      scene_arrow = 2,
    };

    // A dot at from, or a line or arrow from from to to. Sizes are in pixels.
    struct scene_mark {
      scene_mark_kind kind;
      vec3            from;
      vec3            to;
      vec3            colour;
      fp64            size; // a dot's radius, a line's width
      fp64            head; // an arrow head's length; 0 for dots and lines
    };

    // Two objects of one frame whose contact the reader is to find and show.
    struct scene_contact {
      uint32 a;
      uint32 b;
    };

    struct scene_camera {
      bool set = false;
      vec3 eye;
      vec3 target;
      fp64 fov_degrees = 40; // vertical
    };

    // Where a frame's items start in the file's arrays; they run to the next frame's start.
    // The title is in the file's texts arena; empty when it has none. The camera is the frame's
    // own, when set, in place of the file's.
    struct scene_frame {
      uint32       first_object;
      uint32       first_mark;
      uint32       first_contact;
      col::str     title  = col::str();
      scene_camera camera = scene_camera();
    };

    struct scene_sun {
      bool set = false;
      fp64 azimuth;
      fp64 elevation;
    };

    // Default sizes and colours of the marks.
    constexpr fp64 scene_dot_radius  = 5;
    constexpr fp64 scene_line_width  = 2;
    constexpr fp64 scene_arrow_head  = 12;
    const vec3     scene_dot_colour  = vec3( 1, 0.85, 0.05 );
    const vec3     scene_line_colour = vec3( 0.95, 0.95, 0.95 );

    // The scene: every frame's items in one array per kind, in order, and the frames' starts.
    // Each array is an arena of its own that grows in place; hulls holds the hulls a reader
    // rebuilds. It can be moved, not copied. Frame 0 exists from the start.
    struct scene_file {
      mem::typed_growing_arena<scene_object>  objects;
      mem::typed_growing_arena<scene_mark>    marks;
      mem::typed_growing_arena<scene_contact> contacts;
      mem::typed_growing_arena<scene_frame>   frames;
      mem::growing_arena                      hulls;
      mem::growing_arena                      texts; // the frames' titles
      scene_camera                            camera;
      scene_sun                               sun;

      scene_file();
    };

    // One frame's items.
    struct scene_frame_items {
      col::slice<const scene_object>  objects;
      col::slice<const scene_mark>    marks;
      col::slice<const scene_contact> contacts;
      col::str                        title;  // empty when the frame has none
      scene_camera                    camera; // the frame's own, when set
    };
    uint32            frame_count( const scene_file &f );
    scene_frame_items frame_items( const scene_file &f, uint32 frame );

    // Building a scene. Each adds to the last frame; next_frame starts a new one. add_object
    // returns the object's index in its frame, for add_contact. A hull shape's data is borrowed:
    // it must outlive the writing. A combined shape is added a part at a time (part_of), and
    // stops through STYX_MEM_FAIL as a whole.
    uint32 add_object(
      scene_file &f, const shape &body, const vec3 &colour = vec3( 0.7, 0.7, 0.7 ),
      bool casts_shadow = true, scene_style style = scene_solid
    );
    void add_dot(
      scene_file &f, const vec3 &at, const vec3 &colour = scene_dot_colour,
      fp64 radius = scene_dot_radius
    );
    void add_line(
      scene_file &f, const vec3 &from, const vec3 &to, const vec3 &colour = scene_line_colour,
      fp64 width = scene_line_width
    );
    void add_arrow(
      scene_file &f, const vec3 &from, const vec3 &to, const vec3 &colour = scene_line_colour,
      fp64 width = scene_line_width, fp64 head = scene_arrow_head
    );
    void add_contact( scene_file &f, uint32 a, uint32 b );
    // A manifold's points, each a dot halfway between the shapes' surfaces, and an arrow along
    // the normal from it, normal_length long (world units).
    void add_manifold(
      scene_file &f, const manifold_res &m, fp64 normal_length = 0.35,
      const vec3 &dot_colour = scene_dot_colour, const vec3 &normal_colour = scene_line_colour
    );
    void set_camera( scene_file &f, const vec3 &eye, const vec3 &target, fp64 fov_degrees = 40 );
    // The last frame's own camera, for it alone (a close-up in a sheet of frames).
    void set_frame_camera(
      scene_file &f, const vec3 &eye, const vec3 &target, fp64 fov_degrees = 40
    );
    void set_sun( scene_file &f, fp64 azimuth, fp64 elevation );
    void next_frame( scene_file &f );
    // The last frame's title, copied into the file; a line break in it becomes a space, so it
    // stays one line of the text.
    void set_title( scene_file &f, col::str_slice title );

    // The scene as text, in the arena. Hull vertices are written from the hulls' data. Memory:
    // the text, at most 25 bytes and a space per number; it is built by doubling, so up to twice
    // that while building, the unused part given back when the text is the arena's last push.
    // scratch holds the hulls' ids (a hash map, about 40 bytes per hull), given back before
    // returning; it must not be a.
    col::str write_scene_file( const scene_file &f, mem::arena_ref a, mem::arena_ref scratch );

    // The scene read from text. On an error, line is the line it is on (counted from 1) and
    // error says what is wrong; the scene then holds what was read before it. Memory: the scene's
    // own arenas grow with its items; a hull's data goes to the scene's hulls arena, as
    // make_hull_data's to its out (make_polygon_hull's for a polygon_hull). scratch gets the
    // hulls' ids (about 40 bytes per hull), a vec3 per hull vertex and make_hull_data's scratch,
    // all given back before returning.
    struct scene_file_read_res {
      scene_file  file;
      const char *error = nullptr;
      uint32      line  = 0;
    };
    scene_file_read_res read_scene_file( col::str_slice text, mem::arena_ref scratch );

  } // namespace geometric
} // namespace styx

#include "scene_file.inl"
