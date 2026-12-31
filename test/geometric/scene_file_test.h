#pragma once

namespace styx {
  namespace scene_file_test {
    using namespace geometric;

    inline bool same( const vec3 &a, const vec3 &b ) {
      return a.x == b.x && a.y == b.y && a.z == b.z;
    }

    inline bool same_support( const shape &a, const shape &b ) {
      const vec3 directions[6] = { vec3( 1, 0.2, 0.1 ),  vec3( -0.3, 1, 0.4 ),
                                   vec3( 0.5, -0.7, 1 ), vec3( -1, -0.1, 0.3 ),
                                   vec3( 0.2, 0.9, -1 ), vec3( -0.6, -1, -0.8 ) };
      for( int i = 0; i < 6; ++i ) {
        if( !same( support( a, directions[i] ), support( b, directions[i] ) ) ) {
          return false;
        }
      }
      return true;
    }

    TEST_CASE( "scene_file: every shape kind, marks, frames, camera and sun read back exactly" ) {
      mem::growing_arena  a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena  scratch( 1 << 20, 1 << 20, 1 << 28 );
      const quat          turned     = norm( quat( 0.1, 0.7, -0.2, 0.6 ) );
      const vec3          corners[8] = { vec3( -1, -1, -1 ), vec3( 1, -1, -1 ), vec3( -1, 1, -1 ),
                                         vec3( 1, 1, -1 ),   vec3( -1, -1, 1 ), vec3( 1, -1, 1 ),
                                         vec3( -1, 1, 1 ),   vec3( 1, 1, 1.3 ) };
      const hull_data    *hull       = make_hull_data( corners, 8, a, scratch ).hull;
      const polygon_hull *polygon    = make_polygon_hull( corners, 8, a, scratch ).hull;

      const shape shapes[12] = {
        make_point( vec3( 0.1, 0.2, 0.3 ) ),
        make_sphere( vec3( 1.0 / 3, 0, 0 ), 0.5 ),
        make_segment( vec3( 0, 1, 0 ), turned, 0.7, 0.3 ),
        make_rectangle( vec3( 0, 2, 0 ), turned, 0.4, 0.6, 0.05 ),
        make_disc( vec3( 0, 3, 0 ), turned, 0.8, 0.1 ),
        make_ellipse( vec3( 0, 4, 0 ), turned, 0.8, 0.3 ),
        make_box( vec3( 0, 5, 0 ), turned, vec3( 0.5, 0.25, 0.125 ), 0.01 ),
        make_ellipsoid( vec3( 0, 6, 0 ), turned, vec3( 0.3, 0.4, 0.5 ) ),
        make_cylinder( vec3( 0, 7, 0 ), turned, 0.5, 0.4 ),
        make_frustum( vec3( 0, 8, 0 ), turned, 1.1, 0.5, 0 ),
        make_hull( vec3( 0, 9, 0 ), turned, hull, 0.02 ),
        make_hull( vec3( 0, 10, 0 ), turned, polygon ),
      };

      scene_file f;
      set_camera( f, vec3( 0, 3.4, 7 ), vec3( 0, 0.2, -0.4 ), 35 );
      set_sun( f, -70, 40 );
      for( int i = 0; i < 12; ++i ) {
        add_object( f, shapes[i], vec3( 0.1 * i, 0.5, 1 ), i != 3, scene_style( i % 3 ) );
      }
      add_dot( f, vec3( 1, 2, 3 ) );
      add_line( f, vec3( 0, 0, 0 ), vec3( 1, 1, 1 ), vec3( 1, 0, 0 ), 3 );
      add_contact( f, 0, 1 );
      set_title( f, "the library's manifold\nsecond line" );
      next_frame( f );
      set_frame_camera( f, vec3( 1, 2, 3 ), vec3( 0, 0.5, 0 ), 25 );
      const uint32 index = add_object( f, shapes[6] );
      CHECK( index == 0 );
      add_object( f, shapes[10] ); // the hulls again: written once all the same
      add_object( f, make_hull( vec3( 2, 0, 0 ), quat( 0, 0, 0, 1 ), hull ) );
      add_object( f, shapes[11] );
      add_arrow( f, vec3( 0, 0, 0 ), vec3( 0, 1, 0 ), scene_line_colour, 2, 20 );

      const col::str text = write_scene_file( f, a, scratch );
      // Each hull once, before the frames: hull_data and polygon_hull_data both contain
      // "hull_data", so the text has it exactly twice.
      const usize first_hull = col::find( text, "hull_data" );
      const usize second_hull =
        first_hull + 1 + col::find( col::drop( text, first_hull + 1 ), "hull_data" );
      CHECK( col::find( text, "hull_data 0 8 " ) != text.size );
      CHECK( col::find( text, "polygon_hull_data 1 8 " ) != text.size );
      CHECK(
        col::find( col::drop( text, second_hull + 1 ), "hull_data" ) == text.size - second_hull - 1
      );
      const scene_file_read_res r = read_scene_file( text, scratch );
      INFO( text.data );
      REQUIRE( r.error == nullptr );
      const scene_file &g = r.file;
      CHECK( g.camera.set );
      CHECK( same( g.camera.eye, f.camera.eye ) );
      CHECK( same( g.camera.target, f.camera.target ) );
      CHECK( g.camera.fov_degrees == 35 );
      CHECK( g.sun.set );
      CHECK( g.sun.azimuth == -70 );
      CHECK( g.sun.elevation == 40 );
      REQUIRE( frame_count( g ) == 2 );

      const scene_frame_items first = frame_items( g, 0 );
      REQUIRE( first.objects.count == 12 );
      for( int i = 0; i < 12; ++i ) {
        const shape &s = first.objects[i].body;
        CHECK( s.core.type == shapes[i].core.type );
        CHECK( same( s.position, shapes[i].position ) );
        CHECK( s.rotation.x == shapes[i].rotation.x );
        CHECK( s.rotation.w == shapes[i].rotation.w );
        CHECK( s.core.radius == shapes[i].core.radius );
        CHECK( same_support( s, shapes[i] ) );
        // every parameter, the ellipse's and ellipsoid's derived measures included (a hull's
        // is a pointer to the hull read back)
        if( s.core.type != shape_hull && s.core.type != shape_polygon_hull ) {
          for( int k = 0; k < 5; ++k ) {
            CHECK( s.core.params.values[k] == shapes[i].core.params.values[k] );
          }
        }
        CHECK( same( first.objects[i].colour, vec3( 0.1 * i, 0.5, 1 ) ) );
        CHECK( first.objects[i].casts_shadow == ( i != 3 ) );
        CHECK( first.objects[i].style == scene_style( i % 3 ) );
      }
      REQUIRE( first.marks.count == 2 );
      CHECK( first.marks[0].kind == scene_dot );
      CHECK( same( first.marks[0].from, vec3( 1, 2, 3 ) ) );
      CHECK( first.marks[0].size == scene_dot_radius );
      CHECK( first.marks[1].kind == scene_line );
      CHECK( same( first.marks[1].to, vec3( 1, 1, 1 ) ) );
      CHECK( first.marks[1].size == 3 );
      REQUIRE( first.contacts.count == 1 );
      CHECK( first.contacts[0].b == 1 );

      CHECK( first.title == col::str_slice( "the library's manifold second line" ) );
      const scene_frame_items second = frame_items( g, 1 );
      CHECK( second.title.size == 0 );
      CHECK( !first.camera.set );
      CHECK( second.camera.set );
      CHECK( same( second.camera.eye, vec3( 1, 2, 3 ) ) );
      CHECK( second.camera.fov_degrees == 25 );
      CHECK( same( g.camera.eye, f.camera.eye ) ); // the file's camera stays the file's

      // One frame with its own camera reads back as the frame's, not the file's.
      scene_file one;
      set_frame_camera( one, vec3( 4, 5, 6 ), vec3( 0, 0, 0 ) );
      const scene_file_read_res r1 =
        read_scene_file( write_scene_file( one, a, scratch ), scratch );
      REQUIRE( r1.error == nullptr );
      CHECK( !r1.file.camera.set );
      CHECK( frame_items( r1.file, 0 ).camera.set );
      REQUIRE( second.objects.count == 4 );
      const geometric::hull_data    *read_hull = first.objects[10].body.core.params.hull.data;
      const geometric::polygon_hull *read_polygon =
        first.objects[11].body.core.params.polygon_hull.data;
      CHECK( second.objects[1].body.core.params.hull.data == read_hull );
      CHECK( second.objects[2].body.core.params.hull.data == read_hull );
      CHECK( second.objects[3].body.core.params.polygon_hull.data == read_polygon );
      CHECK( same_support(
        second.objects[2].body, make_hull( vec3( 2, 0, 0 ), quat( 0, 0, 0, 1 ), hull )
      ) );
      CHECK( second.contacts.count == 0 );
      REQUIRE( second.marks.count == 1 );
      CHECK( second.marks[0].kind == scene_arrow );
      CHECK( second.marks[0].head == 20 );
    }

    TEST_CASE( "scene_file: defaults, comments and a written manifold" ) {
      mem::growing_arena        scratch( 1 << 20, 1 << 20, 1 << 28 );
      const char               *text = "# a hand-written scene\n"
                                       "styx-scene 1\n"
                                       "\n"
                                       "box 0 -0.25 0  0 0 0 1  0  2 0.25 2  noshadow\n"
                                       "  sphere_is_not_a_kind_so_point 0 0.5 0  0 0 0 1  0.5\n";
      const scene_file_read_res bad  = read_scene_file( text, scratch );
      CHECK( bad.error != nullptr );
      CHECK( bad.line == 5 );
      CHECK( bad.file.objects.count() == 1 );

      const scene_file_read_res r = read_scene_file(
        "styx-scene 1\npoint 0 0.5 0  0 0 0 1  0.5\ndot 1 2 3\narrow 0 0 0 0 1 0\n", scratch
      );
      REQUIRE( r.error == nullptr );
      CHECK( !r.file.camera.set );
      CHECK( r.file.objects[0].casts_shadow );
      CHECK( r.file.marks[0].colour.y == scene_dot_colour.y );
      CHECK( r.file.marks[1].head == scene_arrow_head );

      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      const shape ground = make_box( vec3( 0, -0.25, 0 ), quat( 0, 0, 0, 1 ), vec3( 2, 0.25, 2 ) );
      const shape cube =
        make_box( vec3( 0, 0.24, 0 ), quat( 0, 0, 0, 1 ), vec3( 0.25, 0.25, 0.25 ) );
      scene_file f;
      add_manifold( f, convex_manifold( cube, ground, scratch ) );
      CHECK( f.marks.count() == 8 ); // 4 points, each an arrow and a dot
    }

    TEST_CASE( "scene_file: errors name the line" ) {
      mem::growing_arena scratch( 1 << 20, 1 << 20, 1 << 28 );
      CHECK( read_scene_file( "", scratch ).error != nullptr );
      CHECK( read_scene_file( "styx-scene 2\n", scratch ).line == 1 );
      CHECK( read_scene_file( "styx-scene 1\nbox 0 0 0 0 0 0 1 0 1 1\n", scratch ).line == 2 );
      CHECK( read_scene_file( "styx-scene 1\nbox 0 0 0 0 0 0 1 0 1 1 1 2\n", scratch ).line == 2 );
      CHECK( read_scene_file( "styx-scene 1\ndot 0 0 0 width 2\n", scratch ).error != nullptr );
      CHECK( read_scene_file( "styx-scene 1\nhull 0 0 0 0 0 0 1 0 0\n", scratch ).line == 2 );
      CHECK( read_scene_file( "styx-scene 1\nhull_data 0 0\n", scratch ).line == 2 );
      const char *twice = "styx-scene 1\nhull_data 3 1 0 0 0\nhull_data 3 1 0 0 0\n";
      CHECK( read_scene_file( twice, scratch ).line == 3 );
      const char *wrong = "styx-scene 1\npolygon_hull_data 0 1 0 0 0\nhull 0 0 0 0 0 0 1 0 0\n";
      CHECK( read_scene_file( wrong, scratch ).line == 3 );
    }

    // A camera without an eye or a target isn't one: there is nothing to give for it.
    TEST_CASE( "scene_file: a camera needs an eye and a target" ) {
      mem::growing_arena scratch( 1 << 20, 1 << 20, 1 << 28 );
      const char        *bad[3] =
        { "styx-scene 1\ncamera fov 30\n", "styx-scene 1\ncamera eye 1 2 3\n",
          "styx-scene 1\nframe\ncamera target 1 2 3 fov 30\n" };
      for( int i = 0; i < 3; ++i ) {
        INFO( bad[i] );
        CHECK( read_scene_file( bad[i], scratch ).error != nullptr );
      }
      const scene_file_read_res r =
        read_scene_file( "styx-scene 1\ncamera target 1 2 3 eye 4 5 6\n", scratch );
      CHECK( r.error == nullptr );
      CHECK( r.file.camera.eye == vec3( 4, 5, 6 ) );
      CHECK( r.file.camera.fov_degrees == 40 );
    }

    // A hull line that says it has more vertices than there is memory for is an error with its
    // line number, as every other line that can't be read: no room is taken for more than the line
    // holds (the tests' full arena throws).
    TEST_CASE( "scene_file: a vertex count beyond memory is an error" ) {
      mem::growing_arena scratch( 1 << 20, 1 << 20, 1 << 28 );
      const char        *texts[2] =
        { "styx-scene 1\nhull_data 0 4000000000 0 0 0\n",
          "styx-scene 1\n\npolygon_hull_data 7 4000000000 1 2 3 4 5 6\n" };
      for( int i = 0; i < 2; ++i ) {
        INFO( texts[i] );
        bool full = false;
        try {
          const scene_file_read_res r = read_scene_file( texts[i], scratch );
          CHECK( r.error != nullptr );
          CHECK( r.line == uint32( 2 + i ) );
        } catch( const styx_test_mem_fail & ) {
          full = true;
        }
        CHECK( !full );
      }
    }
  } // namespace scene_file_test
} // namespace styx
