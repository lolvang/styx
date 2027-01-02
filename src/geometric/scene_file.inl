#pragma once

namespace styx {
  namespace geometric {
    namespace scene_file_helpers {
      // The kinds' names in the file, by shape_type, and how many of the core's sizes each has
      // (hulls: their vertices instead). The ellipse's and ellipsoid's derived measures follow
      // their radii in the parameters and are not written; the reader computes them.
      constexpr const char *kind_names[11] = { "point",   "segment", "rectangle",   "disc",
                                               "ellipse", "box",     "ellipsoid",   "cylinder",
                                               "frustum", "hull",    "polygon_hull" };
      constexpr uint32      kind_sizes[11] = { 0, 1, 2, 1, 2, 3, 3, 2, 4, 0, 0 };

      // The marks' names, by scene_mark_kind.
      constexpr const char *mark_names[3] = { "dot", "line", "arrow" };

      constexpr usize initial_items = 64;
      constexpr usize step_items    = 4096;
      constexpr usize item_cap      = usize( 1 ) << 24;

      inline void append_number( col::string_builder &b, fp64 v ) {
        b.append( ' ' );
        b.append_fp64( v );
      }

      inline void append_vec3( col::string_builder &b, const vec3 &v ) {
        append_number( b, v.x );
        append_number( b, v.y );
        append_number( b, v.z );
      }

      inline void append_colour( col::string_builder &b, const vec3 &c ) {
        b.append( " colour" );
        append_vec3( b, c );
      }

      // A hull's vertices: their count, then x y z of each. A float hull's are widened: the file
      // has one hull kind of each layout, so a float hull reads back as the double hull holding its
      // values.
      template <class hull> void append_points( col::string_builder &b, const hull &h ) {
        b.append( ' ' );
        b.append_uint( h.vertex_count );
        for( uint32 i = 0; i < h.vertex_count; ++i ) {
          append_number( b, h.x[i] );
          append_number( b, h.y[i] );
          append_number( b, h.z[i] );
        }
      }

      // The hull data a shape points to, or null for the other kinds.
      inline const void *hull_of( const shape_core &core ) {
        if( core.type == shape_hull ) {
          return core.params.hull.data;
        }
        if( core.type == shape_polygon_hull ) {
          return core.params.polygon_hull.data;
        }
        if( core.type == shape_hullf ) {
          return core.params.hullf.data;
        }
        if( core.type == shape_polygon_hullf ) {
          return core.params.polygon_hullf.data;
        }
        return nullptr;
      }

      // A hull's data, written once and named by its id: the kind of line, the id, the vertices.
      inline void append_hull_data( col::string_builder &b, const shape_core &core, uint32 id ) {
        const bool polygon = core.type == shape_polygon_hull || core.type == shape_polygon_hullf;
        b.append( polygon ? "polygon_hull_data " : "hull_data " );
        b.append_uint( id );
        if( core.type == shape_hull ) {
          append_points( b, *core.params.hull.data );
        } else if( core.type == shape_polygon_hull ) {
          append_points( b, *core.params.polygon_hull.data );
        } else if( core.type == shape_hullf ) {
          append_points( b, *core.params.hullf.data );
        } else {
          append_points( b, *core.params.polygon_hullf.data );
        }
        b.append( '\n' );
      }

      // An object's line; hull_id is its hull's id (for the hull kinds).
      inline void append_object( col::string_builder &b, const scene_object &o, uint32 hull_id ) {
        const shape_core &core = o.body.core;
        // A float hull is written as the double kind of its layout (its points widened).
        const uint32 kind = core.type == shape_hullf         ? uint32( shape_hull ) :
                            core.type == shape_polygon_hullf ? uint32( shape_polygon_hull ) :
                                                               uint32( core.type );
        b.append( col::str_slice( kind_names[kind] ) );
        append_vec3( b, o.body.position );
        append_number( b, o.body.rotation.x );
        append_number( b, o.body.rotation.y );
        append_number( b, o.body.rotation.z );
        append_number( b, o.body.rotation.w );
        append_number( b, core.radius );
        if( kind == shape_hull || kind == shape_polygon_hull ) {
          b.append( ' ' );
          b.append_uint( hull_id );
        } else {
          for( uint32 i = 0; i < kind_sizes[kind]; ++i ) {
            append_number( b, core.params.values[i] );
          }
        }
        append_colour( b, o.colour );
        if( !o.casts_shadow ) {
          b.append( " noshadow" );
        }
        if( o.style == scene_see_through ) {
          b.append( " see_through" );
        } else if( o.style == scene_outline_only ) {
          b.append( " outline_only" );
        }
        b.append( '\n' );
      }

      inline void append_camera( col::string_builder &b, const scene_camera &c ) {
        b.append( "camera eye" );
        append_vec3( b, c.eye );
        b.append( " target" );
        append_vec3( b, c.target );
        b.append( " fov" );
        append_number( b, c.fov_degrees );
        b.append( '\n' );
      }

      inline void append_mark( col::string_builder &b, const scene_mark &m ) {
        b.append( mark_names[m.kind] );
        append_vec3( b, m.from );
        if( m.kind != scene_dot ) {
          append_vec3( b, m.to );
        }
        append_colour( b, m.colour );
        b.append( m.kind == scene_dot ? " radius" : " width" );
        append_number( b, m.size );
        if( m.kind == scene_arrow ) {
          b.append( " head" );
          append_number( b, m.head );
        }
        b.append( '\n' );
      }

      inline bool is_space( char c ) { return c == ' ' || c == '\t' || c == '\r'; }

      // One line's fields, read in order. A field that is missing or isn't what was asked for
      // sets failed (with what was expected), and the reads after it give zeros.
      struct line_reader {
        col::str_slice rest;
        const char    *failed = nullptr;

        explicit line_reader( col::str_slice line ) : rest( line ) {}

        // Keeps the first failure.
        void fail( const char *expected ) { failed = failed == nullptr ? expected : failed; }

        // The next field, or empty at the end of the line.
        col::str_slice word() {
          usize i = 0;
          while( i < rest.size && is_space( rest.data[i] ) ) {
            ++i;
          }
          usize end = i;
          while( end < rest.size && !is_space( rest.data[end] ) ) {
            ++end;
          }
          const col::str_slice field = col::sub( rest, i, end );
          rest                       = col::drop( rest, end );
          return field;
        }

        bool done() { return col::trim( rest ).size == 0; }

        // The name of the next optional field, or empty after the last one or a failure.
        col::str_slice optional() { return failed == nullptr ? word() : col::str_slice(); }

        fp64 number() {
          const col::str_slice field = word();
          if( failed != nullptr ) {
            return 0;
          }
          if( field.size == 0 ) {
            failed = "the line ends before the item's fields do";
            return 0;
          }
          const col::parsed_fp64 p = col::parse_fp64( field );
          if( !p.ok || p.rest.size != 0 ) {
            failed = "expected a number";
            return 0;
          }
          return p.value;
        }

        uint32 count() {
          const col::str_slice field = word();
          if( failed != nullptr ) {
            return 0;
          }
          if( field.size == 0 ) {
            failed = "the line ends before the item's fields do";
            return 0;
          }
          const col::parsed_uint64 p = col::parse_uint64( field );
          if( !p.ok || p.rest.size != 0 || p.value > 0xffffffffu ) {
            failed = "expected a whole number";
            return 0;
          }
          return uint32( p.value );
        }

        vec3 vector() {
          const fp64 x = number();
          const fp64 y = number();
          const fp64 z = number();
          return vec3( x, y, z );
        }
      };

      // Where a name stands in a list of them; count when it isn't there.
      inline uint32 index_of( col::str_slice name, const char *const *names, uint32 count ) {
        uint32 i = 0;
        while( i < count && name != names[i] ) {
          ++i;
        }
        return i;
      }

      // A hull read from its data line: what a shape line's id names.
      struct read_hull_res {
        const hull_data    *hull;
        const polygon_hull *polygon;
      };

      // A hull data line's vertices, rebuilt as the hull they span, its data in the scene's
      // hulls.
      inline read_hull_res read_hull(
        line_reader &r, bool polygon, mem::arena_ref out, mem::arena_ref scratch
      ) {
        read_hull_res res   = { nullptr, nullptr };
        uint32        count = r.count();
        if( usize( count ) > r.rest.size / 6 ) { // three numbers, each after a space
          r.fail( "the line ends before the hull's vertices do" );
          count = 0;
        }
        const usize before = scratch.pos();
        vec3       *points = scratch.push_array<vec3>( count );
        for( uint32 i = 0; i < count; ++i ) {
          points[i] = r.vector();
        }
        if( count == 0 ) {
          r.fail( "a hull needs vertices" );
        }
        if( r.failed == nullptr ) {
          quickhull_options options;
          options.tolerance = 0;
          if( polygon ) {
            res.polygon = make_polygon_hull( points, count, out, scratch, options ).hull;
          } else {
            res.hull = make_hull_data( points, count, out, scratch, options ).hull;
          }
        }
        scratch.pop( scratch.pos() - before );
        return res;
      }

      // A camera's fields over those it has: a frame's camera can be given in several lines.
      inline scene_camera read_camera( line_reader &r, scene_camera c ) {
        bool eye = c.set, target = c.set;
        for( col::str_slice w = r.optional(); w.size != 0; w = r.optional() ) {
          if( w == "eye" ) {
            c.eye = r.vector();
            eye   = true;
          } else if( w == "target" ) {
            c.target = r.vector();
            target   = true;
          } else if( w == "fov" ) {
            c.fov_degrees = r.number();
          } else {
            r.fail( "a camera takes eye, target and fov" );
          }
        }
        if( !eye || !target ) {
          r.fail( "a camera needs an eye and a target" );
        }
        c.set = true;
        return c;
      }

      inline scene_mark read_mark( line_reader &r, scene_mark_kind kind ) {
        const bool dot = kind == scene_dot;
        scene_mark m;
        m.kind   = kind;
        m.from   = r.vector();
        m.to     = dot ? m.from : r.vector();
        m.colour = dot ? scene_dot_colour : scene_line_colour;
        m.size   = dot ? scene_dot_radius : scene_line_width;
        m.head   = kind == scene_arrow ? scene_arrow_head : 0;
        for( col::str_slice w = r.optional(); w.size != 0; w = r.optional() ) {
          if( w == "colour" ) {
            m.colour = r.vector();
          } else if( w == ( dot ? "radius" : "width" ) ) {
            m.size = r.number();
          } else if( kind == scene_arrow && w == "head" ) {
            m.head = r.number();
          } else {
            r.fail( "unknown field on a mark" );
          }
        }
        return m;
      }

      // The hulls read so far, by id.
      typedef col::hash_map<uint32, read_hull_res> hull_ids;

      // The hull a shape's line names by its id, as the parameters of its kind.
      inline shape_params read_hull_id( line_reader &r, shape_type kind, const hull_ids &hulls ) {
        shape_params         p  = {};
        const uint32         id = r.count();
        const read_hull_res *h  = r.failed == nullptr ? hulls.find( id ) : nullptr;
        if( h == nullptr ) {
          r.fail( "no hull_data or polygon_hull_data line above with this id" );
        } else if( kind == shape_hull ) {
          p.hull.data = h->hull;
          if( h->hull == nullptr ) {
            r.fail( "a hull's id names a polygon_hull_data" );
          }
        } else {
          p.polygon_hull.data = h->polygon;
          if( h->polygon == nullptr ) {
            r.fail( "a polygon_hull's id names a hull_data" );
          }
        }
        return p;
      }

      // The sizes of a shape without a hull, and the measures of it that the file doesn't hold.
      inline shape_params read_sizes( line_reader &r, shape_type kind ) {
        shape_params p = {};
        for( uint32 i = 0; i < kind_sizes[kind]; ++i ) {
          p.values[i] = r.number();
        }
        if( kind == shape_ellipse ) {
          p.ellipse.mean_width =
            helpers::ellipse_mean_width( p.ellipse.radius_x, p.ellipse.radius_z );
        } else if( kind == shape_ellipsoid ) {
          const fp64 a = p.ellipsoid.radius_x, b = p.ellipsoid.radius_y, c = p.ellipsoid.radius_z;
          p.ellipsoid.area       = helpers::ellipsoid_area( a, b, c );
          p.ellipsoid.mean_width = helpers::ellipsoid_mean_width( a, b, c );
        }
        return p;
      }

      inline scene_object read_object( line_reader &r, shape_type kind, const hull_ids &hulls ) {
        const bool   hull = kind == shape_hull || kind == shape_polygon_hull;
        scene_object o;
        o.body.position    = r.vector();
        const vec3 q       = r.vector();
        o.body.rotation    = quat( q.x, q.y, q.z, r.number() );
        o.body.core.type   = kind;
        o.body.core.radius = r.number();
        o.body.core.params = hull ? read_hull_id( r, kind, hulls ) : read_sizes( r, kind );
        for( col::str_slice w = r.optional(); w.size != 0; w = r.optional() ) {
          if( w == "colour" ) {
            o.colour = r.vector();
          } else if( w == "noshadow" ) {
            o.casts_shadow = false;
          } else if( w == "see_through" ) {
            o.style = scene_see_through;
          } else if( w == "outline_only" ) {
            o.style = scene_outline_only;
          } else {
            r.fail( "unknown field on a shape" );
          }
        }
        return o;
      }

      // A scene as far as it has been read.
      struct scene_reading {
        scene_file    &file;
        hull_ids       hulls;
        mem::arena_ref scratch;
        bool           in_frames = false; // a frame line has been read

        scene_reading( scene_file &f, mem::arena_ref a ) : file( f ), hulls( a ), scratch( a ) {}
      };

      // One line's item, added to the scene. What is wrong with it is left in r.failed.
      inline void read_item( scene_reading &s, line_reader &r ) {
        scene_file          &f     = s.file;
        const col::str_slice key   = r.word();
        const uint32         mark  = index_of( key, mark_names, 3 );
        const uint32         shape = index_of( key, kind_names, 11 );
        if( shape < 11 ) {
          const scene_object o = read_object( r, shape_type( shape ), s.hulls );
          if( r.failed == nullptr ) {
            f.objects.push( o );
          }
        } else if( mark < 3 ) {
          f.marks.push( read_mark( r, scene_mark_kind( mark ) ) );
        } else if( key == "contact" ) {
          const uint32 a = r.count();
          const uint32 b = r.count();
          add_contact( f, a, b );
        } else if( key == "hull_data" || key == "polygon_hull_data" ) {
          const uint32        id = r.count();
          const read_hull_res h  = read_hull( r, key == "polygon_hull_data", f.hulls, s.scratch );
          if( r.failed == nullptr && !s.hulls.insert( id, h ).inserted ) {
            r.fail( "a hull id defined twice" );
          }
        } else if( key == "frame" ) {
          // The first frame line starts frame 0 when nothing came before it.
          const bool empty =
            f.objects.count() == 0 && f.marks.count() == 0 && f.contacts.count() == 0;
          if( s.in_frames || !empty ) {
            next_frame( f );
          }
          s.in_frames = true;
        } else if( key == "title" ) {
          set_title( f, col::trim( r.rest ) );
          r.rest = col::str_slice();
        } else if( key == "camera" ) {
          // Before the first frame line, every frame's; after one, that frame's alone.
          scene_camera &c = s.in_frames ? f.frames.last()->camera : f.camera;
          c               = read_camera( r, c );
        } else if( key == "sun" ) {
          f.sun.azimuth   = r.number();
          f.sun.elevation = r.number();
          f.sun.set       = true;
        } else {
          r.fail( "unknown item" );
        }
      }

    } // namespace scene_file_helpers

    inline scene_file::scene_file()
    : objects(
        scene_file_helpers::initial_items, scene_file_helpers::step_items,
        scene_file_helpers::item_cap
      ),
      marks(
        scene_file_helpers::initial_items, scene_file_helpers::step_items,
        scene_file_helpers::item_cap
      ),
      contacts(
        scene_file_helpers::initial_items, scene_file_helpers::step_items,
        scene_file_helpers::item_cap
      ),
      frames(
        scene_file_helpers::initial_items, scene_file_helpers::step_items,
        scene_file_helpers::item_cap
      ),
      hulls( 1 << 16, 1 << 20, usize( 1 ) << 32 ), texts( 1 << 12, 1 << 16, usize( 1 ) << 30 ) {
      frames.push( scene_frame{ 0, 0, 0 } );
    }

    inline uint32 frame_count( const scene_file &f ) { return uint32( f.frames.count() ); }

    inline scene_frame_items frame_items( const scene_file &f, uint32 frame ) {
      const scene_frame &start = f.frames[frame];
      scene_frame        end =
        { uint32( f.objects.count() ), uint32( f.marks.count() ), uint32( f.contacts.count() ) };
      if( frame + 1 < frame_count( f ) ) {
        end = f.frames[frame + 1];
      }
      scene_frame_items items;
      items.objects = col::slice<const scene_object>{
        f.objects.data() + start.first_object, end.first_object - start.first_object
      };
      items.marks = col::slice<const scene_mark>{
        f.marks.data() + start.first_mark, end.first_mark - start.first_mark
      };
      items.contacts = col::slice<const scene_contact>{
        f.contacts.data() + start.first_contact, end.first_contact - start.first_contact
      };
      items.title  = start.title;
      items.camera = start.camera;
      return items;
    }

    inline uint32 add_object(
      scene_file &f, const shape &body, const vec3 &colour, bool casts_shadow, scene_style style
    ) {
      if( is_combined( body.core ) ) {
        mem::helpers::fail( "styx: add_object takes one part of a combined shape at a time" );
      }
      scene_object o;
      o.body         = body;
      o.colour       = colour;
      o.casts_shadow = casts_shadow;
      o.style        = style;
      f.objects.push( o );
      return uint32( f.objects.count() ) - 1 - f.frames.last()->first_object;
    }

    inline void add_dot( scene_file &f, const vec3 &at, const vec3 &colour, fp64 radius ) {
      f.marks.push( scene_mark{ scene_dot, at, at, colour, radius, 0 } );
    }

    inline void add_line(
      scene_file &f, const vec3 &from, const vec3 &to, const vec3 &colour, fp64 width
    ) {
      f.marks.push( scene_mark{ scene_line, from, to, colour, width, 0 } );
    }

    inline void add_arrow(
      scene_file &f, const vec3 &from, const vec3 &to, const vec3 &colour, fp64 width, fp64 head
    ) {
      f.marks.push( scene_mark{ scene_arrow, from, to, colour, width, head } );
    }

    inline void add_contact( scene_file &f, uint32 a, uint32 b ) {
      f.contacts.push( scene_contact{ a, b } );
    }

    inline void add_manifold(
      scene_file &f, const manifold_res &m, fp64 normal_length, const vec3 &dot_colour,
      const vec3 &normal_colour
    ) {
      for( uint32 i = 0; i < m.count; ++i ) {
        const vec3 at = ( m.points[i].point_a + m.points[i].point_b ) * 0.5;
        add_arrow( f, at, at + m.normal * normal_length, normal_colour );
        add_dot( f, at, dot_colour );
      }
    }

    inline void set_camera( scene_file &f, const vec3 &eye, const vec3 &target, fp64 fov_degrees ) {
      f.camera.set         = true;
      f.camera.eye         = eye;
      f.camera.target      = target;
      f.camera.fov_degrees = fov_degrees;
    }

    inline void set_frame_camera(
      scene_file &f, const vec3 &eye, const vec3 &target, fp64 fov_degrees
    ) {
      scene_camera &c = f.frames.last()->camera;
      c.set           = true;
      c.eye           = eye;
      c.target        = target;
      c.fov_degrees   = fov_degrees;
    }

    inline void set_sun( scene_file &f, fp64 azimuth, fp64 elevation ) {
      f.sun.set       = true;
      f.sun.azimuth   = azimuth;
      f.sun.elevation = elevation;
    }

    inline void set_title( scene_file &f, col::str_slice title ) {
      char *text = f.texts.push_array<char>( title.size + 1 );
      for( usize i = 0; i < title.size; ++i ) {
        const char c = title.data[i];
        text[i]      = c == '\n' || c == '\r' ? ' ' : c;
      }
      text[title.size]       = 0;
      f.frames.last()->title = col::str( text, title.size );
    }

    inline void next_frame( scene_file &f ) {
      f.frames.push(
        scene_frame{
          uint32( f.objects.count() ), uint32( f.marks.count() ), uint32( f.contacts.count() )
        }
      );
    }

    inline col::str write_scene_file(
      const scene_file &f, mem::arena_ref a, mem::arena_ref scratch
    ) {
      using namespace scene_file_helpers;
      const usize                         before = scratch.pos();
      col::hash_map<const void *, uint32> ids( scratch );
      col::string_builder                 b( a );
      b.append( "styx-scene 1\n" );
      if( f.camera.set ) {
        append_camera( b, f.camera );
      }
      if( f.sun.set ) {
        b.append( "sun" );
        append_number( b, f.sun.azimuth );
        append_number( b, f.sun.elevation );
        b.append( '\n' );
      }
      // Each hull once, numbered in the order the objects first use them.
      for( usize i = 0; i < f.objects.count(); ++i ) {
        const void *hull = hull_of( f.objects[i].body.core );
        if( hull != nullptr && ids.insert( hull, uint32( ids.count ) ).inserted ) {
          append_hull_data( b, f.objects[i].body.core, uint32( ids.count ) - 1 );
        }
      }
      // Frame lines when there are several frames, or one with its own camera, which must
      // follow a frame line to be the frame's.
      const uint32 frames      = frame_count( f );
      const bool   frame_lines = frames > 1 || f.frames[0].camera.set;
      for( uint32 i = 0; i < frames; ++i ) {
        const scene_frame_items items = frame_items( f, i );
        if( frame_lines ) {
          b.append( "frame\n" );
        }
        if( items.camera.set ) {
          append_camera( b, items.camera );
        }
        if( items.title.size != 0 ) {
          b.append( "title " );
          b.append( items.title );
          b.append( '\n' );
        }
        for( usize j = 0; j < items.objects.count; ++j ) {
          const void  *hull = hull_of( items.objects[j].body.core );
          const uint32 id   = hull != nullptr ? *ids.find( hull ) : 0;
          append_object( b, items.objects[j], id );
        }
        for( usize j = 0; j < items.marks.count; ++j ) {
          append_mark( b, items.marks[j] );
        }
        for( usize j = 0; j < items.contacts.count; ++j ) {
          b.append( "contact " );
          b.append_uint( items.contacts[j].a );
          b.append( ' ' );
          b.append_uint( items.contacts[j].b );
          b.append( '\n' );
        }
      }
      const col::str text = b.finish();
      scratch.pop( scratch.pos() - before );
      return text;
    }

    inline scene_file_read_res read_scene_file( col::str_slice text, mem::arena_ref scratch ) {
      using namespace scene_file_helpers;
      scene_file_read_res res;
      const usize         before = scratch.pos();
      scene_reading       reading( res.file, scratch );
      bool                versioned = false;
      uint32              line      = 0;
      col::str_slice      rest      = text;
      while( rest.size != 0 && res.error == nullptr ) {
        const col::cut_res next = col::cut( rest, '\n' );
        rest                    = next.after;
        ++line;
        const col::str_slice content = col::trim( next.before );
        if( content.size == 0 || content.data[0] == '#' ) {
          continue;
        }
        line_reader r( content );
        if( versioned ) {
          read_item( reading, r );
        } else if( r.word() != "styx-scene" || r.count() != 1 || r.failed != nullptr ) {
          r.failed = "not a styx scene, version 1 (its first line is styx-scene 1)";
        }
        versioned = true;
        if( !r.done() ) {
          r.fail( "more fields than the item takes" );
        }
        if( r.failed != nullptr ) {
          res.error = r.failed;
          res.line  = line;
        }
      }
      if( res.error == nullptr && !versioned ) {
        res.error = "empty: a styx scene starts with styx-scene 1";
        res.line  = 1;
      }
      scratch.pop( scratch.pos() - before );
      return res;
    }
  } // namespace geometric
} // namespace styx
