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

      // A hull's data, written once and named by its id: the kind of line, the id, the vertex
      // count, then x y z of each vertex.
      inline void append_points(
        col::string_builder &b, const fp64 *x, const fp64 *y, const fp64 *z, uint32 count
      ) {
        b.append( ' ' );
        b.append_uint( count );
        for( uint32 i = 0; i < count; ++i ) {
          append_number( b, x[i] );
          append_number( b, y[i] );
          append_number( b, z[i] );
        }
      }

      // A float hull's points, widened: the file has one hull kind of each layout, so a float
      // hull reads back as the double hull holding its values.
      inline void append_points(
        col::string_builder &b, const fp32 *x, const fp32 *y, const fp32 *z, uint32 count
      ) {
        b.append( ' ' );
        b.append_uint( count );
        for( uint32 i = 0; i < count; ++i ) {
          append_number( b, fp64( x[i] ) );
          append_number( b, fp64( y[i] ) );
          append_number( b, fp64( z[i] ) );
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

      inline void append_hull_data( col::string_builder &b, const shape_core &core, uint32 id ) {
        if( core.type == shape_hull ) {
          const hull_data *h = core.params.hull.data;
          b.append( "hull_data " );
          b.append_uint( id );
          append_points( b, h->x, h->y, h->z, h->vertex_count );
        } else if( core.type == shape_polygon_hull ) {
          const polygon_hull *h = core.params.polygon_hull.data;
          b.append( "polygon_hull_data " );
          b.append_uint( id );
          append_points( b, h->x, h->y, h->z, h->vertex_count );
        } else if( core.type == shape_hullf ) {
          const hull_dataf *h = core.params.hullf.data;
          b.append( "hull_data " );
          b.append_uint( id );
          append_points( b, h->x, h->y, h->z, h->vertex_count );
        } else {
          const polygon_hullf *h = core.params.polygon_hullf.data;
          b.append( "polygon_hull_data " );
          b.append_uint( id );
          append_points( b, h->x, h->y, h->z, h->vertex_count );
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
        switch( m.kind ) {
          case scene_dot: {
            b.append( "dot" );
            append_vec3( b, m.from );
            append_colour( b, m.colour );
            b.append( " radius" );
            append_number( b, m.size );
          } break;
          case scene_line: {
            b.append( "line" );
            append_vec3( b, m.from );
            append_vec3( b, m.to );
            append_colour( b, m.colour );
            b.append( " width" );
            append_number( b, m.size );
          } break;
          case scene_arrow: {
            b.append( "arrow" );
            append_vec3( b, m.from );
            append_vec3( b, m.to );
            append_colour( b, m.colour );
            b.append( " width" );
            append_number( b, m.size );
            b.append( " head" );
            append_number( b, m.head );
          } break;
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

      // The shape kind with this name; 11 when there is none.
      inline uint32 shape_kind( col::str_slice name ) {
        for( uint32 i = 0; i < 11; ++i ) {
          if( name == col::str_slice( kind_names[i] ) ) {
            return i;
          }
        }
        return 11;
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
          r.failed = r.failed != nullptr ? r.failed : "the line ends before the hull's vertices do";
          count    = 0;
        }
        const usize before = scratch.pos();
        vec3       *points = scratch.push_array<vec3>( count );
        for( uint32 i = 0; i < count; ++i ) {
          points[i] = r.vector();
        }
        if( r.failed == nullptr && count == 0 ) {
          r.failed = "a hull needs vertices";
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
      scene_file_read_res                  res;
      scene_file                          &f      = res.file;
      const usize                          before = scratch.pos();
      col::hash_map<uint32, read_hull_res> hulls( scratch ); // by id
      bool                                 versioned = false;
      bool                                 in_frames = false; // a frame line has been read
      uint32                               line      = 0;
      col::str_slice                       rest      = text;
      while( rest.size != 0 && res.error == nullptr ) {
        const col::cut_res next = col::cut( rest, '\n' );
        rest                    = next.after;
        ++line;
        const col::str_slice content = col::trim( next.before );
        if( content.size == 0 || content.data[0] == '#' ) {
          continue;
        }
        line_reader          r( content );
        const col::str_slice key = r.word();
        if( !versioned ) {
          if( key != col::str_slice( "styx-scene" ) || r.count() != 1 || r.failed != nullptr ) {
            r.failed = "not a styx scene, version 1 (its first line is styx-scene 1)";
          }
          versioned = true;
        } else if( key == col::str_slice( "camera" ) ) {
          // Before the first frame line, every frame's; after one, that frame's alone.
          scene_camera &c      = in_frames ? f.frames.last()->camera : f.camera;
          bool          eye    = c.set;
          bool          target = c.set;
          while( !r.done() && r.failed == nullptr ) {
            const col::str_slice w = r.word();
            if( w == col::str_slice( "eye" ) ) {
              c.eye = r.vector();
              eye = true;
            } else if( w == col::str_slice( "target" ) ) {
              c.target = r.vector();
              target = true;
            } else if( w == col::str_slice( "fov" ) ) {
              c.fov_degrees = r.number();
            } else {
              r.failed = "a camera takes eye, target and fov";
            }
          }
          if( r.failed == nullptr && !( eye && target ) ) {
            r.failed = "a camera needs an eye and a target";
          }
          c.set = true;
        } else if( key == col::str_slice( "sun" ) ) {
          f.sun.azimuth   = r.number();
          f.sun.elevation = r.number();
          f.sun.set       = true;
        } else if( key == col::str_slice( "title" ) ) {
          set_title( f, col::trim( r.rest ) );
          r.rest = col::str_slice();
        } else if( key == col::str_slice( "frame" ) ) {
          // The first frame line starts frame 0 when nothing came before it.
          const bool empty =
            f.objects.count() == 0 && f.marks.count() == 0 && f.contacts.count() == 0;
          if( in_frames || !empty ) {
            next_frame( f );
          }
          in_frames = true;
        } else if(
          key == col::str_slice( "dot" ) || key == col::str_slice( "line" ) ||
          key == col::str_slice( "arrow" )
        ) {
          scene_mark m;
          m.kind   = key == col::str_slice( "dot" )  ? scene_dot :
                     key == col::str_slice( "line" ) ? scene_line :
                                                       scene_arrow;
          m.from   = r.vector();
          m.to     = m.kind == scene_dot ? m.from : r.vector();
          m.colour = m.kind == scene_dot ? scene_dot_colour : scene_line_colour;
          m.size   = m.kind == scene_dot ? scene_dot_radius : scene_line_width;
          m.head   = m.kind == scene_arrow ? scene_arrow_head : 0;
          while( !r.done() && r.failed == nullptr ) {
            const col::str_slice w = r.word();
            if( w == col::str_slice( "colour" ) ) {
              m.colour = r.vector();
            } else if( m.kind == scene_dot && w == col::str_slice( "radius" ) ) {
              m.size = r.number();
            } else if( m.kind != scene_dot && w == col::str_slice( "width" ) ) {
              m.size = r.number();
            } else if( m.kind == scene_arrow && w == col::str_slice( "head" ) ) {
              m.head = r.number();
            } else {
              r.failed = "unknown field on a mark";
            }
          }
          f.marks.push( m );
        } else if(
          key == col::str_slice( "hull_data" ) || key == col::str_slice( "polygon_hull_data" )
        ) {
          const uint32        id = r.count();
          const read_hull_res h =
            read_hull( r, key == col::str_slice( "polygon_hull_data" ), f.hulls, scratch );
          if( r.failed == nullptr && !hulls.insert( id, h ).inserted ) {
            r.failed = "a hull id defined twice";
          }
        } else if( key == col::str_slice( "contact" ) ) {
          const uint32 a = r.count();
          const uint32 b = r.count();
          add_contact( f, a, b );
        } else {
          const uint32 kind = shape_kind( key );
          if( kind == 11 ) {
            r.failed = "unknown item";
          } else {
            scene_object o;
            o.body.position    = r.vector();
            const fp64 qx      = r.number();
            const fp64 qy      = r.number();
            const fp64 qz      = r.number();
            const fp64 qw      = r.number();
            o.body.rotation    = quat( qx, qy, qz, qw );
            o.body.core.type   = shape_type( kind );
            o.body.core.radius = r.number();
            o.body.core.params = shape_params{};
            if( kind == shape_hull || kind == shape_polygon_hull ) {
              const uint32         id = r.count();
              const read_hull_res *h  = r.failed == nullptr ? hulls.find( id ) : nullptr;
              if( r.failed == nullptr && h == nullptr ) {
                r.failed = "no hull_data or polygon_hull_data line above with this id";
              } else if( h != nullptr && kind == shape_hull && h->hull == nullptr ) {
                r.failed = "a hull's id names a polygon_hull_data";
              } else if( h != nullptr && kind == shape_polygon_hull && h->polygon == nullptr ) {
                r.failed = "a polygon_hull's id names a hull_data";
              } else if( h != nullptr ) {
                if( kind == shape_hull ) {
                  o.body.core.params.hull.data = h->hull;
                } else {
                  o.body.core.params.polygon_hull.data = h->polygon;
                }
              }
            } else {
              for( uint32 i = 0; i < kind_sizes[kind]; ++i ) {
                o.body.core.params.values[i] = r.number();
              }
              // the derived measures, which the file doesn't hold
              shape_params &p = o.body.core.params;
              if( kind == shape_ellipse ) {
                p.ellipse.mean_width =
                  helpers::ellipse_mean_width( p.ellipse.radius_x, p.ellipse.radius_z );
              } else if( kind == shape_ellipsoid ) {
                const fp64 a = p.ellipsoid.radius_x, b = p.ellipsoid.radius_y;
                const fp64 c           = p.ellipsoid.radius_z;
                p.ellipsoid.area       = helpers::ellipsoid_area( a, b, c );
                p.ellipsoid.mean_width = helpers::ellipsoid_mean_width( a, b, c );
              }
            }
            while( !r.done() && r.failed == nullptr ) {
              const col::str_slice w = r.word();
              if( w == col::str_slice( "colour" ) ) {
                o.colour = r.vector();
              } else if( w == col::str_slice( "noshadow" ) ) {
                o.casts_shadow = false;
              } else if( w == col::str_slice( "see_through" ) ) {
                o.style = scene_see_through;
              } else if( w == col::str_slice( "outline_only" ) ) {
                o.style = scene_outline_only;
              } else {
                r.failed = "unknown field on a shape";
              }
            }
            if( r.failed == nullptr ) {
              f.objects.push( o );
            }
          }
        }
        if( r.failed == nullptr && !r.done() ) {
          r.failed = "more fields than the item takes";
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
