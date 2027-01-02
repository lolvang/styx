#pragma once

#include "hull_cut_helpers.inl"

namespace styx {
  namespace geometric {
    namespace helpers {

      // Whether the core alone has a volume. Its radius is then a rounding, which the pieces keep;
      // otherwise the radius is the shape's body.
      inline bool core_is_solid( const shape_core &core ) {
        switch( core.type ) {
          case shape_box:
          case shape_ellipsoid:
          case shape_cylinder:
          case shape_frustum: {
            return shape_volume_unrounded( core ) > 0;
          } break;
          case shape_hull:
          case shape_polygon_hull:
          case shape_hullf:
          case shape_polygon_hullf: {
            return true;
          } break;
          default: {
          } break;
        }
        return false;
      }

      inline bool shape_can_be_cut( const shape_core &core ) {
        switch( core.type ) {
          case shape_combined: {
            return false; // its parts can, one at a time
          } break;
          case shape_hull: {
            return hull_can_be_cut( *core.params.hull.data );
          } break;
          case shape_polygon_hull: {
            return core.params.polygon_hull.data->dimension == 3;
          } break;
          case shape_hullf: {
            const hull_dataf &h = *core.params.hullf.data;
            return h.dimension == 3 && h.face_edges != nullptr && h.vertex_neighbours != nullptr;
          } break;
          case shape_polygon_hullf: {
            return core.params.polygon_hullf.data->dimension == 3;
          } break;
          default: {
          } break;
        }
        return core_is_solid( core ) || core.radius > 0;
      }

      // ---- Flat faces for the shapes that aren't hulls ----------------------------------------

      // Every one of these shapes but the ellipse with a radius is a stack of rings round y: the
      // caps' rims, and rings over the rounding when the radius is the body. A ring's corners go
      // out along the columns, which are directions spread evenly over the turn, and for a box
      // or rectangle the four quarters are moved apart to its corners. The faces between rings
      // and columns are then flat: a ring's edges are parallel to those of the ring above.
      struct ring_column {
        fp64   x, z;               // the direction
        fp64   corner_x, corner_z; // where the quarter was moved
        uint32 flat; // the part between this column and the next when they differ only by the
                     // move, or shape_part_round
      };
      struct cut_ring {
        fp64 y, radius;
      };

      // How far the chords of a quarter turn in n steps lie inside the circle, as a share of the
      // radius.
      inline fp64 step_error( uint32 n ) { return n > 0 ? 1 - cos( 0.7853981633974483 / n ) : 1; }

      // How many equal steps a quarter turn of a circle takes for its chords to lie within
      // `error` of it, as a share of the radius: at most 32.
      inline uint32 quarter_steps( fp64 error ) {
        uint32 n = 1;
        while( n < 32 && step_error( n ) > error ) {
          ++n;
        }
        return n;
      }

      // The faces of the stack, from `bottom` up. Corners that coincide become one, and faces
      // left without three are dropped.
      inline cut_faces ring_faces(
        const cut_ring *rings, uint32 ring_count, const ring_column *columns, uint32 column_count,
        const vec3 &scale, mem::arena_ref scratch
      ) {
        const uint32 most    = ring_count * column_count;
        vec3        *points  = scratch.push_array<vec3>( most );
        uint32      *ids     = scratch.push_array<uint32>( most );
        uint32      *first   = scratch.push_array<uint32>( most + 3 );
        uint32      *corners = scratch.push_array<uint32>( 4 * usize( most ) + 2 );
        vec3        *normals = scratch.push_array<vec3>( most + 2 );
        uint32      *source  = scratch.push_array<uint32>( most + 2 );
        uint32       np = 0, nf = 0, nc = 0;
        for( uint32 j = 0; j < ring_count; ++j ) {
          const uint32 start = np;
          for( uint32 i = 0; i < column_count; ++i ) {
            const ring_column &c = columns[i];
            const vec3         p =
              vec3(
                c.corner_x + rings[j].radius * c.x, rings[j].y, c.corner_z + rings[j].radius * c.z
              ) *
              scale;
            const bool same = np > start && p.x == points[np - 1].x && p.z == points[np - 1].z;
            const bool back = np > start && p.x == points[start].x && p.z == points[start].z;
            if( !same && !back ) {
              points[np++] = p;
            }
            ids[j * column_count + i] = back ? start : np - 1;
          }
        }
        first[0] = 0;
        for( uint32 j = 0; j + 1 < ring_count; ++j ) {
          for( uint32 i = 0; i < column_count; ++i ) {
            const uint32 k = i + 1 < column_count ? i + 1 : 0;
            const uint32 quad[4] =
              { ids[j * column_count + i], ids[( j + 1 ) * column_count + i],
                ids[( j + 1 ) * column_count + k], ids[j * column_count + k] };
            const uint32 b = nc;
            for( uint32 q = 0; q < 4; ++q ) {
              if( quad[q] != quad[q > 0 ? q - 1 : 3] ) {
                corners[nc++] = quad[q];
              }
            }
            if( nc - b < 3 ) {
              nc = b;
              continue;
            }
            const vec3 p0 = points[corners[b]], p1 = points[corners[b + 1]];
            const vec3 p2 = points[corners[b + 2]], p3 = points[corners[nc - 1]];
            normals[nf] =
              norm( nc - b == 4 ? cross( p2 - p0, p3 - p1 ) : cross( p1 - p0, p2 - p0 ) );
            // a flat side lies between two rings of one radius
            const bool upright = rings[j].radius == rings[j + 1].radius;
            source[nf]         = upright ? columns[i].flat : uint32( shape_part_round );
            first[++nf]        = nc;
          }
        }
        for( uint32 side = 0; side < 2; ++side ) {
          const uint32 *row = ids + ( side == 0 ? 0 : ring_count - 1 ) * usize( column_count );
          const uint32  b   = nc;
          for( uint32 i = 0; i < column_count; ++i ) {
            const uint32 p = row[side == 0 ? i : column_count - 1 - i];
            if( nc == b || ( p != corners[nc - 1] && p != corners[b] ) ) {
              corners[nc++] = p;
            }
          }
          if( nc - b < 3 ) {
            nc = b;
            continue;
          }
          normals[nf] = vec3( 0, side == 0 ? -1 : 1, 0 );
          source[nf]  = side == 0 ? shape_part_y_down : shape_part_y_up;
          first[++nf] = nc;
        }
        return { points, first, corners, normals, source, np, nf };
      }

      // The same faces with their points moved by `by`.
      inline cut_faces move_faces( cut_faces f, const vec3 &by, mem::arena_ref scratch ) {
        vec3 *points = scratch.push_array<vec3>( f.point_count );
        for( uint32 i = 0; i < f.point_count; ++i ) {
          points[i] = f.points[i] + by;
        }
        f.points = points;
        return f;
      }

      // The columns with `steps` to a quarter, the quarters moved apart to a rectangle's corners.
      inline ring_column *make_columns(
        uint32 steps, fp64 half_x, fp64 half_z, mem::arena_ref scratch
      ) {
        ring_column *c = scratch.push_array<ring_column>( 4 * usize( steps + 1 ) );
        // the part after each quarter's last column, going from x to z
        const uint32 after[4] =
          { shape_part_z_up, shape_part_x_down, shape_part_z_down, shape_part_x_up };
        for( uint32 i = 0; i <= steps; ++i ) {
          const fp64 a = 1.5707963267948966 * i / steps;
          const fp64 u = i == steps ? 0 : cos( a ), v = i == steps ? 1 : sin( a );
          c[i]                     = { u, v, half_x, half_z, shape_part_round };
          c[( steps + 1 ) + i]     = { -v, u, -half_x, half_z, shape_part_round };
          c[2 * ( steps + 1 ) + i] = { -u, -v, -half_x, -half_z, shape_part_round };
          c[3 * ( steps + 1 ) + i] = { v, -u, half_x, -half_z, shape_part_round };
        }
        for( uint32 q = 0; q < 4; ++q ) {
          c[q * ( steps + 1 ) + steps].flat = after[q];
        }
        return c;
      }

      // A core as a stack of rings round y: half a box or rectangle, the caps' heights and radii,
      // and the radius when that is the body. An ellipsoid is the unit sphere, stretched by
      // `scale`: its faces stay flat.
      struct core_stack {
        fp64 half_x = 0, half_z = 0, bottom = 0, top = 0, bottom_radius = 0, top_radius = 0;
        fp64 r = 0;
        vec3 scale;
      };

      inline core_stack core_stack_of( const shape_core &core ) {
        const shape_params &p = core.params;
        core_stack          s;
        s.r     = core_is_solid( core ) ? 0 : core.radius;
        s.scale = vec3( 1, 1, 1 );
        switch( core.type ) {
          case shape_segment: {
            s.bottom = -p.segment.half_length;
            s.top    = p.segment.half_length;
          } break;
          case shape_rectangle: {
            s.half_x = p.rectangle.half_x;
            s.half_z = p.rectangle.half_z;
          } break;
          case shape_disc: {
            s.bottom_radius = s.top_radius = p.disc.radius;
          } break;
          case shape_ellipse: {
            s.bottom_radius = s.top_radius =
              p.ellipse.radius_x > p.ellipse.radius_z ? p.ellipse.radius_x : p.ellipse.radius_z;
          } break;
          case shape_box: {
            s.half_x = p.box.half_x;
            s.half_z = p.box.half_z;
            s.bottom = -p.box.half_y;
            s.top    = p.box.half_y;
          } break;
          case shape_ellipsoid: {
            s.r     = 1;
            s.scale = vec3( p.ellipsoid.radius_x, p.ellipsoid.radius_y, p.ellipsoid.radius_z );
          } break;
          case shape_cylinder: {
            s.bottom        = -p.cylinder.half_height;
            s.top           = p.cylinder.half_height;
            s.bottom_radius = s.top_radius = p.cylinder.radius;
          } break;
          case shape_frustum: {
            s.bottom        = p.frustum.bottom_y;
            s.top           = p.frustum.top_y;
            s.bottom_radius = p.frustum.bottom_radius;
            s.top_radius    = p.frustum.top_radius;
          } break;
          default: {
          } break;
        }
        return s;
      }

      // The steps to a quarter turn: round y, and over the rounding from a pole to the core's rim,
      // 0 without one.
      struct stack_steps {
        uint32 around;
        uint32 over;
      };

      // How many corners the stack gets with them.
      inline uint32 stack_corners( const core_stack &s, const stack_steps &n ) {
        const uint32 wide = s.half_x > 0 ? 1 : 0, deep = s.half_z > 0 ? 1 : 0;
        const uint32 pole = ( 1 + wide ) * ( 1 + deep );
        const uint32 turn = 4 * n.around + 2 * ( wide + deep );
        const uint32 ends =
          ( s.bottom_radius > 0 ? turn : pole ) + ( s.top_radius > 0 ? turn : pole );
        const uint32 stacked = n.over == 0 ? 0 : 2 * n.over - ( s.bottom == s.top ? 1 : 0 );
        return ends + stacked * turn;
      }

      // By the options' max_error, then fewer for max_corners, one at a time, each where it adds
      // the least error.
      inline stack_steps choose_stack_steps(
        const core_stack &s, const shape_cut_options &options
      ) {
        const fp64 longest = fmax( s.scale.x, fmax( s.scale.y, s.scale.z ) );
        const fp64 widest =
          ( s.bottom_radius > s.top_radius ? s.bottom_radius : s.top_radius ) + s.r;
        // Over a rounding the errors along and across it add up, so each gets half.
        const fp64  whole = options.max_error > 0 ? options.max_error / longest : 0.03 * widest;
        const fp64  error = s.r > 0 ? whole / 2 : whole;
        stack_steps n;
        n.around = widest > 0 ? quarter_steps( error / widest ) : 1;
        n.over   = s.r > 0 ? quarter_steps( error / s.r ) : 0;
        if( options.max_corners == 0 ) {
          return n;
        }
        while( stack_corners( s, n ) > options.max_corners && ( n.around > 1 || n.over > 1 ) ) {
          const fp64 a = widest * step_error( n.around - 1 );
          const fp64 b = s.r * step_error( n.over > 0 ? n.over - 1 : 0 );
          if( n.over <= 1 || ( n.around > 1 && a <= b ) ) {
            --n.around;
          } else {
            --n.over;
          }
        }
        return n;
      }

      struct cut_rings {
        cut_ring *rings; // from the bottom up
        uint32    count;
      };

      inline cut_rings make_rings( const core_stack &s, uint32 over, mem::arena_ref scratch ) {
        cut_rings r;
        r.count = 2 * over + 2;
        r.rings = scratch.push_array<cut_ring>( r.count );
        for( uint32 i = 0; i <= over; ++i ) {
          // from the pole to the core's rim, below, and the same mirrored above
          const fp64 a = over > 0 ? 1.5707963267948966 * i / over : 0;
          const fp64 u = i == over ? 1 : sin( a ), v = i == over ? 0 : cos( a );
          const fp64 out            = s.r * ( i == 0 && over > 0 ? 0 : u );
          r.rings[i]                = { s.bottom - s.r * v, s.bottom_radius + out };
          r.rings[2 * over + 1 - i] = { s.top + s.r * v, s.top_radius + out };
        }
        // the two rims are one when the core has no height
        const cut_ring &below = r.rings[over], &above = r.rings[over + 1];
        if( below.y == above.y && below.radius == above.radius ) {
          for( uint32 i = over + 1; i + 1 < r.count; ++i ) {
            r.rings[i] = r.rings[i + 1];
          }
          --r.count;
        }
        return r;
      }

      // The faces of an ellipse with a radius. Its corners go out along the ellipse's own normals,
      // so the stack's faces would bend: the hull of its corners instead.
      inline cut_faces ellipse_faces(
        const core_stack &s, const shape_core &core, const cut_rings &rings,
        const ring_column *columns, uint32 column_count, mem::arena_ref scratch
      ) {
        const uint32 n      = rings.count * column_count;
        vec3        *points = scratch.push_array<vec3>( n );
        const vec3   radii( core.params.ellipse.radius_x, 0, core.params.ellipse.radius_z );
        for( uint32 j = 0; j < rings.count; ++j ) {
          const cut_ring &ring = rings.rings[j];
          for( uint32 i = 0; i < column_count; ++i ) {
            const vec3 d( columns[i].x, 0, columns[i].z );
            points[j * column_count + i] = ellipsoid_support( radii, d ) +
                                           d * ( ring.radius - s.top_radius ) +
                                           vec3( 0, ring.y, 0 );
          }
        }
        const hull_data_placed h =
          make_hull_data( points, n, scratch, scratch, hull_interior_unknown, 1e-9 );
        cut_faces f      = move_faces( hull_open( *h.hull, scratch ), h.centroid, scratch );
        uint32   *source = scratch.push_array<uint32>( f.face_count );
        for( uint32 i = 0; i < f.face_count; ++i ) {
          const fp64 y = f.normals[i].y;
          source[i]    = shape_part_round;
          if( y > 1 - 1e-9 ) {
            source[i] = shape_part_y_up;
          } else if( y < -1 + 1e-9 ) {
            source[i] = shape_part_y_down;
          }
        }
        f.source = source;
        return f;
      }

      // The faces of a core, or of the core and its radius when that is the body, moved to
      // `centre`, by the options' max_error and max_corners.
      inline cut_faces core_faces(
        const shape_core &core, const vec3 &centre, const shape_cut_options &options,
        mem::arena_ref scratch
      ) {
        const core_stack   s       = core_stack_of( core );
        const stack_steps  n       = choose_stack_steps( s, options );
        const uint32       count   = 4 * ( n.around + 1 );
        const ring_column *columns = make_columns( n.around, s.half_x, s.half_z, scratch );
        const cut_rings    rings   = make_rings( s, n.over, scratch );
        cut_faces          f;
        if( core.type == shape_ellipse ) {
          f = ellipse_faces( s, core, rings, columns, count, scratch );
        } else {
          f = ring_faces( rings.rings, rings.count, columns, count, s.scale, scratch );
        }
        if( centre.x != 0 || centre.y != 0 || centre.z != 0 ) {
          f = move_faces( f, centre, scratch );
        }
        return f;
      }

      // A polygon hull lists its faces already.
      inline cut_faces polygon_open( const polygon_hull &h, mem::arena_ref scratch ) {
        vec3   *points  = scratch.push_array<vec3>( h.vertex_count );
        vec3   *normals = scratch.push_array<vec3>( h.face_count );
        uint32 *source  = scratch.push_array<uint32>( h.face_count );
        for( uint32 v = 0; v < h.vertex_count; ++v ) {
          points[v] = vec3( h.x[v], h.y[v], h.z[v] );
        }
        for( uint32 f = 0; f < h.face_count; ++f ) {
          normals[f] = vec3( h.nx[f], h.ny[f], h.nz[f] );
          source[f]  = f;
        }
        return { points, h.face_first,   h.face_vertices, normals,
                 source, h.vertex_count, h.face_count };
      }

      // ---- The cut ------------------------------------------------------------------------------

      // One shape being cut, in its own space.
      struct shape_cutter {
        shape             placed; // as given
        shape             local;  // the same at the origin, unturned
        shape_cut_options options;
        fp64              keep;     // the rounding the pieces keep
        fp64              on;       // how close to a plane counts as on it
        uint32            parts;    // shape_parts, from which the planes are numbered
        bool              straight; // whether some planes leave it the kind it is (straight_axis)
        bool              open;     // whether `whole` is made
        cut_faces         whole;    // the core's faces, whose sources are its parts
      };

      // A piece before it is finished: still the kind it was, or faces.
      struct shape_cut {
        bool      left;
        bool      same_kind;
        shape     local;                   // when same_kind; in the cut shape's space
        uint32    parts[shape_part_count]; // where the parts of `local` are from, unless a hull
        cut_faces faces;                   // otherwise
      };

      inline shape_cutter make_cutter( const shape &s, const shape_cut_options &options ) {
        const shape_type type  = s.core.type;
        const bool       solid = core_is_solid( s.core );
        shape_cutter     c     = { s, s, options, 0, 0, shape_parts( s.core ), false, false, {} };
        c.local.position       = vec3( 0, 0, 0 );
        c.local.rotation       = quat::identity();
        c.keep                 = solid ? s.core.radius : 0;
        c.on = type == shape_hull ? hull_cut_width( *s.core.params.hull.data ) :
                                    2e-6 * ( core_reach( s.core ) + ( solid ? 0 : s.core.radius ) );
        c.straight =
          solid && ( type == shape_box || type == shape_cylinder || type == shape_frustum );
        return c;
      }

      inline void open_cutter( shape_cutter &c, mem::arena_ref scratch ) {
        if( c.open ) {
          return;
        }
        const shape_params &p = c.local.core.params;
        c.open                = true;
        switch( c.local.core.type ) {
          case shape_hull: {
            c.whole = hull_open( *p.hull.data, scratch );
          } break;
          case shape_polygon_hull: {
            c.whole = polygon_open( *p.polygon_hull.data, scratch );
          } break;
          case shape_hullf: {
            c.whole = hull_open( *convert_hull_data( *p.hullf.data, scratch ), scratch );
          } break;
          case shape_polygon_hullf: {
            c.whole =
              polygon_open( *convert_polygon_hull( *p.polygon_hullf.data, scratch ), scratch );
          } break;
          default: {
            c.whole = core_faces( c.local.core, c.local.position, c.options, scratch );
          } break;
        }
      }

      // The plane in the shape's own space, moved in by the rounding the pieces keep.
      inline hull_plane plane_of_core( const shape_cutter &c, const hull_plane &plane ) {
        const vec3 n = rotate( plane.normal, conj( c.placed.rotation ) );
        return { n, plane.offset - dot( plane.normal, c.placed.position ) - c.keep };
      }

      // The axis a plane cuts straight across, on which its cut leaves a shape of the same kind:
      // 0, 1 or 2, or 3 for none.
      inline uint32 straight_axis( const shape_cutter &c, const vec3 &n ) {
        if( !c.straight ) {
          return 3;
        }
        // Turned from the axis by so little that it strays by c.on at most over the shape.
        constexpr fp64 most = 1e-6 * 1e-6;
        const bool     box  = c.local.core.type == shape_box;
        if( box && n.y * n.y + n.z * n.z <= most ) {
          return 0;
        }
        if( n.x * n.x + n.z * n.z <= most ) {
          return 1;
        }
        return box && n.x * n.x + n.y * n.y <= most ? 2 : 3;
      }

      // What a straight cut leaves of a shape that is still a box, cylinder or frustum. A side
      // within c.on of the plane stays where it is.
      inline void cut_straight(
        const shape_cutter &c, uint32 axis, const hull_plane &plane, uint32 made, shape_cut &to
      ) {
        const shape_params &p  = to.local.core.params;
        const vec3          at = to.local.position;
        const fp64          n  = plane.normal( axis );
        const fp64          d  = n > 0 ? plane.offset : -plane.offset;
        vec3                lo = at, hi = at;
        switch( to.local.core.type ) {
          case shape_box: {
            lo = at - vec3( p.box.half_x, p.box.half_y, p.box.half_z );
            hi = at + vec3( p.box.half_x, p.box.half_y, p.box.half_z );
          } break;
          case shape_cylinder: {
            lo.y = at.y - p.cylinder.half_height;
            hi.y = at.y + p.cylinder.half_height;
          } break;
          default: {
            lo.y = at.y + p.frustum.bottom_y;
            hi.y = at.y + p.frustum.top_y;
          } break;
        }
        const fp64 low = lo( axis ), high = hi( axis );
        if( n > 0 ? d >= high - c.on : d <= low + c.on ) {
          return;
        }
        if( n > 0 ? d <= low + c.on : d >= high - c.on ) {
          to.left = false;
          return;
        }
        to.parts[1 + 2 * axis + ( n > 0 ? 1 : 0 )] = made;
        const fp64 from = n > 0 ? low : d, up_to = n > 0 ? d : high;
        const quat turn = quat::identity();
        switch( to.local.core.type ) {
          case shape_box: {
            vec3 middle    = at, half( p.box.half_x, p.box.half_y, p.box.half_z );
            middle.a[axis] = ( from + up_to ) / 2;
            half.a[axis]   = ( up_to - from ) / 2;
            to.local       = make_box( middle, turn, half, c.keep );
          } break;
          case shape_cylinder: {
            to.local = make_cylinder(
              vec3( at.x, ( from + up_to ) / 2, at.z ), turn, ( up_to - from ) / 2,
              p.cylinder.radius, c.keep
            );
          } break;
          default: {
            const fp64 b = p.frustum.bottom_radius, t = p.frustum.top_radius;
            const fp64 slope = ( t - b ) / ( high - low );
            // the ends that stay keep their radii to the bit
            to.local = make_frustum(
              vec3( at.x, ( from + up_to ) / 2, at.z ), turn, up_to - from,
              from == low ? b : b + slope * ( from - low ),
              up_to == high ? t : b + slope * ( up_to - low ), c.keep
            );
          } break;
        }
      }

      // Whether a new side of the piece is closer than wanted to its other end.
      inline bool too_thin( const shape_cutter &c, const shape_cut &cut ) {
        const vec3 axes[3] = { vec3( 1, 0, 0 ), vec3( 0, 1, 0 ), vec3( 0, 0, 1 ) };
        for( uint32 i = 0; i < 3; ++i ) {
          if( cut.parts[1 + 2 * i] >= c.parts || cut.parts[2 + 2 * i] >= c.parts ) {
            const vec3 up   = support( cut.local.core, axes[i] );
            const vec3 down = support( cut.local.core, -axes[i] );
            if( dot( up - down, axes[i] ) < c.options.thinnest ) {
              return true;
            }
          }
        }
        return false;
      }

      // The shape below all of the planes.
      inline shape_cut cut_shape(
        shape_cutter &c, const hull_plane *planes, uint32 count, mem::arena_ref scratch
      ) {
        shape_cut r = { true, true, c.local, {}, {} };
        for( uint32 i = 0; i < shape_part_count; ++i ) {
          r.parts[i] = i;
        }
        // The straight cuts first, whatever their order: the shape stays the kind it is, and
        // the other planes have less to cut, or miss what is left.
        bool shorter = false;
        for( uint32 i = 0; c.straight && i < count && r.left; ++i ) {
          const hull_plane p    = plane_of_core( c, planes[i] );
          const uint32     axis = straight_axis( c, p.normal );
          if( axis < 3 ) {
            cut_straight( c, axis, p, c.parts + i, r );
          }
        }
        const bool a_hull = c.local.core.type >= shape_hull; // whose parts are its faces instead
        for( uint32 i = 1; i < shape_part_count && !a_hull; ++i ) {
          shorter = shorter || r.parts[i] >= c.parts;
        }
        for( uint32 i = 0; i < count && r.left; ++i ) {
          const hull_plane p = plane_of_core( c, planes[i] );
          if( straight_axis( c, p.normal ) < 3 ) {
            continue;
          }
          if( r.same_kind ) {
            // support() goes to the rounded surface, and the plane was moved in by what is kept
            const vec3 top = support( r.local.core, p.normal ) + r.local.position;
            if( dot( p.normal, top ) - c.keep <= p.offset + c.on ) {
              continue; // doesn't reach it
            }
            if( shorter ) {
              r.faces        = core_faces( r.local.core, r.local.position, c.options, scratch );
              uint32 *source = scratch.push_array<uint32>( r.faces.face_count );
              for( uint32 f = 0; f < r.faces.face_count; ++f ) {
                source[f] = r.parts[r.faces.source[f]];
              }
              r.faces.source = source;
            } else {
              open_cutter( c, scratch );
              r.faces = c.whole;
            }
          }
          const cut_faces next = hull_cut_faces( r.faces, p, c.on, c.parts + i, scratch );
          if( next.face_count == 0 ) {
            r.left = false;
          } else if( next.points != r.faces.points ) {
            r.same_kind = false;
            r.faces     = next;
          }
        }
        if( r.left && r.same_kind && !a_hull && c.options.thinnest > 0 ) {
          r.left = !too_thin( c, r );
        } else if( r.left && !r.same_kind ) {
          r.left = hull_cut_left( r.faces, c.parts, c.options.thinnest - 2 * c.keep );
        }
        return r;
      }

      // The piece where it is in the world.
      inline shape_piece finish_piece(
        const shape_cutter &c, const shape_cut &cut, mem::arena_ref out, mem::arena_ref scratch
      ) {
        shape_piece r = { true, cut.local, nullptr };
        if( cut.same_kind ) {
          if( c.options.face_sources ) {
            uint32 *source = out.push_array<uint32>( c.parts );
            for( uint32 i = 0; i < c.parts; ++i ) {
              source[i] = c.local.core.type >= shape_hull ? i : cut.parts[i];
            }
            r.face_source = source;
          }
        } else {
          const hull_piece h = hull_close( cut.faces, c.options.face_sources, out, scratch );
          r.placed           = make_hull( h.hull.centroid, quat::identity(), h.hull.hull, c.keep );
          r.face_source      = h.face_source;
        }
        r.placed.position = c.placed.position + rotate( r.placed.position, c.placed.rotation );
        r.placed.rotation = c.placed.rotation;
        return r;
      }

    } // namespace helpers
  } // namespace geometric
} // namespace styx
