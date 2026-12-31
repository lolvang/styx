#pragma once

#include "hull_cut_test.h"

namespace styx {
  namespace shape_cut_test {
    using namespace geometric;
    using hull_cut_test::in_ball;
    using hull_cut_test::sound;

    inline quat a_turn( xor_shift::Rng32 &rng ) {
      return norm( quat( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), 0.5 ) );
    }

    constexpr int kinds = 21;

    // Every kind of shape with a volume, with and without a radius.
    inline shape a_shape( int kind, const vec3 &p, const quat &q, mem::arena_ref a ) {
      vec3             points[30];
      xor_shift::Rng32 rng( 21 );
      for( int i = 0; i < 30; ++i ) {
        points[i] = in_ball( rng );
      }
      switch( kind ) {
        case 0: {
          return make_sphere( p, 0.8 );
        } break;
        case 1: {
          return make_segment( p, q, 0.7, 0.4 );
        } break;
        case 2: {
          return make_rectangle( p, q, 0.8, 0.5, 0.3 );
        } break;
        case 3: {
          return make_disc( p, q, 0.7, 0.2 );
        } break;
        case 4: {
          return make_ellipse( p, q, 0.9, 0.4, 0.3 );
        } break;
        case 5: {
          return make_box( p, q, vec3( 1, 0.6, 0.4 ) );
        } break;
        case 6: {
          return make_box( p, q, vec3( 1, 0.6, 0.4 ), 0.05 );
        } break;
        case 7: {
          return make_ellipsoid( p, q, vec3( 0.9, 0.5, 0.7 ) );
        } break;
        case 8: {
          return make_ellipsoid( p, q, vec3( 0.9, 0.5, 0.7 ), 0.05 );
        } break;
        case 9: {
          return make_cylinder( p, q, 0.6, 0.5 );
        } break;
        case 10: {
          return make_cylinder( p, q, 0.6, 0.5, 0.05 );
        } break;
        case 11: {
          return make_frustum( p, q, 1.4, 0.8, 0.3 );
        } break;
        case 12: {
          return make_frustum( p, q, 1.4, 0.8, 0 );
        } break;
        case 13: {
          return make_frustum( p, q, 1.4, 0, 0.8, 0.05 );
        } break;
        case 14: {
          return make_hull( p, q, make_hull_data( points, 30, a, a ).hull );
        } break;
        case 15: {
          return make_hull( p, q, make_hull_data( points, 30, a, a ).hull, 0.05 );
        } break;
        case 16: {
          return make_hull( p, q, hull_cut_test::a_prism( 20, a ) );
        } break;
        case 17: {
          return make_hull( p, q, make_polygon_hull( points, 30, a, a ).hull );
        } break;
        case 18: {
          return make_hull( p, q, convert_hull_dataf( *hull_cut_test::a_prism( 20, a ), a ) );
        } break;
        case 19: {
          return make_hull(
            p, q, convert_polygon_hullf( *make_polygon_hull( points, 30, a, a ).hull, a )
          );
        } break;
      }
      return make_rectangle( p, q, 0.8, 0, 0.3 );
    }

    inline fp64 reach( const shape &s, const vec3 &d ) { return dot( support( s, d ), d ); }

    // The first shape is inside the second: in no direction does it go further.
    inline bool inside( const shape &a, const shape &b, xor_shift::Rng32 &rng ) {
      for( int i = 0; i < 60; ++i ) {
        const vec3 d = norm( in_ball( rng ) );
        if( reach( a, d ) > reach( b, d ) + 1e-5 ) {
          return false;
        }
      }
      return true;
    }

    TEST_CASE( "shape_cut: a hull of any shape" ) {
      xor_shift::Rng32 rng( 3 );
      for( int kind = 0; kind < kinds; ++kind ) {
        mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 ), work( 1 << 20, 1 << 20, 1 << 28 );
        const shape        s = a_shape( kind, vec3( 3, -2, 5 ), a_turn( rng ), a );
        INFO( "kind " << kind );
        const fp64 errors[3] = { 0.1, 0.02, 0.005 };
        for( int e = 0; e < 3; ++e ) {
          shape_cut_options options;
          options.max_error   = errors[e];
          options.max_corners = 0;
          const usize before  = work.pos();
          const shape h       = make_hull_of( s, a, work, options );
          CHECK( work.pos() == before );
          REQUIRE( h.core.type == shape_hull );
          CHECK( sound( *h.core.params.hull.data, a ) );
          CHECK( inside( h, s, rng ) );
          fp64 most = 0;
          for( int i = 0; i < 300; ++i ) {
            const vec3 d = norm( in_ball( rng ) );
            most         = fmax( most, reach( s, d ) - reach( h, d ) );
          }
          CHECK( most < errors[e] * 1.001 + 1e-6 );
          CHECK( shape_volume( h ) < shape_volume( s ) * ( 1 + 0.01 ) );
          CHECK( shape_volume( h ) > shape_volume( s ) * ( 1 - 8 * errors[e] ) );
        }
      }
      // by itself, a cylinder gets 16 sides
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      const shape        c =
        make_hull_of( make_cylinder( vec3( 0, 0, 0 ), quat::identity(), 1, 2 ), a, a );
      CHECK( c.core.params.hull.data->vertex_count == 32 );
    }

    TEST_CASE( "shape_cut: the most corners" ) {
      xor_shift::Rng32 rng( 15 );
      const quat       q = quat::identity();
      const vec3       o( 0, 0, 0 );
      for( int kind = 0; kind < 14; ++kind ) {
        mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
        const shape        s = a_shape( kind, o, q, a );
        INFO( "kind " << kind );
        fp64 before = 0;
        for( uint32 most = 32; most <= 512; most *= 2 ) {
          shape_cut_options options;
          options.max_error   = 1e-4;
          options.max_corners = most;
          const shape      h  = make_hull_of( s, a, a, options );
          const hull_data &d  = *h.core.params.hull.data;
          CHECK( d.vertex_count <= most );
          CHECK( sound( d, a ) );
          CHECK( inside( h, s, rng ) );
          CHECK( shape_volume( h ) > before * ( 1 - 1e-12 ) ); // more corners, closer to the shape
          before = shape_volume( h );
        }
      }
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      shape_cut_options  options;
      const shape        ball = make_sphere( o, 2 );
      CHECK( make_hull_of( ball, a, a ).core.params.hull.data->vertex_count == 62 );
      options.max_corners = 0;
      CHECK( make_hull_of( ball, a, a, options ).core.params.hull.data->vertex_count == 182 );
      // the fewest there are: an octahedron
      options.max_corners = 1;
      CHECK( make_hull_of( ball, a, a, options ).core.params.hull.data->vertex_count == 6 );
      // the error decides when it asks for less
      options.max_corners = 512;
      options.max_error   = 0.3;
      CHECK( make_hull_of( ball, a, a, options ).core.params.hull.data->vertex_count < 64 );
      // and the cuts read the same limits
      options                 = shape_cut_options();
      options.max_corners     = 32;
      const hull_plane   side = { vec3( 1, 0, 0 ), 0.1 };
      const shape_halves r    = split_shape( ball, side, a, a, options );
      REQUIRE( r.cut );
      CHECK( r.below.placed.core.params.hull.data->vertex_count < 32 );
    }

    TEST_CASE( "shape_cut: every kind by random planes" ) {
      xor_shift::Rng32 rng( 5 );
      for( int kind = 0; kind < kinds; ++kind ) {
        INFO( "kind " << kind );
        bool cut = true, whole = true, in = true, below = true, apart = true, fits = true;
        bool sources = true, given_back = true;
        for( int i = 0; i < 25; ++i ) {
          mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 ), work( 1 << 20, 1 << 20, 1 << 28 );
          const vec3         p( 10, 20, -30 );
          const shape        s    = a_shape( kind, p, a_turn( rng ), a );
          const vec3         n    = norm( in_ball( rng ) );
          const hull_plane   side = { n, dot( n, s.position + in_ball( rng ) * 0.15 ) };
          shape_cut_options  options;
          options.face_sources      = true;
          const usize        before = work.pos();
          const shape_halves r      = split_shape( s, side, a, work, options );
          given_back                = given_back && work.pos() == before;
          if( !r.cut ) {
            cut = false;
            continue;
          }
          const shape &x = r.below.placed, &y = r.above.placed;
          whole =
            whole && sound( *x.core.params.hull.data, a ) && sound( *y.core.params.hull.data, a );
          in = in && inside( x, s, rng ) && inside( y, s, rng );
          below =
            below && reach( x, n ) < side.offset + 1e-5 && -reach( y, -n ) > side.offset - 1e-5;
          const contact_res c = gjk_epa_contact( x, y, work, 0 );
          apart               = apart && c.distance > -1e-5 && c.distance < 1e-5;
          const fp64 of       = shape_volume( make_hull_of( s, a, work ) );
          const fp64 to       = shape_volume( x ) + shape_volume( y );
          // the pieces of a rounded solid have a groove between them
          fits = fits && to < of * 1.002 && to > of * ( x.core.radius > 0 ? 0.95 : 1 - 1e-4 );
          const uint32 parts = shape_parts( s.core );
          uint32       made  = 0;
          for( uint32 f = 0; f < shape_parts( x.core ); ++f ) {
            sources = sources && r.below.face_source[f] <= parts;
            made += r.below.face_source[f] == parts ? 1 : 0;
          }
          sources = sources && made > 0;
        }
        CHECK( cut );
        CHECK( whole );
        CHECK( in );
        CHECK( below );
        CHECK( apart );
        CHECK( fits );
        CHECK( sources );
        CHECK( given_back );
      }
    }

    TEST_CASE( "shape_cut: straight cuts keep the kind" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 ), work( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 7 );
      shape_cut_options  options;
      options.face_sources = true;
      const quat q         = a_turn( rng );
      const vec3 p( 5, 6, 7 ), half( 1, 2, 3 );
      const vec3 axes[3]  = { vec3( 1, 0, 0 ), vec3( 0, 1, 0 ), vec3( 0, 0, 1 ) };
      const fp64 radii[2] = { 0, 0.1 };
      for( uint32 i = 0; i < 6; ++i ) {
        const fp64         radius = radii[i / 3];
        const shape        box    = make_box( p, q, half, radius );
        const vec3         n      = rotate( axes[i % 3], q );
        const hull_plane   plane  = { n, dot( n, p ) + 0.25 };
        const usize        before = a.pos();
        const shape_halves r      = split_shape( box, plane, a, work );
        CHECK( a.pos() == before ); // no hulls
        REQUIRE( r.cut );
        CHECK( r.below.placed.core.type == shape_box );
        CHECK( r.above.placed.core.type == shape_box );
        CHECK( r.below.placed.core.radius == radius );
        CHECK( fabs( reach( r.below.placed, n ) - plane.offset ) < 1e-12 );
        CHECK( fabs( -reach( r.above.placed, -n ) - plane.offset ) < 1e-12 );
        CHECK( fabs( reach( r.above.placed, n ) - reach( box, n ) ) < 1e-12 );
        if( radius == 0 ) {
          CHECK(
            fabs( shape_volume( r.below.placed ) + shape_volume( r.above.placed ) - 48 ) < 1e-12
          );
        }
        // the new side of each, and the others where they were
        const shape_halves t = split_shape( box, plane, a, work, options );
        for( uint32 k = 0; k < shape_part_count; ++k ) {
          CHECK( t.below.face_source[k] == ( k == 2 + 2 * ( i % 3 ) ? shape_part_count : k ) );
          CHECK( t.above.face_source[k] == ( k == 1 + 2 * ( i % 3 ) ? shape_part_count : k ) );
        }
      }

      const vec3         up    = rotate( axes[1], q );
      const hull_plane   plane = { -up, -dot( up, p ) - 0.3 }; // the top is below the plane
      const shape_halves c     = split_shape( make_cylinder( p, q, 1, 0.5 ), plane, a, work );
      REQUIRE( c.cut );
      CHECK( c.below.placed.core.type == shape_cylinder );
      CHECK( fabs( c.below.placed.core.params.cylinder.half_height - 0.35 ) < 1e-12 );
      CHECK( fabs( c.above.placed.core.params.cylinder.half_height - 0.65 ) < 1e-12 );

      const shape        cone = make_frustum( p, q, 2, 1, 0 );
      const shape_halves f    = split_shape( cone, plane, a, work );
      REQUIRE( f.cut );
      CHECK( f.below.placed.core.type == shape_frustum );
      CHECK( f.below.placed.core.params.frustum.top_radius == 0 );
      CHECK( fabs( f.below.placed.core.params.frustum.bottom_radius - 0.35 ) < 1e-12 );
      CHECK( f.above.placed.core.params.frustum.bottom_radius == 1 );
      CHECK(
        fabs(
          shape_volume( f.below.placed ) + shape_volume( f.above.placed ) - shape_volume( cone )
        ) < 1e-12
      );
      CHECK( inside( f.below.placed, cone, rng ) );
      CHECK( inside( f.above.placed, cone, rng ) );
    }

    TEST_CASE( "shape_cut: what isn't cut" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 ), work( 1 << 20, 1 << 20, 1 << 28 );
      const quat         q = quat::identity();
      const vec3         o( 0, 0, 0 ), x( 1, 0, 0 );
      // a plane past every kind, and one before
      for( int kind = 0; kind < kinds; ++kind ) {
        INFO( "kind " << kind );
        const shape      s    = a_shape( kind, o, q, a );
        const hull_plane past = { x, 5 }, before = { x, -5 };
        CHECK( !split_shape( s, past, a, work ).cut );
        CHECK( !split_shape( s, before, a, work ).cut );
        const shape_piece all = clip_shape( s, &past, 1, a, work );
        CHECK( all.left );
        CHECK( all.placed.core.type == s.core.type );
        CHECK( memcmp( &all.placed.core.params, &s.core.params, sizeof( shape_params ) ) == 0 );
        CHECK( len( all.placed.position - s.position ) == 0 );
        CHECK( !clip_shape( s, &before, 1, a, work ).left );
      }
      // no volume
      const hull_plane middle = { x, 0 };
      CHECK( !split_shape( make_point( o ), middle, a, work ).cut );
      CHECK( !split_shape( make_segment( o, q, 1 ), middle, a, work ).cut );
      CHECK( !split_shape( make_disc( o, q, 1 ), middle, a, work ).cut );
      CHECK( !split_shape( make_box( o, q, vec3( 1, 0, 1 ) ), middle, a, work ).cut );
      CHECK( make_hull_of( make_disc( o, q, 1 ), a, work ).core.type == shape_disc );
      // thinner than wanted, as a box and as a hull
      shape_cut_options options;
      options.thinnest      = 0.1;
      const shape      box  = make_box( o, q, vec3( 1, 1, 1 ) );
      const hull_plane chip = { x, 0.95 }, less = { x, 0.85 };
      const hull_plane chip2 = { norm( vec3( 1, 1, 1 ) ), sqrt( 3.0 ) - 0.05 };
      CHECK( split_shape( box, chip, a, work ).cut );
      CHECK( !split_shape( box, chip, a, work, options ).cut );
      CHECK( split_shape( box, less, a, work, options ).cut );
      CHECK( split_shape( box, chip2, a, work ).cut );
      CHECK( !split_shape( box, chip2, a, work, options ).cut );
      // within the rounding
      const shape soft = make_box( o, q, vec3( 1, 1, 1 ), 0.1 );
      CHECK( !split_shape( soft, { x, 0.95 }, a, work ).cut );
      CHECK( split_shape( soft, { x, 0.85 }, a, work ).cut );
    }

    TEST_CASE( "shape_cut: a hull shape as split_hull cuts it" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 ), work( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 9 );
      const hull_data   *h = hull_cut_test::a_rock( 40, rng, a );
      const shape        s = make_hull( vec3( 0, 0, 0 ), quat::identity(), h );
      const vec3         n = norm( vec3( 1, 2, 3 ) );
      const hull_halves  x = split_hull( *h, { n, 0.1 }, a, work );
      const shape_halves y = split_shape( s, { n, 0.1 }, a, work );
      REQUIRE( x.cut );
      REQUIRE( y.cut );
      const hull_data &u = *x.below.hull.hull, &v = *y.below.placed.core.params.hull.data;
      REQUIRE( u.vertex_count == v.vertex_count );
      CHECK( memcmp( u.x, v.x, u.vertex_count * sizeof( fp64 ) ) == 0 );
      CHECK( len( x.below.hull.centroid - y.below.placed.position ) == 0 );
    }

    // Hulls with no more faces than the other kinds have parts: a box and a tetrahedron.
    TEST_CASE( "shape_cut: hulls of few faces" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 ), work( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 17 );
      shape_cut_options  options;
      options.face_sources  = true;
      const vec3 corners[8] = { vec3( -1, -1, -1 ), vec3( 1, -1, -1 ), vec3( -1, 1, -1 ),
                                vec3( 1, 1, -1 ),   vec3( -1, -1, 1 ), vec3( 1, -1, 1 ),
                                vec3( -1, 1, 1 ),   vec3( 1, 1, 1 ) };
      const vec3 four[4] =
        { vec3( 1, 1, 1 ), vec3( -1, -1, 1 ), vec3( -1, 1, -1 ), vec3( 1, -1, -1 ) };
      for( int i = 0; i < 100; ++i ) {
        const bool         box = i % 2 == 0;
        const vec3         p( 4, 5, 6 );
        const hull_data   *h     = box ? make_hull_data( corners, 8, a, work ).hull :
                                         make_hull_data( four, 4, a, work ).hull;
        const shape        s     = make_hull( p, a_turn( rng ), h );
        const vec3         n     = norm( in_ball( rng ) );
        const hull_plane   plane = { n, dot( n, p ) + rng.drand( -0.2, 0.2 ) };
        const shape_halves r     = split_shape( s, plane, a, work, options );
        REQUIRE( r.cut );
        CHECK( sound( *r.below.placed.core.params.hull.data, a ) );
        CHECK( sound( *r.above.placed.core.params.hull.data, a ) );
        CHECK(
          fabs(
            shape_volume( r.below.placed ) + shape_volume( r.above.placed ) - shape_volume( s )
          ) < 1e-5
        );
        uint32 made = 0;
        for( uint32 f = 0; f < shape_parts( r.below.placed.core ); ++f ) {
          made += r.below.face_source[f] == shape_parts( s.core ) ? 1 : 0;
        }
        CHECK( made > 0 );
      }
    }

    // The crater of hull_cut's test, in any shape: outside plane i and inside the ones before it,
    // then the bowl itself in quarters.
    TEST_CASE( "shape_cut: a crater in any shape" ) {
      constexpr uint32 bowl = 11;
      xor_shift::Rng32 rng( 11 );
      for( int kind = 0; kind < kinds; ++kind ) {
        INFO( "kind " << kind );
        mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 ), work( 1 << 20, 1 << 20, 1 << 28 );
        const vec3         p( 1, 2, 3 );
        const quat         q = a_turn( rng );
        const shape        s = a_shape( kind, p, q, a );
        const vec3         x = rotate( vec3( 1, 0, 0 ), q ), z = rotate( vec3( 0, 0, 1 ), q );
        const vec3         y   = rotate( vec3( 0, 1, 0 ), q );
        const fp64         top = reach( s, y );
        const vec3         at  = p + y * ( top - dot( p, y ) );
        hull_plane         planes[bowl];
        planes[0] = { -y, -( top - 0.2 ) };
        planes[1] = { x, dot( x, p ) + 0.35 };
        planes[2] = { -x, -dot( x, p ) + 0.35 };
        planes[3] = { z, dot( z, p ) + 0.35 };
        planes[4] = { -z, -dot( z, p ) + 0.35 };
        for( uint32 i = 5; i < bowl; ++i ) {
          const fp64 t = 6.283185307179586 * ( i - 5 ) / ( bowl - 5 ) + 0.1;
          const vec3 n = norm( x * cos( t ) + z * sin( t ) - y );
          planes[i]    = { n, dot( n, at ) + 0.22 };
        }
        hull_plane lists[bowl + 4][bowl + 2];
        hull_cell  cells[bowl + 4];
        for( uint32 i = 0; i < bowl; ++i ) {
          lists[i][0] = { -planes[i].normal, -planes[i].offset };
          for( uint32 k = 0; k < i; ++k ) {
            lists[i][k + 1] = planes[k];
          }
          cells[i] = { lists[i], i + 1 };
        }
        const vec3 u = norm( x + z * 0.3 + y * 0.1 ), w = norm( z - x * 0.4 );
        for( uint32 i = 0; i < 4; ++i ) {
          for( uint32 k = 0; k < bowl; ++k ) {
            lists[bowl + i][k] = planes[k];
          }
          const fp64 a_side = i & 1 ? 1 : -1, b_side = i & 2 ? 1 : -1;
          lists[bowl + i][bowl]     = { u * a_side, dot( u, at ) * a_side };
          lists[bowl + i][bowl + 1] = { w * b_side, dot( w, at ) * b_side };
          cells[bowl + i]           = { lists[bowl + i], bowl + 2 };
        }
        const col::slice<shape_piece> r      = clip_shape_cells( s, cells, bowl + 4, a, work );
        fp64                          volume = 0;
        bool                          in     = true;
        uint32                        left   = 0;
        for( uint32 i = 0; i < r.count; ++i ) {
          if( r[i].left ) {
            ++left;
            volume += shape_volume( r[i].placed );
            in = in && inside( r[i].placed, s, rng );
          }
        }
        CHECK( in );
        CHECK( left > 5 );
        const bool same_kind = kind == 5 || kind == 6 || ( kind >= 9 && kind <= 13 );
        REQUIRE( r[0].left );
        CHECK(
          ( r[0].placed.core.type == s.core.type ) ==
          ( same_kind || kind == 14 || kind == 15 || kind == 16 )
        );
        if( kind == 5 ) {
          for( uint32 i = 0; i < 5; ++i ) {
            CHECK( r[i].placed.core.type == shape_box );
          }
          CHECK( fabs( volume - shape_volume( s ) ) < 1e-5 );
        }
        const fp64 of = shape_volume( make_hull_of( s, a, work ) );
        CHECK( volume > of * ( s.core.radius > 0 && r[0].placed.core.radius > 0 ? 0.8 : 0.999 ) );
        // a piece that is still round has more than the hull has there
        CHECK( volume < shape_volume( s ) * 1.001 );
      }
    }

    // A combined shape is not cut, whether or not it has a radius: every cut leaves it as it is,
    // as it does one without a radius.
    TEST_CASE( "shape_cut: a combined shape with a radius isn't cut" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 ), work( 1 << 20, 1 << 20, 1 << 28 );
      const quat         none = quat::identity();
      const vec3         leg( 0.05, 0.4, 0.05 );
      const shape        parts[5] = {
        make_box( vec3( 0, 0.85, 0 ), none, vec3( 1, 0.05, 0.6 ) ),
        make_box( vec3( -0.9, 0.4, -0.5 ), none, leg ),
        make_box( vec3( 0.9, 0.4, -0.5 ), none, leg ),
        make_box( vec3( -0.9, 0.4, 0.5 ), none, leg ),
        make_box( vec3( 0.9, 0.4, 0.5 ), none, leg ),
      };
      const shape bare  = make_combined( parts, 5, a, work );
      shape       table = bare;
      table.core.radius = 0.01;
      const vec3 x( 1, 0, 0 );
      // through the middle, through two legs, past it all and before it all
      const fp64 offsets[4] = { 0, 0.9, 5, -5 };
      hull_plane planes[4];
      for( int i = 0; i < 4; ++i ) {
        planes[i] = { x, dot( x, table.position ) + offsets[i] };
      }
      for( int i = 0; i < 4; ++i ) {
        INFO( "plane " << i );
        const usize        before = a.pos();
        const shape_halves r      = split_shape( table, planes[i], a, work );
        CHECK( !r.cut );
        CHECK( a.pos() == before ); // nothing is made

        const shape_piece was  = clip_shape( bare, &planes[i], 1, a, work );
        const shape_piece left = clip_shape( table, &planes[i], 1, a, work );
        CHECK( left.left == was.left );
        CHECK( left.placed.core.type == shape_combined );
        CHECK( left.placed.core.radius == table.core.radius );

        const hull_cell               cells[2] = { { &planes[i], 1 }, { planes, 4 } };
        const col::slice<shape_piece> of_bare  = clip_shape_cells( bare, cells, 2, a, work );
        const col::slice<shape_piece> pieces   = clip_shape_cells( table, cells, 2, a, work );
        REQUIRE( pieces.count == 2 );
        for( uint32 k = 0; k < 2; ++k ) {
          CHECK( pieces[k].left == of_bare[k].left );
          CHECK( pieces[k].placed.core.type == shape_combined );
        }
      }
      // and it has no hull of its own
      const shape h = make_hull_of( table, a, work );
      CHECK( h.core.type == shape_combined );
      CHECK( h.core.radius == table.core.radius );
    }
  } // namespace shape_cut_test
} // namespace styx
