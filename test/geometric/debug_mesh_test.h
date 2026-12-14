#pragma once

namespace styx {
  namespace debug_mesh_test {
    using namespace geometric;

    inline vec3 to_d( const vec3f &a ) { return vec3( a.x, a.y, a.z ); }

    struct mesh_stats {
      fp64 area;         // sum of the triangles' areas
      bool outward;      // every triangle's winding agrees with its vertices' normals
      bool unit_normals; // every normal has length 1
      int  triangles;
    };

    inline mesh_stats stats( const debug_mesh &m ) {
      mesh_stats r = { 0, true, true, int( m.indices.count / 3 ) };
      for( std::size_t i = 0; i + 2 < m.indices.count; i += 3 ) {
        vec3 a  = to_d( m.positions[m.indices[i]] );
        vec3 b  = to_d( m.positions[m.indices[i + 1]] );
        vec3 c  = to_d( m.positions[m.indices[i + 2]] );
        vec3 n  = cross( b - a, c - a );
        vec3 vn = to_d( m.normals[m.indices[i]] ) + to_d( m.normals[m.indices[i + 1]] ) +
                  to_d( m.normals[m.indices[i + 2]] );
        r.area += len( n ) / 2;
        if( dot( n, vn ) <= 0 ) {
          r.outward = false;
        }
      }
      for( std::size_t i = 0; i < m.normals.count; ++i ) {
        if( fabs( len( to_d( m.normals[i] ) ) - 1 ) > 1e-6 ) {
          r.unit_normals = false;
        }
      }
      return r;
    }

    TEST_CASE( "debug_mesh: box" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena work( 1 << 20, 1 << 20, 1 << 28 ); // the scratch, apart from a
      vec3               h( 1, 2, 3 );
      shape              box = make_box( vec3( 0, 0, 0 ), quat::identity(), h );
      debug_mesh         m   = make_debug_mesh( box.core, 0.01, a, work );
      mesh_stats         st  = stats( m );
      // The six faces exactly: no holes and no overlaps.
      fp64 exact = 8 * ( h.x * h.y + h.y * h.z + h.z * h.x );
      CHECK( fabs( st.area - exact ) < 1e-5 );
      CHECK( st.outward );
      CHECK( st.unit_normals );
      // Every vertex is a corner, and every normal an axis.
      bool corners = true, axes = true;
      for( std::size_t i = 0; i < m.positions.count; ++i ) {
        vec3 p = to_d( m.positions[i] );
        if(
          fabs( fabs( p.x ) - h.x ) > 1e-6 || fabs( fabs( p.y ) - h.y ) > 1e-6 ||
          fabs( fabs( p.z ) - h.z ) > 1e-6
        ) {
          corners = false;
        }
        vec3 n = to_d( m.normals[i] );
        if( fabs( fabs( n.x ) + fabs( n.y ) + fabs( n.z ) - 1 ) > 1e-6 ) {
          axes = false;
        }
      }
      CHECK( corners );
      CHECK( axes );
    }

    TEST_CASE( "debug_mesh: sphere" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena work( 1 << 20, 1 << 20, 1 << 28 ); // the scratch, apart from a
      fp64               err = 0.005;
      debug_mesh m  = make_debug_mesh( make_sphere( vec3( 0, 0, 0 ), 1 ).core, err, a, work );
      mesh_stats st = stats( m );
      CHECK( st.outward );
      CHECK( st.unit_normals );
      // Area a little under 4 pi; every vertex on the sphere, its normal the radius; every
      // triangle's centre within about max_error of the surface.
      CHECK( st.area < 4 * M_PI );
      CHECK( st.area > 4 * M_PI * ( 1 - 4 * err ) );
      bool on_sphere = true, radial = true, close_enough = true;
      for( std::size_t i = 0; i < m.positions.count; ++i ) {
        vec3 p = to_d( m.positions[i] );
        if( fabs( len( p ) - 1 ) > 1e-6 ) {
          on_sphere = false;
        }
        if( len( to_d( m.normals[i] ) - p ) > 1e-6 ) {
          radial = false;
        }
      }
      for( std::size_t i = 0; i + 2 < m.indices.count; i += 3 ) {
        vec3 c = ( to_d( m.positions[m.indices[i]] ) + to_d( m.positions[m.indices[i + 1]] ) +
                   to_d( m.positions[m.indices[i + 2]] ) ) /
                 3;
        if( 1 - len( c ) > 2 * err ) {
          close_enough = false;
        }
      }
      CHECK( on_sphere );
      CHECK( radial );
      CHECK( close_enough );
    }

    TEST_CASE( "debug_mesh: areas of the other shapes" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena work( 1 << 20, 1 << 20, 1 << 28 ); // the scratch, apart from a
      vec3               o( 0, 0, 0 );
      quat               q   = quat::identity();
      fp64               err = 0.002;
      struct {
        shape s;
        fp64  area; // exact surface area
      } cases[] = {
        // a cylinder: two caps and the side
        { make_cylinder( o, q, 1.5, 1 ), 2 * M_PI + 2 * M_PI * 3 },
        // a disc: both sides
        { make_disc( o, q, 2 ), 2 * 4 * M_PI },
        // a capsule: a sphere and a tube
        { make_segment( o, q, 1, 0.5 ), 4 * M_PI * 0.25 + 2 * M_PI * 0.5 * 2 },
        // a rectangle: both sides
        { make_rectangle( o, q, 1, 2 ), 2 * 8 },
        // a cone of radius 1 and height 2: the base and the slanted side
        { make_frustum( o, q, 2, 1, 0 ), M_PI + M_PI * sqrt( 5.0 ) },
        // an ellipse: both sides
        { make_ellipse( o, q, 2, 1 ), 2 * 2 * M_PI },
        // a rounded box: the faces, a quarter cylinder along each edge, a sphere at the corners
        { make_box( o, q, vec3( 1, 2, 3 ), 0.2 ), 88 + 24 * M_PI * 0.2 + 4 * M_PI * 0.04 },
        // a rounded cylinder: the caps, the side, and a quarter torus round each rim (Pappus)
        { make_cylinder( o, q, 1, 1, 0.2 ),
          2 * M_PI + 2 * M_PI * 1.2 * 2 + 2 * 2 * M_PI * ( 1 + 0.4 / M_PI ) * ( M_PI * 0.1 ) },
        // a rounded disc, thinly: both sides and a half torus round the rim
        { make_disc( o, q, 1, 0.02 ), 2 * M_PI + 2 * M_PI * ( 1 + 0.04 / M_PI ) * ( M_PI * 0.02 ) },
      };
      for( const auto &c : cases ) {
        debug_mesh m  = make_debug_mesh( c.s.core, err, a, work );
        mesh_stats st = stats( m );
        CHECK( st.outward );
        CHECK( st.unit_normals );
        CHECK( st.area <= c.area * ( 1 + 1e-9 ) );
        CHECK( st.area > c.area * 0.995 );
      }
    }

    TEST_CASE( "debug_mesh: the triangle budget" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena work( 1 << 20, 1 << 20, 1 << 28 ); // the scratch, apart from a
      debug_mesh m = make_debug_mesh( make_sphere( vec3( 0, 0, 0 ), 1 ).core, 1e-9, a, work, 1000 );
      CHECK( m.indices.count / 3 <= 1000 );
      CHECK( m.indices.count / 3 >= 320 );
    }


    // The work memory must be another arena than the mesh's, and all of it comes back.
    TEST_CASE( "make_debug_mesh: scratch apart from out, given back" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      mem::growing_arena work( 1 << 20, 1 << 20, 1 << 28 );
      const shape        s = make_box( vec3( 0, 0, 0 ), quat( 0, 0, 0, 1 ), vec3( 1, 2, 3 ), 0.2 );
      std::string        msg;
      try {
        make_debug_mesh( s.core, 0.01, a, a );
      } catch( const styx_test_mem_fail &e ) {
        msg = e.msg;
      }
      CHECK( msg.find( "styx: make_debug_mesh needs a scratch arena apart from out" ) == 0 );
      CHECK( a.pos() == 0 );
      const debug_mesh m = make_debug_mesh( s.core, 1e-3, a, work );
      CHECK( m.indices.count > 0 );
      CHECK( work.pos() == 0 );
      CHECK( work.high_water() > 0 );
    }
  } // namespace debug_mesh_test
} // namespace styx
