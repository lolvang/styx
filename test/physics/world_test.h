#pragma once
#include <cmath>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "../memory/region_helpers.h" // free_address, k_region, memory_dump

namespace styx {
  namespace physics_test {
    using namespace styx::physics;
    using geometric::shape;
    namespace geo = geometric;
    namespace ph  = physics::helpers;

    inline bool same_id( body_id a, body_id b ) {
      return a.slot == b.slot && a.generation == b.generation;
    }

    // The two arenas a world's contacts take turns in, and the one for those of sleeping bodies.
    struct contact_arenas {
      mem::growing_arena a, b, resting;
      contact_arenas()
      : a( 1 << 16, 1 << 16, 1 << 28 ), b( 1 << 16, 1 << 16, 1 << 28 ),
        resting( 1 << 16, 1 << 16, 1 << 28 ) {}
    };

    inline vec3 random_vec3( split_mix::Rng64 &rng ) {
      const fp64 x = rng.drand( -1, 1 ), y = rng.drand( -1, 1 ), z = rng.drand( -1, 1 );
      return vec3( x, y, z );
    }

    inline quat random_turn( split_mix::Rng64 &rng ) {
      const vec3 v = random_vec3( rng );
      return norm( quat( v.x, v.y, v.z, rng.drand( 0.1, 1 ) ) );
    }

    // One shape of every kind, turned and moved, the hulls of 40 random points.
    constexpr uint32 kind_count = 13;
    struct shape_kinds {
      shape s[kind_count];
    };
    inline shape_kinds every_kind( fp64 radius, mem::arena_ref hulls, mem::arena_ref scratch ) {
      split_mix::Rng64 rng( 11 );
      vec3             points[40];
      vec3f            pf[40];
      for( uint32 i = 0; i < 40; ++i ) {
        points[i] = random_vec3( rng );
        pf[i]     = vec3f( points[i] );
      }
      const vec3               p( 1, 2, 3 );
      const quat               q        = random_turn( rng );
      const geo::hull_data    *h        = geo::make_hull_data( points, 40, hulls, scratch ).hull;
      const geo::polygon_hull *polygons = geo::make_polygon_hull( points, 40, hulls, scratch ).hull;
      shape_kinds              k;
      k.s[0]  = geo::make_point( p, radius );
      k.s[1]  = geo::make_segment( p, q, 0.7, radius );
      k.s[2]  = geo::make_rectangle( p, q, 0.3, 0.8, radius );
      k.s[3]  = geo::make_disc( p, q, 0.6, radius );
      k.s[4]  = geo::make_ellipse( p, q, 0.4, 0.9, radius );
      k.s[5]  = geo::make_box( p, q, vec3( 0.2, 0.5, 0.9 ), radius );
      k.s[6]  = geo::make_ellipsoid( p, q, vec3( 0.3, 0.8, 0.5 ), radius );
      k.s[7]  = geo::make_cylinder( p, q, 0.6, 0.4, radius );
      k.s[8]  = geo::make_frustum( p, q, 0.6, 0.7, 0.2, radius );
      k.s[9]  = geo::make_hull( p, q, h, radius );
      k.s[10] = geo::make_hull( p, q, polygons, radius );
      k.s[11] = geo::make_hull( p, q, geo::make_hull_dataf( pf, 40, hulls, scratch ).hull, radius );
      k.s[12] =
        geo::make_hull( p, q, geo::make_polygon_hullf( pf, 40, hulls, scratch ).hull, radius );
      return k;
    }

    // Every kind of shape gets its mass and inertia from the shape's own properties, in its frame
    // and in the world; without a density, or without a volume, it is static.
    TEST_CASE( "physics_body_masses" ) {
      contact_arenas     contacts;
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 ), scratch( 1 << 16, 1 << 16, 1 << 26 );
      for( uint32 rounded = 0; rounded < 2; ++rounded ) {
        const shape_kinds k = every_kind( rounded * 0.1, memory, scratch );
        world w = make_world( 3 * kind_count, 0, memory, contacts.a, contacts.b, contacts.resting );
        for( uint32 i = 0; i < kind_count; ++i ) {
          const usize                before = scratch.pos();
          const body                &b      = *find_body( w, add_body( w, k.s[i], 700, scratch ) );
          const geo::mass_properties m      = shape_mass_estimate( k.s[i], scratch );
          CHECK( scratch.pos() == before );
          CHECK( b.position == k.s[i].position );
          CHECK( b.rotation == k.s[i].rotation );
          CHECK( b.core.type == geo::shape_type( i ) );
          CHECK( b.velocity == vec3( 0, 0, 0 ) );
          CHECK( b.angular_velocity == vec3( 0, 0, 0 ) );
          CHECK( b.awake_inverse_mass == b.inverse_mass );
          CHECK( is_static( b ) == ( m.volume == 0 ) );
          if( m.volume > 0 ) {
            CHECK( b.inverse_mass * 700 * m.volume == Approx( 1 ).epsilon( 1e-12 ) );
            CHECK( close( b.inertia_local * b.inverse_inertia_local, mat3::identity() ) );
            CHECK( close( b.inertia_local, m.inertia * 700 ) );
            // turned into the world and back, a spin meets the same inertia
            const vec3 spin( 0.3, -0.5, 0.8 );
            const vec3 there =
              rotate( b.inverse_inertia_local * rotate( spin, conj( b.rotation ) ), b.rotation );
            CHECK( len( b.inverse_inertia * spin - there ) < 1e-12 * len( there ) );
          } else {
            CHECK( b.inverse_inertia == mat3( 0.0 ) );
          }
          // given the exact mass, it has that
          const geo::mass_properties exact = shape_mass_properties( k.s[i], scratch );
          const body_id              given = add_body( w, k.s[i], exact, 700, scratch );
          const body                &g     = *find_body( w, given );
          CHECK( is_static( g ) == ( exact.volume == 0 ) );
          if( exact.volume > 0 ) {
            CHECK( g.inverse_mass * 700 * exact.volume == Approx( 1 ).epsilon( 1e-12 ) );
            CHECK( close( g.inertia_local, exact.inertia * 700 ) );
          }
          const body &still = *find_body( w, add_body( w, k.s[i], 0, scratch ) );
          CHECK( is_static( still ) );
          CHECK( still.inverse_inertia == mat3( 0.0 ) );
        }
      }
      // even inertia needs no gyroscopic step, a long box's does
      world       w = make_world( 2, 0, memory, contacts.a, contacts.b, contacts.resting );
      const quat  q = quat::identity();
      const vec3  o( 0, 0, 0 );
      const shape cube  = geo::make_box( o, q, vec3( 1, 1, 1 ) );
      const shape plank = geo::make_box( o, q, vec3( 1, 0.1, 0.3 ) );
      CHECK_FALSE( find_body( w, add_body( w, cube, 1, scratch ) )->gyroscopic );
      CHECK( find_body( w, add_body( w, plank, 1, scratch ) )->gyroscopic );
    }

    // No support point lies outside a body's bound, and the bound is no larger than it need be.
    TEST_CASE( "physics_body_bounds" ) {
      contact_arenas     contacts;
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 ), scratch( 1 << 16, 1 << 16, 1 << 26 );
      split_mix::Rng64   rng( 5 );
      for( uint32 rounded = 0; rounded < 2; ++rounded ) {
        const shape_kinds k = every_kind( rounded * 0.1, memory, scratch );
        world w = make_world( kind_count, 0, memory, contacts.a, contacts.b, contacts.resting );
        for( uint32 i = 0; i < kind_count; ++i ) {
          const body &b    = *find_body( w, add_body( w, k.s[i], 1, scratch ) );
          fp64        most = 0;
          for( uint32 n = 0; n < 4000; ++n ) {
            most = std::fmax( most, len( support( b.core, random_vec3( rng ) ) ) );
          }
          CAPTURE( i );
          CHECK( most <= b.bound );
          CHECK( most >= 0.99 * b.bound );
        }
      }
    }

    // A slot is taken again after its body is removed, and the old id then finds nothing.
    TEST_CASE( "physics_body_ids" ) {
      contact_arenas     contacts;
      mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 ), scratch( 1 << 16, 1 << 16, 1 << 26 );
      world              w = make_world( 3, 0, memory, contacts.a, contacts.b, contacts.resting );
      const shape        s = geo::make_sphere( vec3( 0, 1, 0 ), 0.5 );
      CHECK( find_body( w, body_id{ 0, 0 } ) == nullptr );
      const body_id a = add_body( w, s, 1, scratch ), b = add_body( w, s, 1, scratch );
      const body_id c = add_body( w, s, 1, scratch );
      CHECK( w.body_count == 3 );
      CHECK( find_body( w, a ) == w.bodies + a.slot );
      CHECK( same_id( id_of_body( w, b.slot ), b ) );
      CHECK( find_body( w, body_id{ 0, 0 } ) == nullptr );
      CHECK( find_body( w, body_id{ 3, 1 } ) == nullptr );
      CHECK_THROWS_AS( add_body( w, s, 1, scratch ), styx_test_mem_fail );

      find_body( w, b )->velocity = vec3( 1, 2, 3 );
      CHECK( remove_body( w, b ) );
      CHECK_FALSE( remove_body( w, b ) );
      CHECK( find_body( w, b ) == nullptr );
      // the free slot looks like a static body, for loops over all of them
      CHECK_FALSE( w.bodies[b.slot].used );
      CHECK( is_static( w.bodies[b.slot] ) );

      const body_id d = add_body( w, s, 1, scratch );
      CHECK( d.slot == b.slot );
      CHECK( d.generation != b.generation );
      CHECK( find_body( w, b ) == nullptr );
      CHECK( find_body( w, d )->velocity == vec3( 0, 0, 0 ) );
      CHECK( w.body_count == 3 );
      CHECK( find_body( w, a ) != nullptr );
      CHECK( find_body( w, c ) != nullptr );

      // a generation that runs over leaves out 0, which zeroed ids have
      w.bodies[d.slot].generation = 0xFFFFFFFFu;
      CHECK( remove_body( w, body_id{ d.slot, 0xFFFFFFFFu } ) );
      CHECK( add_body( w, s, 1, scratch ).generation == 1 );
    }

    // A world takes what make_world's comment says, and nothing more as bodies and joints come and
    // go.
    TEST_CASE( "physics_world_memory" ) {
      contact_arenas contacts;
      const uint32   joints[5] = { 0, 1, 64, 65, 1000 };
      for( uint32 k = 0; k < 5; ++k ) {
        mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 );
        world w = make_world( 100, joints[k], memory, contacts.a, contacts.b, contacts.resting );
        const usize n = joints[k];
        CHECK( w.body_capacity == 100 );
        const usize broad  = sizeof( geometric::box_node ) + sizeof( geometric::tree_item ) +
                             sizeof( broad_body ) + sizeof( geometric::axis_box ) + 150;
        const usize bodies = 100 * ( sizeof( body ) + 17 + broad );
        const usize each   = sizeof( joint ) + 4;
        CHECK( memory.pos() >= bodies + n * each + n * 20 * 4 / 3 );
        CHECK( memory.pos() <= bodies + n * each + n * 20 * 8 / 3 + 300 );
      }
      mem::growing_arena  memory( 1 << 16, 1 << 16, 1 << 26 );
      broad_phase_options o;
      o.enabled = false;
      make_world( 100, 0, memory, contacts.a, contacts.b, contacts.resting, o );
      CHECK( memory.pos() <= 100 * ( sizeof( body ) + 17 ) + 200 );
    }

    // A world in a region, with a hull in it too, is dumped and restored whole: ids still find
    // their bodies and joints, freed slots are taken as before, and the hull is there.
    TEST_CASE( "physics_world_dump_and_restore" ) {
      using namespace region_test;
      typed_growing_arena<char> buffer( 1 << 20, 1 << 20, usize( 1 ) << 30 );
      mem::growing_arena        scratch( 1 << 16, 1 << 16, 1 << 26 );
      const region_layout       layout  = { physics::layout_fingerprint(), 1 };
      char *const               address = free_address( k_region );
      memory_dump               d       = { nullptr, 0, usize( 64 ) << 20, 0, SIZE_MAX };
      d.bytes                           = buffer.push_array( d.cap );
      body_id  hull, gone, ball;
      joint_id hinge;
      fp64     bound;
      {
        region      r( place_at{ address }, k_region, 4 );
        arena_ref   memory = r.add_arena( 1 << 16, 1 << 16, 16 << 20 );
        arena_ref   at_a   = r.add_arena( 1 << 16, 1 << 16, 1 << 20 );
        arena_ref   at_b   = r.add_arena( 1 << 16, 1 << 16, 1 << 20 );
        arena_ref   at_c   = r.add_arena( 1 << 16, 1 << 16, 1 << 20 );
        shape_kinds k      = every_kind( 0.05, memory, scratch );
        void       *place  = memory.push_bytes( sizeof( world ), alignof( world ) );
        world      *w      = new( place ) world( make_world( 8, 4, memory, at_a, at_b, at_c ) );
        r.set_root( 0, w );
        gone  = add_body( *w, k.s[5], 1, scratch );
        hull  = add_body( *w, k.s[9], 1, scratch );
        ball  = add_body( *w, k.s[0], 1, scratch );
        hinge = add_hinge( *w, hull, ball, vec3( 1, 2, 3 ), vec3( 0, 1, 0 ) );
        bound = find_body( *w, hull )->bound;
        remove_body( *w, gone );
        REQUIRE( r.dump( write_memory, &d, layout ) );
      }
      restored_region back = region::restore( read_memory, &d, layout );
      REQUIRE( back.status == region_restored );
      world &w = *static_cast<world *>( back.r.root( 0 ) );
      REQUIRE( find_body( w, hull ) != nullptr );
      CHECK( find_body( w, gone ) == nullptr );
      CHECK( geometric::bound_of( find_body( w, hull )->core ) == bound );
      REQUIRE( find_joint( w, hinge ) != nullptr );
      CHECK( find_joint( w, hinge )->b == ball.slot );
      const body_id next = add_body( w, geo::make_sphere( vec3( 0, 0, 0 ), 1 ), 1, scratch );
      CHECK( next.slot == gone.slot );
      CHECK( next.generation == gone.generation + 1 );
      CHECK( remove_body( w, ball ) );
      CHECK( find_joint( w, hinge ) == nullptr );
    }

    // The text of one of the library's files, by its path from the repository's root, where the
    // tests are run, or else from where this file was compiled. Empty when there is none.
    inline std::string source_text( const std::string &path ) {
      const std::string here     = __FILE__;
      const usize       slash    = here.find_last_of( "/\\" );
      const std::string up       = slash == std::string::npos ? "" : here.substr( 0, slash + 1 );
      const std::string tries[2] = { path, up + "../../" + path };
      for( const std::string &name : tries ) {
        std::ifstream in( name, std::ios::binary );
        if( in ) {
          return std::string(
            std::istreambuf_iterator<char>( in ), std::istreambuf_iterator<char>()
          );
        }
      }
      return std::string();
    }

    // The names of the members that the text declares in a struct of plain members: each statement
    // a type of one word and then the names, which may be arrays or have a value.
    inline std::vector<std::string> members_declared(
      const std::string &text, const std::string &name
    ) {
      std::vector<std::string> names;
      const usize              from = text.find( "struct " + name + " {" );
      const usize              end  = from == std::string::npos ? from : text.find( "};", from );
      if( end == std::string::npos ) {
        return names;
      }
      std::string body = text.substr( from, end - from );
      body             = body.substr( body.find( '{' ) + 1 );
      for( usize at = body.find( "//" ); at != std::string::npos; at = body.find( "//", at ) ) {
        const usize line = body.find( '\n', at );
        body.erase( at, line == std::string::npos ? line : line - at );
      }
      const auto        least = []( usize a, usize b ) { return a < b ? a : b; };
      const char *const space = " \t\r\n";
      for( usize at = 0; at < body.size(); ) {
        const usize stop  = least( body.find( ';', at ), body.size() );
        const usize first = body.find_first_not_of( space, at );
        const usize type  = first < stop ? body.find_first_of( space, first ) : stop;
        for( usize n = type; n < stop; ) {
          const usize comma = least( body.find( ',', n ), stop );
          const usize begin = body.find_first_not_of( space, n );
          const usize last  = least( body.find_first_of( "[= \t\r\n", begin ), comma );
          if( begin < last ) {
            names.push_back( body.substr( begin, last - begin ) );
          }
          n = comma + 1;
        }
        at = stop + 1;
      }
      return names;
    }

    // The layout fingerprint lists every member of the structs it covers, so that one that moves
    // or changes size gives another fingerprint. It is kept by hand: a new member goes there too.
    TEST_CASE( "physics_layout_lists_every_member" ) {
      const std::string layout = source_text( "src/physics/layout.h" );
      const char *const types[2][2] =
        { { "broad_phase_options", "src/physics/broad_phase.h" },
          { "avbd_joint_memory", "src/physics/avbd.h" } };
      REQUIRE( !layout.empty() );
      for( const char *const *type : types ) {
        const std::string              name    = type[0];
        const std::vector<std::string> members = members_declared( source_text( type[1] ), name );
        REQUIRE( members.size() > 1 );
        for( const std::string &member : members ) {
          CAPTURE( name, member );
          CHECK(
            layout.find( "STYX_LAYOUT_FIELD( h, " + name + ", " + member + " )" ) !=
            std::string::npos
          );
        }
      }
    }
  } // namespace physics_test
} // namespace styx
