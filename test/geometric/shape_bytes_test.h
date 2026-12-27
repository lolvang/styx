#pragma once
#include <cmath>
#include <limits>

namespace styx {
  namespace shape_bytes_test {
    using namespace geometric;
    using gjk_test::random_point;
    using gjk_test::random_shape;

    // Every kind of shape comes back as the same shape, and hulls as the caller's.
    TEST_CASE( "shape bytes: round trips" ) {
      mem::growing_arena a( 1 << 16, 1 << 16, 1 << 26 );
      xor_shift::Rng32   rng( 11 );
      named_hull         table[8];
      for( uint32 i = 0; i < 8; ++i ) {
        table[i] = named_hull{ 1000 - 7 * i, random_shape( rng, shape_hull, false, 1, a ).core };
      }
      const col::slice<const named_hull> hulls{ table, 8 };
      const hulls_by_data                by_data = sort_by_data( hulls, a );
      const hulls_by_name                by_name = sort_by_name( hulls, a );
      uint8                              bytes[52];
      for( uint32 i = 0; i < 400; ++i ) {
        shape x = random_shape( rng, i % 10, i % 3 == 0, 1, a );
        if( x.core.type == shape_hull ) {
          const fp64 radius = x.core.radius;
          x.core            = table[i / 10 % 8].core;
          x.core.radius     = radius;
        }
        mem::byte_stream to = mem::write_stream( bytes, sizeof bytes );
        REQUIRE( write_core( to, x.core, by_data ) );
        REQUIRE( !to.ended );
        mem::byte_stream    from = mem::read_stream( bytes, to.at );
        const read_core_res r    = read_core( from, by_name );
        REQUIRE( r.status == read_core_ok );
        CHECK( from.at == to.at );
        shape y  = x;
        y.core   = r.core;
        bool all = r.core.type == x.core.type && r.core.radius == x.core.radius;
        for( uint32 k = 0; k < 20; ++k ) {
          const vec3 d = random_point( rng, 1 );
          all          = all && support( x, d ) == support( y, d );
        }
        CHECK( all );
        for( usize size = 0; size < to.at; ++size ) {
          mem::byte_stream cut = mem::read_stream( bytes, size );
          CHECK( read_core( cut, by_name ).status == read_core_damaged );
        }
      }
    }

    TEST_CASE( "shape bytes: refused" ) {
      mem::growing_arena  a( 1 << 16, 1 << 16, 1 << 26 );
      xor_shift::Rng32    rng( 12 );
      const named_hull    known{ 5, random_shape( rng, shape_hull, false, 1, a ).core };
      const hulls_by_data by_data = sort_by_data( { &known, 1 }, a );
      const hulls_by_name none    = sort_by_name( { nullptr, 0 }, a );
      uint8               bytes[52];
      mem::byte_stream    s = mem::write_stream( bytes, sizeof bytes );
      CHECK( write_core( s, known.core, by_data ) );
      s = mem::read_stream( bytes, sizeof bytes );
      CHECK( read_core( s, none ).status == read_core_unknown );
      s = mem::write_stream( bytes, sizeof bytes );
      CHECK( !write_core( s, random_shape( rng, shape_hull, false, 1, a ).core, by_data ) );
      const fp64 wrong[3] = { -1, std::nan( "" ), std::numeric_limits<fp64>::infinity() };
      for( fp64 radius : wrong ) {
        uint32 type = shape_box;
        s           = mem::write_stream( bytes, sizeof bytes );
        mem::pass( s, type );
        mem::pass( s, radius );
        s = mem::read_stream( bytes, sizeof bytes );
        CHECK( read_core( s, none ).status == read_core_damaged );
      }
      uint32 type = 13;
      s           = mem::write_stream( bytes, sizeof bytes );
      mem::pass( s, type );
      s = mem::read_stream( bytes, sizeof bytes );
      CHECK( read_core( s, none ).status == read_core_damaged );
    }
  } // namespace shape_bytes_test
} // namespace styx
