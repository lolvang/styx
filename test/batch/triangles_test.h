#pragma once

#include <cstring>

namespace styx {
  namespace batch_triangles_test {

    // The plane as computed with vec3, whose bits fan_planes documents.
    inline void plane_of(
      const vec3 &a, const vec3 &b, const vec3 &c, vec3 &normal, fp64 &offset
    ) {
      const vec3 n = cross( b - a, c - a );
      const fp64 l = len( n );
      normal       = l > 0 ? n / l : vec3( 0, 0, 0 );
      offset       = dot( normal, a );
    }

    inline bool same_bits( fp64 a, fp64 b ) { return std::memcmp( &a, &b, sizeof( fp64 ) ) == 0; }

    // A fan of n triangles round corner c, edges read with the given stride, against plane_of;
    // nothing written past n rounded up to batch::pad.
    inline bool fan_matches(
      const vec3 *points, const uint32 *edges, std::size_t stride, uint32 c, std::size_t n
    ) {
      static vec3       normals[64 + batch::pad + 1];
      static fp64       offsets[64 + batch::pad + 1];
      const std::size_t padded = ( n + batch::pad - 1 ) / batch::pad * batch::pad;
      normals[padded]          = vec3( 7, 7, 7 );
      offsets[padded]          = 7;
      batch::fan_planes( points, edges, stride, c, n, normals, offsets );
      bool ok = normals[padded].x == 7 && offsets[padded] == 7;
      for( std::size_t i = 0; i < n; ++i ) {
        vec3 normal;
        fp64 offset;
        plane_of(
          points[edges[i * stride]], points[edges[i * stride + 1]], points[c], normal, offset
        );
        ok = ok && same_bits( normals[i].x, normal.x ) && same_bits( normals[i].y, normal.y ) &&
             same_bits( normals[i].z, normal.z ) && same_bits( offsets[i], offset );
      }
      return ok;
    }

    TEST_CASE( "batch: fan_planes gives the same bits as vec3" ) {
      static vec3      points[64];
      static uint32    edges[4 * ( 64 + batch::pad )];
      xor_shift::Rng32 rng( 5 );
      for( vec3 &p : points ) {
        p = vec3( rng.drand( -10, 10 ), rng.drand( -10, 10 ), rng.drand( -10, 10 ) );
      }
      points[1] = points[0];                          // a triangle without area
      points[3] = points[2] * 0.5 + points[63] * 0.5; // a corner on the line to c
      for( std::size_t stride : { std::size_t( 2 ), std::size_t( 4 ) } ) {
        // Sizes round the lanes' widths; Quickhull's fans are mostly 3 to 8 long.
        for( std::size_t n = 1; n <= 13; ++n ) {
          for( std::size_t i = 0; i < n; ++i ) {
            edges[i * stride]     = uint32( ( 2 * i ) % 63 );
            edges[i * stride + 1] = uint32( ( 2 * i + 1 ) % 63 );
            if( stride == 4 ) {
              edges[i * stride + 2] = 99999; // record fields after the edge, never read as points
              edges[i * stride + 3] = 99999;
            }
          }
          for( std::size_t i = n; i < n + batch::pad - 1;
               ++i ) { // the padding repeats the last edge
            edges[i * stride]     = edges[( n - 1 ) * stride];
            edges[i * stride + 1] = edges[( n - 1 ) * stride + 1];
          }
          INFO( "stride " << stride << ", n = " << n );
          CHECK( fan_matches( points, edges, stride, 63, n ) );
        }
      }
    }
  } // namespace batch_triangles_test
} // namespace styx
