#pragma once
// What the `furniture` scene is made of: bodies of several parts (geometric/combined.h).
#include "../../src/styx.h"
#include <cmath>

namespace scenes {
  using namespace styx;
  using geometric::shape;

  inline geometric::combined_placed make_table( mem::arena_ref arena, mem::arena_ref scratch ) {
    const quat level = quat::identity();
    shape      parts[5];
    parts[0] = geometric::make_box( vec3( 0, 0.95, 0 ), level, vec3( 0.9, 0.05, 0.55 ) );
    for( uint32 i = 0; i < 4; ++i ) {
      const vec3 at( i & 1 ? 0.82 : -0.82, 0.45, i & 2 ? 0.47 : -0.47 );
      parts[1 + i] = geometric::make_box( at, level, vec3( 0.05, 0.45, 0.05 ) );
    }
    return geometric::make_combined( parts, 5, arena, scratch );
  }

  inline geometric::combined_placed make_ell( mem::arena_ref arena, mem::arena_ref scratch ) {
    const quat level = quat::identity();
    shape      parts[2];
    parts[0] = geometric::make_box( vec3( 0, 0.15, 0 ), level, vec3( 0.75, 0.15, 0.15 ) );
    parts[1] = geometric::make_box( vec3( -0.6, 0.7, 0 ), level, vec3( 0.15, 0.4, 0.15 ) );
    return geometric::make_combined( parts, 2, arena, scratch );
  }

  // Tiles over the lower half of a ball.
  inline geometric::combined_placed make_bowl(
    fp64 radius, uint32 count, mem::arena_ref arena, mem::arena_ref scratch
  ) {
    const usize mark  = scratch.pos();
    shape      *parts = scratch.push_array<shape>( count );
    const fp64  side  = 0.55 * radius * std::sqrt( 6.283185307179586 / count );
    for( uint32 i = 0; i < count; ++i ) {
      const fp64 y = -( i + 0.5 ) / count, r = std::sqrt( 1 - y * y ), a = 2.399963229728653 * i;
      const vec3 way( r * std::cos( a ), y, r * std::sin( a ) );
      const vec3 axis = cross( vec3( 0, 1, 0 ), way );
      const quat turn = norm( quat( axis.x, axis.y, axis.z, 1 + way.y ) ); // y to way
      parts[i]        = geometric::make_box( way * radius, turn, vec3( side, 0.04, side ) );
    }
    const geometric::combined_placed c = geometric::make_combined( parts, count, arena, scratch );
    scratch.pop( scratch.pos() - mark );
    return c;
  }

  // A block broken into the cells round random points, which fill it: what breaking gives.
  inline geometric::combined_placed make_cracked(
    fp64 half, uint32 count, split_mix::Rng64 &rng, mem::arena_ref arena, mem::arena_ref scratch
  ) {
    const usize            mark  = scratch.pos();
    const shape            block = geometric::make_box( vec3( 0 ), quat::identity(), vec3( half ) );
    shape                 *parts = scratch.push_array<shape>( count );
    vec3                  *points = scratch.push_array<vec3>( count );
    geometric::hull_plane *planes = scratch.push_array<geometric::hull_plane>( count );
    for( uint32 i = 0; i < count; ++i ) {
      points[i].x = rng.drand( -half, half );
      points[i].y = rng.drand( -half, half );
      points[i].z = rng.drand( -half, half );
    }
    for( uint32 i = 0; i < count; ++i ) {
      uint32 n = 0;
      for( uint32 j = 0; j < count; ++j ) {
        if( j != i ) {
          const vec3 way = norm( points[j] - points[i] );
          planes[n++]    = { way, dot( way, ( points[i] + points[j] ) * 0.5 ) };
        }
      }
      parts[i] = geometric::clip_shape( block, planes, n, arena, scratch ).placed;
    }
    const geometric::combined_placed c = geometric::make_combined( parts, count, arena, scratch );
    scratch.pop( scratch.pos() - mark );
    return c;
  }
} // namespace scenes
