// How many contacts blocks in pieces get, by how many pieces they are in and how they lie, and what
// those cost a step: one for each normal, or one for each two parts.
//
//   grow     blocks cracked into 1 to 512 cells: flat, on another, on an edge, in a heap
//   threads  the heap again, on 8 threads
//
// Without a name it does both. With "parts" after the name there is a contact for each two parts.

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "../../src/styx.h"
#include "../compiler.h"
#include "../scenes/parts.h"

using namespace styx;

namespace {
  constexpr fp64   half_side = 0.5; // of a block's side, m
  constexpr fp64   step_time = 1.0 / 60;
  constexpr uint32 steps = 140, counted = 40; // the last ones are counted

  enum how : uint32 { lies_flat, on_another, on_edge, in_heap, hows };
  const char *const names[hows] = { "flat on a floor", "face to face", "on an edge", "heap of 36" };

  struct stage {
    mem::growing_arena  memory, scratch, a, b, resting, kept_a, kept_b, kept;
    physics::world      w;
    physics::avbd_state avbd;
    explicit stage( uint32 bodies )
    : memory( 1 << 20, 1 << 20, 1 << 30 ), scratch( 1 << 20, 1 << 20, 1 << 30 ),
      a( 1 << 20, 1 << 20, 1 << 30 ), b( 1 << 20, 1 << 20, 1 << 30 ),
      resting( 1 << 16, 1 << 16, 1 << 28 ), kept_a( 1 << 20, 1 << 20, 1 << 30 ),
      kept_b( 1 << 20, 1 << 20, 1 << 30 ), kept( 1 << 16, 1 << 16, 1 << 28 ),
      w( physics::make_world( bodies, 0, memory, a, b, resting ) ),
      avbd( physics::make_avbd_state( w, memory, kept_a, kept_b, kept ) ) {}
  };

  void fill( stage &s, how h, const geometric::shape &block ) {
    using geometric::make_box;
    const quat level = quat::identity();
    physics::add_body( s.w, make_box( vec3( 0, -1, 0 ), level, vec3( 20, 1, 20 ) ), 0, s.scratch );
    geometric::shape c = block;
    c.position         = vec3( 0, half_side - 0.001, 0 );
    if( h == on_edge ) {
      c.rotation = norm( quat( 0, 0, std::tan( 0.39269908169872414 ), 1 ) ); // 45 degrees
      c.position = vec3( 0, half_side * std::sqrt( 2.0 ) - 0.001, 0 );
    }
    if( h != in_heap ) {
      physics::add_body( s.w, c, 1000, s.scratch );
    }
    if( h == on_another ) { // turned, so that its cells don't lie on their likes
      c.rotation = norm( quat( 0, 1, 0, 1 ) );
      c.position = vec3( 0.03, 3 * half_side - 0.002, 0.02 );
      physics::add_body( s.w, c, 1000, s.scratch );
    }
    if( h == in_heap ) {
      xor_shift::Rng32 rng( 11 );
      for( uint32 i = 0; i < 36; ++i ) {
        c.position = vec3( ( i % 3 ) * 1.8 - 1.8, 1 + ( i / 9 ) * 1.8, ( i / 3 % 3 ) * 1.8 - 1.8 );
        c.rotation = norm(
          quat( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( 0.1, 1 ) )
        );
        physics::add_body( s.w, c, 1000, s.scratch );
      }
      // walls, so that it stays one
      for( uint32 i = 0; i < 4; ++i ) {
        const fp64 side = i & 1 ? 1 : -1;
        const vec3 at   = i & 2 ? vec3( 0, 5, side * 3.5 ) : vec3( side * 3.5, 5, 0 );
        const vec3 size = i & 2 ? vec3( 4, 5, 0.5 ) : vec3( 0.5, 5, 4 );
        physics::add_body( s.w, make_box( at, level, size ), 0, s.scratch );
      }
    }
  }

  struct counts {
    fp64   pairs; // of bodies that touch
    fp64   contacts, points;
    fp64   normals;                    // that differ by more than 5 degrees, of each pair of bodies
    fp64   held;                       // points left with at most four for each of those normals
    fp64   most;                       // contacts of one pair
    fp64   search, seams, solver, all; // ms
    uint32 lost;                       // bodies that are no longer where the others are
  };

  // What the contacts of the world come to, each pair of bodies by itself.
  counts look( const physics::contact_set &c, uint32 above ) {
    counts r = {};
    for( uint32 i = 0; i < c.count; ) {
      uint32 end = i;
      while( end < c.count && c.keys[end].a == c.keys[i].a && c.keys[end].b == c.keys[i].b ) {
        ++end;
      }
      if( c.keys[i].b <= above && c.keys[i].a <= above ) {
        i = end; // the lower block on the floor
        continue;
      }
      vec3   normals[64];
      uint32 points[64] = {}, count = 0;
      for( uint32 k = i; k < end; ++k ) {
        const vec3 n = c.manifolds[k].normal;
        uint32     j = 0;
        while( j < count && dot( n, normals[j] ) < 0.99619469809 ) {
          ++j;
        }
        if( j == count && count < 64 ) {
          normals[count++] = n;
        }
        points[std::min( j, 63u )] += c.keys[k].count;
        r.points += c.keys[k].count;
      }
      for( uint32 j = 0; j < count; ++j ) {
        r.held += std::min( points[j], 4u );
      }
      r.normals += count;
      r.pairs += 1;
      r.contacts += end - i;
      r.most = std::max( r.most, fp64( end - i ) );
      i      = end;
    }
    return r;
  }

  fp64 median( fp64 *t, uint32 n ) {
    std::sort( t, t + n );
    return t[n / 2];
  }

  bool merged = true; // one contact for each normal, or one for each two parts

  counts run(
    how h, const geometric::shape &block, physics::solver_kind solver, thr::worker *threads
  ) {
    stage s( 80 );
    fill( s, h, block );
    physics::step_options o;
    o.solver                      = solver;
    o.contacts.cap.merged.enabled = merged;
    const uint32 above            = h == on_another ? 1 : 0;
    const uint32 many             = h == on_edge ? 1 : steps; // it would fall over
    counts       sum              = {};
    fp64         t[4][counted];
    uint32       n = 0;
    for( uint32 i = 0; i < many; ++i ) {
      timer::Timer clock;
      clock.tick();
      const usize mark = s.scratch.pos();
      const auto  pairs =
        physics::find_pairs( s.w, o.contacts.reach, step_time, s.scratch, threads );
      const fp64 first = clock.tick();
      physics::find_contacts( s.w, pairs, o.contacts, step_time, s.scratch, threads );
      const fp64 search = clock.tick();
      physics::drop_covered_contacts( s.w, o.seams, s.scratch );
      const fp64 seams = clock.tick();
      if( i + counted >= many ) {
        const counts c = look( s.w.contacts, above );
        sum.pairs += c.pairs;
        sum.contacts += c.contacts;
        sum.points += c.points;
        sum.normals += c.normals;
        sum.held += c.held;
        sum.most = std::max( sum.most, c.most );
      }
      clock.tick();
      if( solver == physics::solver_avbd ) {
        physics::avbd_step( s.w, s.avbd, step_time, o.avbd, s.scratch, threads );
      } else {
        physics::soft_step( s.w, step_time, o.soft, s.scratch, threads );
      }
      const fp64 solve = clock.tick();
      s.scratch.pop( s.scratch.pos() - mark );
      physics::update_boxes( s.w, s.scratch, threads );
      const fp64 last = clock.tick();
      if( i + counted >= many ) {
        t[0][n]   = search * 1000;
        t[1][n]   = seams * 1000;
        t[2][n]   = solve * 1000;
        t[3][n++] = ( first + search + seams + solve + last ) * 1000;
      }
    }
    for( fp64 *x : { &sum.pairs, &sum.contacts, &sum.points, &sum.normals, &sum.held } ) {
      *x /= n;
    }
    sum.search = median( t[0], n );
    sum.seams  = median( t[1], n );
    sum.solver = median( t[2], n );
    sum.all    = median( t[3], n );
    sum.lost   = 0;
    for( uint32 i = 1; i < s.w.body_count; ++i ) {
      const vec3 &at = s.w.bodies[i].position;
      sum.lost += at.y > 0 && at.y < 12 && std::fabs( at.x ) < 4 && std::fabs( at.z ) < 4 ? 0 : 1;
    }
    return sum;
  }

  constexpr uint32 cells[] = { 1, 8, 27, 64, 125, 216, 512 };

  // The blocks, each made once.
  struct blocks {
    mem::growing_arena memory, scratch;
    geometric::shape   of[7];
    blocks() : memory( 1 << 20, 1 << 20, 1 << 30 ), scratch( 1 << 20, 1 << 20, 1 << 30 ) {
      of[0] = geometric::make_box( vec3( 0 ), quat::identity(), vec3( half_side ) );
      for( uint32 i = 1; i < 7; ++i ) {
        split_mix::Rng64 rng( 5 + cells[i] );
        of[i] = scenes::make_cracked( half_side, cells[i], rng, memory, scratch );
      }
    }
  };

  void grow( const blocks &b ) {
    std::printf(
      "Per pair of bodies that touch: contacts (the most of one pair), points, normals that differ "
      "by more than 5 degrees, and the points left with four for each of those. Then ms a step.\n\n"
      "| how | pieces | pairs | contacts | per piece | most | points | normals | left | search | "
      "seams | soft step | whole step | AVBD | whole step | lost |\n"
      "|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|\n"
    );
    for( uint32 h = 0; h < hows; ++h ) {
      for( uint32 k = 0; k < 7; ++k ) {
        const uint32 n = cells[k];
        const counts c = run( how( h ), b.of[k], physics::solver_soft, nullptr );
        const counts d = run( how( h ), b.of[k], physics::solver_avbd, nullptr );
        const fp64   p = std::fmax( c.pairs, 1 );
        std::printf(
          "| %s | %u | %.0f | %.1f | %.3f | %.0f | %.1f | %.1f | %.1f | %.3f | %.3f | %.3f | %.3f "
          "| %.3f | %.3f | %u, %u |\n",
          names[h], n, c.pairs, c.contacts / p, c.contacts / p / n, c.most, c.points / p,
          c.normals / p, c.held / p, c.search, c.seams, c.solver, c.all, d.solver, d.all, c.lost,
          d.lost
        );
        std::fflush( stdout );
      }
    }
  }

  void on_threads( const blocks &b ) {
    mem::growing_arena memory( 1 << 16, 1 << 16, 1 << 26 );
    thr::pool_options  how_many;
    how_many.threads = 8;
    thr::pool pool( memory, how_many );
    std::printf(
      "\nThe heap on 8 threads, ms a step.\n\n| pieces | search | seams | soft step | whole step | "
      "AVBD | whole step |\n|---:|---:|---:|---:|---:|---:|---:|\n"
    );
    for( uint32 k = 0; k < 7; ++k ) {
      const uint32 n = cells[k];
      const counts c = run( in_heap, b.of[k], physics::solver_soft, &pool.outside );
      const counts d = run( in_heap, b.of[k], physics::solver_avbd, &pool.outside );
      std::printf(
        "| %u | %.3f | %.3f | %.3f | %.3f | %.3f | %.3f |\n", n, c.search, c.seams, c.solver, c.all,
        d.solver, d.all
      );
      std::fflush( stdout );
    }
  }
} // namespace

int main( int argc, char **argv ) {
  const char *which = argc > 1 ? argv[1] : "";
  merged            = argc < 3 || std::strcmp( argv[2], "parts" ) != 0;
  const blocks b;
  if( which[0] == 0 || std::strcmp( which, "grow" ) == 0 ) {
    grow( b );
  }
  if( which[0] == 0 || std::strcmp( which, "threads" ) == 0 ) {
    on_threads( b );
  }
  return 0;
}
