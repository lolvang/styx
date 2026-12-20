// GJK and EPA against MPR, after the randomized benchmark of the thesis behind styx's collision
// code ("Real-time Collision Detection with Implicit Objects", 2010): the same five shapes (box,
// ellipsoid, round box, a hull of 50 random points, cone), random orientations, and a sweep over
// how far apart the shapes are, so the share of intersecting pairs goes from 0 to 1.
//
// For each distance it times, over the same pairs:
//   gjk_int    gjk_intersect( a, b )                GJK, stops when the answer is known
//   mpr_int    mpr_intersect( a, b )
//   contact    gjk_epa_contact( a, b, scratch, 0 )  GJK distance, EPA when the cores overlap
//   contact_m  gjk_epa_contact( a, b, scratch )     the same with the default margin, 0.01
//   mpr_pen    mpr_penetration( a, b )
// and reports the share that intersect, the mean iterations (GJK's, EPA's after them, MPR's),
// how often MPR and GJK disagree on intersection (should be never), and MPR's depth against
// the least depth gjk_epa_contact() finds (1 = the same; MPR measures along the ray between the
// centres, so it is at least the least depth).
//
// Times are ns per query, the fastest of `runs` passes over the pairs.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx;
using namespace styx::geometric;

const int pairs_per_row = 4000;
const int rows          = 11;
const int runs          = 5;

static quat random_rotation( xor_shift::Rng32 &rng ) {
  quat q;
  do {
    q = quat( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
  } while( dot( q, q ) > 1 || dot( q, q ) < 1e-6 );
  return norm( q );
}

static vec3 random_unit( xor_shift::Rng32 &rng ) {
  vec3 v;
  do {
    v = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
  } while( len( v ) > 1 || len( v ) < 0.1 );
  return v / len( v );
}

// The five shapes at the origin, each about 1 across.
static shape make_kind( int kind, const quat &q, const hull_data *hull ) {
  const vec3 o( 0, 0, 0 );
  switch( kind ) {
    case 0: {
      return make_box( o, q, vec3( 0.5, 0.4, 0.3 ) );
    } break;
    case 1: {
      return make_ellipsoid( o, q, vec3( 0.6, 0.4, 0.3 ) );
    } break;
    case 2: {
      return make_box( o, q, vec3( 0.4, 0.3, 0.2 ), 0.1 );
    } break;
    case 3: {
      return make_hull( o, q, hull );
    } break;
  }
  return make_frustum( o, q, 1.0, 0.5, 0.0 );
}

static const char *kind_name[5] = { "box", "ellipsoid", "round box", "hull", "cone" };

struct row_result {
  double ns[5];
  double inside;
  double gjk_its, epa_its, mpr_its;
  int    disagree, mpr_fail, epa_fail;
  double depth_ratio;
};

volatile double g_sink;

int main( int argc, char **argv ) {
  bool kit = argc > 1 && strcmp( argv[1], "kit" ) == 0;
  (void)kit;
  mem::growing_arena arena( 1 << 20, 1 << 20, 1 << 26 );
  mem::growing_arena scratch( 1 << 16, 1 << 16, 1 << 26 );
  xor_shift::Rng32   rng( 2010 );

  vec3 pts[50];
  for( int i = 0; i < 50; ++i ) {
    pts[i] = random_unit( rng ) * rng.drand( 0.2, 0.5 );
  }
  const hull_data *hull = make_hull_data( pts, 50, arena, arena ).hull;

  static shape xs[pairs_per_row], ys[pairs_per_row];
  std::printf(
    "Shapes: %s, %s, %s, %s (50 points, %u vertices), %s; %d random pairs per row.\n", kind_name[0],
    kind_name[1], kind_name[2], kind_name[3], hull->vertex_count, kind_name[4], pairs_per_row
  );
  std::printf( "Times in ns per query (fastest of %d passes), lower is better.\n\n", runs );
  std::printf(
    "%5s %6s | %8s %8s %8s %9s %8s | %5s %5s %5s | %4s %4s | %6s\n", "dist", "inside", "gjk_int",
    "mpr_int", "contact", "contact_m", "mpr_pen", "gjk", "epa", "mpr", "dis", "fail", "depth"
  );

  for( int row = 0; row < rows; ++row ) {
    // Centres from 0 to 1.5 apart: from always overlapping to rarely.
    const fp64 dist = 1.5 * row / ( rows - 1 );
    for( int i = 0; i < pairs_per_row; ++i ) {
      xs[i]          = make_kind( i % 5, random_rotation( rng ), hull );
      ys[i]          = make_kind( ( i / 5 ) % 5, random_rotation( rng ), hull );
      ys[i].position = random_unit( rng ) * dist;
    }

    row_result r;
    std::memset( &r, 0, sizeof( r ) );
    int    inside = 0, deep = 0, ratio_n = 0;
    double ratio = 0;
    for( int i = 0; i < pairs_per_row; ++i ) {
      const bool            g = gjk_intersect( xs[i], ys[i] );
      const bool            m = mpr_intersect( xs[i], ys[i] );
      const contact_res     c = gjk_epa_contact( xs[i], ys[i], scratch, 0.0 );
      const penetration_res p = mpr_penetration( xs[i], ys[i] );
      inside += g;
      r.disagree += g != m || g != p.intersect;
      r.gjk_its += c.gjk_iterations;
      r.mpr_its += p.iterations;
      r.mpr_fail += !p.converged;
      if( c.status == contact_deep ) {
        ++deep;
        r.epa_its += c.epa_iterations;
        r.epa_fail += !c.converged;
      }
      if( g && p.intersect && c.distance < -1e-6 ) {
        ratio += p.distance / c.distance;
        ++ratio_n;
      }
    }
    r.inside      = double( inside ) / pairs_per_row;
    r.gjk_its     = r.gjk_its / pairs_per_row;
    r.mpr_its     = r.mpr_its / pairs_per_row;
    r.epa_its     = deep > 0 ? r.epa_its / deep : 0;
    r.depth_ratio = ratio_n > 0 ? ratio / ratio_n : 0;

    for( int k = 0; k < 5; ++k ) {
      double best = 1e30;
      for( int run = 0; run < runs; ++run ) {
        double     acc = 0;
        const auto t0  = std::chrono::steady_clock::now();
        for( int i = 0; i < pairs_per_row; ++i ) {
          switch( k ) {
            case 0: {
              acc += gjk_intersect( xs[i], ys[i] );
            } break;
            case 1: {
              acc += mpr_intersect( xs[i], ys[i] );
            } break;
            case 2: {
              acc += gjk_epa_contact( xs[i], ys[i], scratch, 0.0 ).distance;
            } break;
            case 3: {
              acc += gjk_epa_contact( xs[i], ys[i], scratch ).distance;
            } break;
            case 4: {
              acc += mpr_penetration( xs[i], ys[i] ).distance;
            } break;
          }
        }
        const double ns =
          std::chrono::duration<double, std::nano>( std::chrono::steady_clock::now() - t0 )
            .count() /
          pairs_per_row;
        best   = ns < best ? ns : best;
        g_sink = acc;
      }
      r.ns[k] = best;
    }
    std::printf(
      "%5.2f %6.3f | %8.0f %8.0f %8.0f %9.0f %8.0f | %5.1f %5.1f %5.1f | %4d %4d | %6.3f\n", dist,
      r.inside, r.ns[0], r.ns[1], r.ns[2], r.ns[3], r.ns[4], r.gjk_its, r.epa_its, r.mpr_its,
      r.disagree, r.mpr_fail + r.epa_fail, r.depth_ratio
    );
  }
  std::printf(
    "\ndist: centres apart; inside: share intersecting; gjk, epa, mpr: mean iterations (EPA's "
    "over\n"
    "the pairs that needed it); dis: MPR and GJK disagree; fail: EPA or MPR stopped at the\n"
    "iteration limit; depth: MPR's depth over the least depth (1 = the same, higher = worse).\n"
  );
  return 0;
}
