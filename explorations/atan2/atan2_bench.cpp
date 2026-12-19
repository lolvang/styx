// atan2 micro-benchmark: styx::atan2 against the C library's std::atan2, in ns per call.
//
// Two measures, each over the same 65,536 points, the best of 25 runs:
//   throughput   independent calls, one per point, the results stored: how many calls per second
//                a loop can overlap
//   latency      each call's y moved by the previous result (by a thousandth of it, so the points
//                stay where they were), so every call waits for the one before: the time of one
//                call alone
// and two orders of points:
//   random       angles all round the circle in random order, so styx's branches (the reduction
//                and the quadrant) go either way unpredictably
//   sweep        the same angles sorted, so the branches are predictable
//
// Guards against the optimiser removing work: the points come from a time-seeded mt19937, every
// result is stored and compared with std::atan2 afterwards (the largest difference in ulp is
// printed), and the loops are marked not to vectorise, so neither side turns into the compiler's
// own vector math.
#include "../../src/styx.h"
#include "../compiler.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <random>

using styx::fp64;

static const int point_count = 1 << 16;
static const int runs        = 25;

struct std_atan2 {
  static const char *name() { return "std::atan2"; }
  static fp64        of( fp64 y, fp64 x ) { return std::atan2( y, x ); }
};

struct styx_atan2 {
  static const char *name() { return "styx::atan2"; }
  static fp64        of( fp64 y, fp64 x ) { return styx::atan2( y, x ); }
};

// One pass of independent calls over the points into out.
template <class F> NOINL void throughput_pass( const fp64 *y, const fp64 *x, fp64 *out ) {
  NO_VECTORIZE
  for( int i = 0; i < point_count; ++i ) {
    out[i] = F::of( y[i], x[i] );
  }
}

// One pass of calls chained through their results: point i's y is moved by a thousandth of the
// result before, so no call can start before the last one ends.
template <class F> NOINL fp64 latency_pass( const fp64 *y, const fp64 *x, fp64 *out ) {
  fp64 r = 0;
  NO_VECTORIZE
  for( int i = 0; i < point_count; ++i ) {
    r      = F::of( y[i] + r * 1e-3, x[i] );
    out[i] = r;
  }
  return r;
}

struct timing {
  fp64 ns_through; // per call, the best run
  fp64 ns_latency;
};

template <class F> timing time_both( const fp64 *y, const fp64 *x, fp64 *out_t, fp64 *out_l ) {
  timing     t     = { 1e300, 1e300 };
  const fp64 tick  = styx::os::tick_seconds();
  fp64       guard = 0;
  for( int run = 0; run < runs; ++run ) {
    styx::int64 t0 = styx::os::ticks();
    throughput_pass<F>( y, x, out_t );
    styx::int64 t1 = styx::os::ticks();
    guard += latency_pass<F>( y, x, out_l );
    styx::int64 t2 = styx::os::ticks();
    const fp64  a  = fp64( t1 - t0 ) * tick * 1e9 / point_count;
    const fp64  b  = fp64( t2 - t1 ) * tick * 1e9 / point_count;
    t.ns_through   = a < t.ns_through ? a : t.ns_through;
    t.ns_latency   = b < t.ns_latency ? b : t.ns_latency;
  }
  keep_value( guard );
  return t;
}

static fp64 ulp_of( fp64 r ) {
  fp64 a = std::fabs( r );
  if( a < ( std::numeric_limits<fp64>::min )() ) {
    a = ( std::numeric_limits<fp64>::min )();
  }
  return std::nextafter( a, std::numeric_limits<fp64>::infinity() ) - a;
}

// The largest difference between two result arrays, in ulp of the first.
static fp64 worst_ulp( const fp64 *want, const fp64 *got ) {
  fp64 w = 0;
  for( int i = 0; i < point_count; ++i ) {
    const fp64 e = std::fabs( got[i] - want[i] ) / ulp_of( want[i] );
    w            = e > w ? e : w;
  }
  return w;
}

static void run_order( const char *order, const fp64 *y, const fp64 *x ) {
  fp64        *std_t  = static_cast<fp64 *>( std::malloc( point_count * sizeof( fp64 ) ) );
  fp64        *std_l  = static_cast<fp64 *>( std::malloc( point_count * sizeof( fp64 ) ) );
  fp64        *styx_t = static_cast<fp64 *>( std::malloc( point_count * sizeof( fp64 ) ) );
  fp64        *styx_l = static_cast<fp64 *>( std::malloc( point_count * sizeof( fp64 ) ) );
  const timing s      = time_both<std_atan2>( y, x, std_t, std_l );
  const timing o      = time_both<styx_atan2>( y, x, styx_t, styx_l );
  std::printf(
    "| %-6s | %6.2f | %6.2f | %5.2f | %6.2f | %6.2f | %5.2f | %4.1f |\n", order, s.ns_through,
    o.ns_through, o.ns_through / s.ns_through, s.ns_latency, o.ns_latency,
    o.ns_latency / s.ns_latency, worst_ulp( std_t, styx_t )
  );
  std::free( std_t );
  std::free( std_l );
  std::free( styx_t );
  std::free( styx_l );
}

int main() {
  std::mt19937_64                        rng( std::random_device{}() );
  std::uniform_real_distribution<double> angle( -3.141592653589793, 3.141592653589793 );
  std::uniform_real_distribution<double> radius( 0.1, 10 );
  fp64                                  *angles = new fp64[point_count];
  for( int i = 0; i < point_count; ++i ) {
    angles[i] = angle( rng );
  }
  fp64 *y = new fp64[point_count];
  fp64 *x = new fp64[point_count];

  std::printf(
    "atan2, ns per call, the best of %d runs over %d points (lower is better); ratio = styx ns /\n"
    "std ns (above 1 = styx slower); ulp = styx's largest difference from std::atan2.\n\n",
    runs, point_count
  );
  std::printf(
    "| order | std through | styx through | ratio | std latency | styx latency | ratio | ulp |\n"
  );
  std::printf( "|---|---:|---:|---:|---:|---:|---:|---:|\n" );
  for( int order = 0; order < 2; ++order ) {
    if( order == 1 ) {
      std::sort( angles, angles + point_count );
    }
    for( int i = 0; i < point_count; ++i ) {
      const fp64 r = radius( rng );
      y[i]         = r * std::sin( angles[i] );
      x[i]         = r * std::cos( angles[i] );
    }
    run_order( order == 0 ? "random" : "sweep", y, x );
  }
  delete[] angles;
  delete[] y;
  delete[] x;
  return 0;
}
