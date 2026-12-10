// Accuracy of mat4 inverse variants: the scalar library formula, styx's old SIMD version
// (old_simd_inverse.h), the 2x2 block method with two ways to get the determinant
// (inverse_variants.h), and the library's current SIMD version (sse2 / avx paths).
//
// Matrices (generated in double, rounded to the tested precision):
//  - generic:   entries uniform in [-1, 1];
//  - affine:    rotation * per-axis scale (0.01 .. 100) plus a translation up to 1000, last row
//               0 0 0 1, as in transform code;
//  - cond 1eK:  U * diag( 1 .. 10^-K ) * V^T with random orthogonal U, V: condition number 10^K;
//  - exact:     identity, diagonal, translation, permutation and 90 degree rotations, whose
//               inverse is exactly representable; every result must equal it bit for bit.
// Errors, in units of the precision's epsilon (median, 99th percentile and max over the matrices):
//  - fwd: max |X - Xref| / max |Xref|, Xref = Gauss-Jordan with partial pivoting in double
//         (float only: double is effectively exact for a float input).
//  - res: max |M X - I| / ( |M| |X| ) with max-row-sum norms, the residual computed with
//         error-free products and sums (backward-error-like; a stable method stays at a few eps).
#if defined( VECMATH_SCALAR ) || defined( VECMATH_V1 ) || defined( VECMATH_V2 ) || \
  defined( VECMATH_V3 ) || defined( VECMATH_V4 )
#error "built with the avx CPU level only (old_simd_inverse.h uses its vec3f / vec3)"
#endif
#define NOMINMAX // styx's timer includes windows.h; keep std::min / std::max usable
#define VECMATH_AVX
#include "../../src/styx.h"
#include "inverse_variants.h"
#include "old_simd_inverse.h"
#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>
#include <random>
#include <utility>
#include <vector>

static std::mt19937_64 rng( 12345 );

static double uni( double lo, double hi ) {
  return std::uniform_real_distribution<double>( lo, hi )( rng );
}
static double gauss() { return std::normal_distribution<double>( 0, 1 )( rng ); }

static void mul4( const double *a, const double *b, double *r ) {
  for( int i = 0; i < 4; ++i ) {
    for( int j = 0; j < 4; ++j ) {
      double s = 0;
      for( int k = 0; k < 4; ++k ) {
        s += a[i * 4 + k] * b[k * 4 + j];
      }
      r[i * 4 + j] = s;
    }
  }
}

static void random_orthogonal( double *q ) {
  for( int i = 0; i < 16; ++i ) {
    q[i] = gauss();
  }
  for( int i = 0; i < 4; ++i ) { // Gram-Schmidt on rows, twice for accuracy
    for( int pass = 0; pass < 2; ++pass ) {
      for( int j = 0; j < i; ++j ) {
        double d = 0;
        for( int k = 0; k < 4; ++k ) {
          d += q[i * 4 + k] * q[j * 4 + k];
        }
        for( int k = 0; k < 4; ++k ) {
          q[i * 4 + k] -= d * q[j * 4 + k];
        }
      }
    }
    double n = 0;
    for( int k = 0; k < 4; ++k ) {
      n += q[i * 4 + k] * q[i * 4 + k];
    }
    n = std::sqrt( n );
    for( int k = 0; k < 4; ++k ) {
      q[i * 4 + k] /= n;
    }
  }
}

enum Set { GENERIC, AFFINE, COND3, COND5, COND6, COND12, SET_COUNT };
static const char *set_name[] = { "generic",  "affine",   "cond 1e3",
                                  "cond 1e5", "cond 1e6", "cond 1e12" };

static void make( Set s, double *m ) {
  if( s == GENERIC ) {
    for( int i = 0; i < 16; ++i ) {
      m[i] = uni( -1, 1 );
    }
  } else if( s == AFFINE ) {
    double q[4], n = 0;
    for( int i = 0; i < 4; ++i ) {
      q[i] = gauss(), n += q[i] * q[i];
    }
    n        = std::sqrt( n );
    double w = q[0] / n, x = q[1] / n, y = q[2] / n, z = q[3] / n;
    // clang-format off
    double R[9] = {
      1 - 2 * ( y * y + z * z ), 2 * ( x * y - w * z ),     2 * ( x * z + w * y ),
      2 * ( x * y + w * z ),     1 - 2 * ( x * x + z * z ), 2 * ( y * z - w * x ),
      2 * ( x * z - w * y ),     2 * ( y * z + w * x ),     1 - 2 * ( x * x + y * y )
    };
    // clang-format on
    double sc[3];
    for( int i = 0; i < 3; ++i ) {
      sc[i] = std::pow( 10.0, uni( -2, 2 ) );
    }
    for( int i = 0; i < 3; ++i ) {
      for( int j = 0; j < 3; ++j ) {
        m[i * 4 + j] = R[i * 3 + j] * sc[j];
      }
      m[i * 4 + 3] = uni( -1000, 1000 );
    }
    m[12] = m[13] = m[14] = 0, m[15] = 1;
  } else {
    int    k = s == COND3 ? 3 : s == COND5 ? 5 : s == COND6 ? 6 : 12;
    double u[16], v[16], d[16] = { 0 }, t[16];
    random_orthogonal( u ), random_orthogonal( v );
    for( int i = 0; i < 4; ++i ) {
      d[i * 5] = std::pow( 10.0, -k * i / 3.0 );
    }
    mul4( u, d, t );
    double vt[16];
    for( int i = 0; i < 4; ++i ) {
      for( int j = 0; j < 4; ++j ) {
        vt[i * 4 + j] = v[j * 4 + i];
      }
    }
    mul4( t, vt, m );
  }
}

// Gauss-Jordan with partial pivoting, in double.
static void gj_inverse( const double *m, double *r ) {
  double a[4][8];
  for( int i = 0; i < 4; ++i ) {
    for( int j = 0; j < 8; ++j ) {
      a[i][j] = j < 4 ? m[i * 4 + j] : ( j - 4 == i ? 1 : 0 );
    }
  }
  for( int c = 0; c < 4; ++c ) {
    int p = c;
    for( int i = c + 1; i < 4; ++i ) {
      if( std::fabs( a[i][c] ) > std::fabs( a[p][c] ) ) {
        p = i;
      }
    }
    for( int j = 0; j < 8; ++j ) {
      std::swap( a[c][j], a[p][j] );
    }
    double inv = 1 / a[c][c];
    for( int j = 0; j < 8; ++j ) {
      a[c][j] *= inv;
    }
    for( int i = 0; i < 4; ++i ) {
      if( i != c ) {
        double f = a[i][c];
        for( int j = 0; j < 8; ++j ) {
          a[i][j] -= f * a[c][j];
        }
      }
    }
  }
  for( int i = 0; i < 4; ++i ) {
    for( int j = 0; j < 4; ++j ) {
      r[i * 4 + j] = a[i][j + 4];
    }
  }
}

// sum of a[k] * b[k] (k < 4) minus c, nearly exactly (double-double accumulation).
static double dot_minus( const double *a, int as, const double *b, int bs, double c ) {
  double hi = -c, lo = 0;
  for( int k = 0; k < 4; ++k ) {
    double p  = a[k * as] * b[k * bs];
    double pe = std::fma( a[k * as], b[k * bs], -p );
    double s  = hi + p;
    double bb = s - hi;
    double se = ( hi - ( s - bb ) ) + ( p - bb );
    hi        = s, lo += se + pe;
  }
  return hi + lo;
}

static double norm_inf( const double *m ) {
  double n = 0;
  for( int i = 0; i < 4; ++i ) {
    double s = 0;
    for( int j = 0; j < 4; ++j ) {
      s += std::fabs( m[i * 4 + j] );
    }
    n = std::max( n, s );
  }
  return n;
}

static double residual( const double *m, const double *x ) {
  double r = 0;
  for( int i = 0; i < 4; ++i ) {
    for( int j = 0; j < 4; ++j ) {
      r = std::max( r, std::fabs( dot_minus( m + i * 4, 1, x + j, 4, i == j ? 1 : 0 ) ) );
    }
  }
  return r / ( norm_inf( m ) * norm_inf( x ) );
}

static double forward( const double *x, const double *ref ) {
  double e = 0, n = 0;
  for( int i = 0; i < 16; ++i ) {
    e = std::max( e, std::fabs( x[i] - ref[i] ) ), n = std::max( n, std::fabs( ref[i] ) );
  }
  return e / n;
}

struct Stat {
  std::vector<double> v;
  long                bad = 0;
  void                add( double x ) {
    if( !std::isfinite( x ) ) {
      ++bad;
      return;
    }
    v.push_back( x );
  }
  // median / 99th percentile / max
  void print() {
    if( v.empty() ) {
      std::printf( " %30s", "-" );
      return;
    }
    std::sort( v.begin(), v.end() );
    double med = v[v.size() / 2], p99 = v[v.size() * 99 / 100], mx = v.back();
    std::printf( " %8.2f %10.1f %10.3g", med, p99, mx );
    if( bad ) {
      std::printf( " (%ld inf)", bad );
    }
  }
};

// ---- the variants, on arrays of 16 values ----
static void lib_inverse_f( const float *m, float *r ) {
  styx::mat4f a(
    m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8], m[9], m[10], m[11], m[12], m[13], m[14],
    m[15]
  );
  styx::mat4f b = styx::inverse( a );
  for( int i = 0; i < 4; ++i ) {
    for( int j = 0; j < 4; ++j ) {
      r[i * 4 + j] = b( i, j );
    }
  }
}
static void old_inverse_f( const float *m, float *r ) {
  styx::mat4f a(
    m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8], m[9], m[10], m[11], m[12], m[13], m[14],
    m[15]
  );
  styx::mat4f b = styx::old_simd_inverse( a );
  for( int i = 0; i < 4; ++i ) {
    for( int j = 0; j < 4; ++j ) {
      r[i * 4 + j] = b( i, j );
    }
  }
}
static void old_inverse_d( const double *m, double *r ) {
  styx::mat4 a(
    m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8], m[9], m[10], m[11], m[12], m[13], m[14],
    m[15]
  );
  styx::mat4 b = styx::old_simd_inverse( a );
  for( int i = 0; i < 4; ++i ) {
    for( int j = 0; j < 4; ++j ) {
      r[i * 4 + j] = b( i, j );
    }
  }
}
static void lib_inverse_d( const double *m, double *r ) {
  styx::mat4 a(
    m[0], m[1], m[2], m[3], m[4], m[5], m[6], m[7], m[8], m[9], m[10], m[11], m[12], m[13], m[14],
    m[15]
  );
  styx::mat4 b = styx::inverse( a );
  for( int i = 0; i < 4; ++i ) {
    for( int j = 0; j < 4; ++j ) {
      r[i * 4 + j] = b( i, j );
    }
  }
}

typedef void ( *InvF )( const float *, float * );
typedef void ( *InvD )( const double *, double * );
static const int   NF = 5;
static const char *names[NF] =
  { "cofactor (scalar)", "old SIMD (cross/dot)", "block", "block, row-0 det", "library now" };
static InvF fns_f[NF] =
  { cofactor_inverse<float>, old_inverse_f, block_inverse_sse<false>, block_inverse_sse<true>,
    lib_inverse_f };
static InvD fns_d[NF] =
  { cofactor_inverse<double>, old_inverse_d, block_inverse_avx<false>, block_inverse_avx<true>,
    lib_inverse_d };

static void exact_cases( double cases[][16], int &n ) {
  n             = 0;
  double id[16] = { 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1 };
  styx::mem::copy<sizeof( id )>( cases[n++], id );
  double dg[16] = { 2, 0, 0, 0, 0, 0.25, 0, 0, 0, 0, -4, 0, 0, 0, 0, 1 };
  styx::mem::copy<sizeof( dg )>( cases[n++], dg );
  double tr[16] = { 1, 0, 0, 3, 0, 1, 0, -7.5, 0, 0, 1, 12, 0, 0, 0, 1 };
  styx::mem::copy<sizeof( tr )>( cases[n++], tr );
  double sct[16] = { 2, 0, 0, 3, 0, 4, 0, -8, 0, 0, 0.5, 12, 0, 0, 0, 1 };
  styx::mem::copy<sizeof( sct )>( cases[n++], sct );
  double pm[16] = { 0, 1, 0, 0, 0, 0, 0, 1, 1, 0, 0, 0, 0, 0, 1, 0 };
  styx::mem::copy<sizeof( pm )>( cases[n++], pm );
  double rx[16] = { 1, 0, 0, 0, 0, 0, -1, 0, 0, 1, 0, 0, 0, 0, 0, 1 };
  styx::mem::copy<sizeof( rx )>( cases[n++], rx );
  double rz[16] = { 0, -1, 0, 5, 1, 0, 0, -2, 0, 0, 1, 1, 0, 0, 0, 1 };
  styx::mem::copy<sizeof( rz )>( cases[n++], rz );
}

int main() {
  const int N = 200000;
  std::printf(
    "Errors in units of epsilon: median, 99th percentile, max (and how many results\n"
    "were inf/NaN); %d matrices per set\n",
    N
  );
  {
    std::printf(
      "\nfloat (eps = 2^-23)\n%-10s %-22s %30s %33s\n", "set", "variant", "fwd: med, p99, max",
      "res: med, p99, max"
    );
    const double eps = std::numeric_limits<float>::epsilon();
    for( int s = 0; s < SET_COUNT; ++s ) {
      if( s == COND12 ) {
        continue; // beyond float
      }
      Stat fwd[NF], res[NF];
      for( int k = 0; k < N; ++k ) {
        double md[16], ref[16];
        make( (Set)s, md );
        float mf[16];
        for( int i = 0; i < 16; ++i ) {
          mf[i] = (float)md[i], md[i] = mf[i];
        }
        gj_inverse( md, ref );
        for( int v = 0; v < NF; ++v ) {
          float  rf[16];
          double rd[16];
          fns_f[v]( mf, rf );
          for( int i = 0; i < 16; ++i ) {
            rd[i] = rf[i];
          }
          fwd[v].add( forward( rd, ref ) / eps );
          res[v].add( residual( md, rd ) / eps );
        }
      }
      for( int v = 0; v < NF; ++v ) {
        std::printf( "%-10s %-22s", v == 0 ? set_name[s] : "", names[v] );
        fwd[v].print(), std::printf( "   " ), res[v].print(), std::printf( "\n" );
      }
    }
  }
  {
    std::printf(
      "\ndouble (eps = 2^-52)\n%-10s %-22s %30s\n", "set", "variant", "res: med, p99, max"
    );
    const double eps = std::numeric_limits<double>::epsilon();
    for( int s = 0; s < SET_COUNT; ++s ) {
      Stat res[NF + 1];
      for( int k = 0; k < N; ++k ) {
        double m[16], r[16];
        make( (Set)s, m );
        for( int v = 0; v < NF; ++v ) {
          fns_d[v]( m, r );
          res[v].add( residual( m, r ) / eps );
        }
        gj_inverse( m, r );
        res[NF].add( residual( m, r ) / eps );
      }
      for( int v = 0; v <= NF; ++v ) {
        std::printf(
          "%-10s %-22s", v == 0 ? set_name[s] : "", v < NF ? names[v] : "Gauss-Jordan, pivoted"
        );
        res[v].print(), std::printf( "\n" );
      }
    }
  }
  {
    std::printf(
      "\nexact cases (identity, diagonal, translation, scale+translation, permutation, "
      "2 rotations):\n"
    );
    double cases[16][16];
    int    n = 0;
    exact_cases( cases, n );
    for( int v = 0; v < NF; ++v ) {
      int ok_f = 0, ok_d = 0;
      for( int c = 0; c < n; ++c ) {
        double ref[16], rd[16];
        gj_inverse( cases[c], ref );
        float mf[16], rf[16];
        for( int i = 0; i < 16; ++i ) {
          mf[i] = (float)cases[c][i];
        }
        fns_f[v]( mf, rf );
        fns_d[v]( cases[c], rd );
        bool ef = true, ed = true;
        for( int i = 0; i < 16; ++i ) {
          ef = ef && rf[i] == (float)ref[i], ed = ed && rd[i] == ref[i];
        }
        ok_f += ef, ok_d += ed;
      }
      std::printf( "  %-22s float %d/%d exact, double %d/%d exact\n", names[v], ok_f, n, ok_d, n );
    }
  }
  {
    std::printf( "\nsingular matrix (rank 3): every element should be non-finite\n" );
    double m[16] = { 1, 3, 9, 2, 5, 8, 4, 3, 10, 16, 8, 6, 2, 3, 1, 8 };
    for( int v = 0; v < NF; ++v ) {
      float  mf[16], rf[16];
      double rd[16];
      for( int i = 0; i < 16; ++i ) {
        mf[i] = (float)m[i];
      }
      fns_f[v]( mf, rf );
      fns_d[v]( m, rd );
      int nf = 0, nd = 0;
      for( int i = 0; i < 16; ++i ) {
        nf += !std::isfinite( rf[i] ), nd += !std::isfinite( rd[i] );
      }
      std::printf(
        "  %-22s float %2d/16 non-finite, double %2d/16 non-finite\n", names[v], nf, nd
      );
    }
  }
  return 0;
}
