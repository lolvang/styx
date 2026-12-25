// Is a packed 12-byte float3 worth having beside vec3f, whose 16 bytes hold 12 of data?
//
// vec3f is an SSE register: 16 bytes aligned to 16, the fourth lane unused. Arrays of it are a
// quarter padding, which costs memory, bandwidth and GPU upload bytes; a packed float3 costs a
// conversion at every load and store instead. This measures both sides:
//
//   mesh      make_debug_mesh's output (positions and normals, vec3f): its bytes, the time to
//             build it, to copy it as it is (what charon does into a GPU buffer), and to convert it
//             to packed float3 arrays
//   kernels   two loops over arrays of points, at sizes in L1, in L2 and only in main memory:
//               transform  out[i] = rotate( in[i], q ) + t, read and write
//               sum        the sum of in[i] in four running sums, read only
//               copy       out[i] = in[i] through a register, read and write
//             each with the points as
//               padded     vec3f, loaded and stored as they are
//               packed 3   float3, loaded as three floats into a vec3f, stored as three floats
//               packed 16  float3, loaded with one unaligned 16-byte load (reading the next
//                          point's x, masked off) and stored with one 16-byte store (writing
//                          into the next point, which the next store overwrites); the arrays
//                          get 4 bytes of slack at the end
//
// Times are the best of 7 runs, ns per point. The results are checked between the layouts.
#include "../../src/styx.h"
#include "../compiler.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

using namespace styx;

struct float3 {
  fp32 x, y, z;
};

static_assert( sizeof( float3 ) == 12, "float3 is packed" );

// ---- loads and stores per layout ----

struct padded {
  typedef vec3f      item;
  static const char *name() { return "padded"; }
  static vec3f       load( const vec3f *a, usize i ) { return a[i]; }
  static void        store( vec3f *a, usize i, const vec3f &v ) { a[i] = v; }
};

struct packed_3 {
  typedef float3     item;
  static const char *name() { return "packed 3"; }
  static vec3f       load( const float3 *a, usize i ) { return vec3f( a[i].x, a[i].y, a[i].z ); }
  static void        store( float3 *a, usize i, const vec3f &v ) {
    a[i].x = v.x;
    a[i].y = v.y;
    a[i].z = v.z;
  }
};

struct packed_16 {
  typedef float3     item;
  static const char *name() { return "packed 16"; }
  // The constructor from a register masks the fourth lane.
#if defined( VECMATH_HAS_NEON )
  static vec3f load( const float3 *a, usize i ) { return vec3f( vld1q_f32( &a[i].x ) ); }
  static void  store( float3 *a, usize i, const vec3f &v ) { vst1q_f32( &a[i].x, v.s ); }
#else
  static vec3f load( const float3 *a, usize i ) { return vec3f( _mm_loadu_ps( &a[i].x ) ); }
  static void  store( float3 *a, usize i, const vec3f &v ) { _mm_storeu_ps( &a[i].x, v.s ); }
#endif
};

// ---- the kernels ----

template <class L>
NOINL void transform(
  const typename L::item *in, typename L::item *out, usize n, const quatf &q, const vec3f &t
) {
  NO_VECTORIZE
  for( usize i = 0; i < n; ++i ) {
    L::store( out, i, rotate( L::load( in, i ), q ) + t );
  }
}

// Four sums side by side, so the adds don't wait on each other and the loads set the pace.
template <class L> NOINL vec3f sum( const typename L::item *in, usize n ) {
  vec3f a( 0.0f ), b( 0.0f ), c( 0.0f ), d( 0.0f );
  NO_VECTORIZE
  for( usize i = 0; i + 3 < n; i += 4 ) {
    a += L::load( in, i );
    b += L::load( in, i + 1 );
    c += L::load( in, i + 2 );
    d += L::load( in, i + 3 );
  }
  return ( a + b ) + ( c + d );
}

template <class L> NOINL void copy( const typename L::item *in, typename L::item *out, usize n ) {
  NO_VECTORIZE
  for( usize i = 0; i < n; ++i ) {
    L::store( out, i, L::load( in, i ) );
  }
}

// ---- timing ----

static fp64 ns_since( int64 start, fp64 per ) {
  return fp64( os::ticks() - start ) * os::tick_seconds() * 1e9 / per;
}

// Memory for n items of size bytes, 64-byte aligned, with 16 bytes of slack at the end.
static void *buffer( usize n, usize size ) {
  void *p = nullptr;
#if defined( _WIN32 )
  p = _aligned_malloc( n * size + 16, 64 );
#else
  p = std::aligned_alloc( 64, ( n * size + 16 + 63 ) / 64 * 64 );
#endif
  std::memset( p, 0, n * size + 16 );
  return p;
}

static void release( void *p ) {
#if defined( _WIN32 )
  _aligned_free( p );
#else
  std::free( p );
#endif
}

struct kernel_times {
  fp64  transform_ns; // per point
  fp64  sum_ns;
  fp64  copy_ns;
  vec3f check; // the transform's last point plus the sum, to compare layouts
};

template <class L> kernel_times time_kernels( const vec3f *source, usize n, usize reps ) {
  typedef typename L::item item;
  item                    *in  = static_cast<item *>( buffer( n, sizeof( item ) ) );
  item                    *out = static_cast<item *>( buffer( n, sizeof( item ) ) );
  for( usize i = 0; i < n; ++i ) {
    L::store( in, i, source[i] );
  }
  const quatf  q = norm( quatf( 0.1f, 0.2f, 0.3f, 0.9f ) );
  const vec3f  t( 1.0f, 2.0f, 3.0f );
  kernel_times r;
  r.transform_ns = 1e300;
  r.sum_ns       = 1e300;
  r.copy_ns      = 1e300;
  vec3f s( 0.0f );
  for( int run = 0; run < 7; ++run ) {
    int64 start = os::ticks();
    for( usize k = 0; k < reps; ++k ) {
      transform<L>( in, out, n, q, t );
    }
    const fp64 a   = ns_since( start, fp64( n ) * fp64( reps ) );
    r.transform_ns = a < r.transform_ns ? a : r.transform_ns;
    start          = os::ticks();
    for( usize k = 0; k < reps; ++k ) {
      s = sum<L>( in, n );
      keep_value( s.s );
    }
    const fp64 b = ns_since( start, fp64( n ) * fp64( reps ) );
    r.sum_ns     = b < r.sum_ns ? b : r.sum_ns;
    start        = os::ticks();
    for( usize k = 0; k < reps; ++k ) {
      copy<L>( in, out, n );
    }
    const fp64 c = ns_since( start, fp64( n ) * fp64( reps ) );
    r.copy_ns    = c < r.copy_ns ? c : r.copy_ns;
  }
  r.check = L::load( out, n - 1 ) + s; // out holds the copy now: in's last point
  release( in );
  release( out );
  return r;
}

static void kernels() {
  struct size_row {
    const char *name;
    usize       points;
  } sizes[] = {
    { "L1", 1024 },                // 16 KB padded, two arrays in 32 KB
    { "L2", 32 * 1024 },           // 512 KB padded
    { "memory", 8 * 1024 * 1024 }, // 128 MB padded
  };
  std::printf( "\n## Kernels\n\n" );
  std::printf(
    "ns per point, the best of 7 runs (lower is better). Ratio = packed ns / padded ns (below 1 =\n"
    "packed faster). Bytes per point: padded 16, packed 12.\n\n"
  );
  std::printf(
    "| size | kernel | padded | packed 3 | ratio | packed 16 | ratio "
    "|\n|---|---|---:|---:|---:|---:|---:|\n"
  );
  for( const size_row &z : sizes ) {
    const usize n      = z.points;
    vec3f      *source = static_cast<vec3f *>( buffer( n, sizeof( vec3f ) ) );
    for( usize i = 0; i < n; ++i ) {
      const fp32 f = fp32( i );
      source[i]    = vec3f( std::sin( f ), std::cos( f * 0.7f ), std::sin( f * 1.3f ) );
    }
    const usize        reps = ( usize( 64 ) << 20 ) / n; // 64 M points a run
    const kernel_times a    = time_kernels<padded>( source, n, reps );
    const kernel_times b    = time_kernels<packed_3>( source, n, reps );
    const kernel_times c    = time_kernels<packed_16>( source, n, reps );
    if( !( a.check == b.check ) || !( a.check == c.check ) ) {
      std::printf( "results differ between layouts at %s\n", z.name );
    }
    std::printf(
      "| %s | transform | %.3f | %.3f | %.2f | %.3f | %.2f |\n", z.name, a.transform_ns,
      b.transform_ns, b.transform_ns / a.transform_ns, c.transform_ns,
      c.transform_ns / a.transform_ns
    );
    std::printf(
      "| %s | sum | %.3f | %.3f | %.2f | %.3f | %.2f |\n", z.name, a.sum_ns, b.sum_ns,
      b.sum_ns / a.sum_ns, c.sum_ns, c.sum_ns / a.sum_ns
    );
    std::printf(
      "| %s | copy | %.3f | %.3f | %.2f | %.3f | %.2f |\n", z.name, a.copy_ns, b.copy_ns,
      b.copy_ns / a.copy_ns, c.copy_ns, c.copy_ns / a.copy_ns
    );
    release( source );
  }
}

// ---- the debug mesh ----

NOINL void to_packed( const vec3f *in, float3 *out, usize n ) {
  NO_VECTORIZE
  for( usize i = 0; i < n; ++i ) {
    packed_16::store( out, i, in[i] );
  }
}

static void mesh() {
  std::printf( "\n## The debug mesh\n\n" );
  std::printf(
    "A sphere refined to the budget, and the rounded box of the demo; ms, the best of 7 runs\n"
    "(lower is better). Bytes are positions and normals only (the indices are 4 a corner\n"
    "either way). Copy = both arrays copied as they are; to packed = both converted to float3.\n\n"
  );
  std::printf(
    "| shape | triangles | vertices | build ms | padded KB | packed KB | copy ms | to packed ms |\n"
    "|---|---:|---:|---:|---:|---:|---:|---:|\n"
  );
  struct mesh_row {
    const char      *name;
    geometric::shape s;
    fp64             error;
  } rows[] = {
    { "sphere, 65,536 budget", geometric::make_sphere( vec3( 0, 0, 0 ), 1 ), 1e-9 },
    { "rounded box, 0.002",
      geometric::make_box( vec3( 0, 0, 0 ), quat::identity(), vec3( 0.35, 0.35, 0.3 ), 0.1 ),
      0.002 },
  };
  mem::growing_arena out( 1 << 20, 1 << 20, usize( 1 ) << 32 );
  mem::growing_arena scratch( 1 << 20, 1 << 20, usize( 1 ) << 32 );
  for( const mesh_row &r : rows ) {
    fp64                  build = 1e300, copy = 1e300, pack = 1e300;
    geometric::debug_mesh m;
    for( int run = 0; run < 7; ++run ) {
      out.reset();
      int64 start  = os::ticks();
      m            = geometric::make_debug_mesh( r.s.core, r.error, out, scratch );
      const fp64 b = ns_since( start, 1e6 );
      build        = b < build ? b : build;
    }
    const usize n        = m.positions.count;
    vec3f      *copy_pos = static_cast<vec3f *>( buffer( n, sizeof( vec3f ) ) );
    vec3f      *copy_nor = static_cast<vec3f *>( buffer( n, sizeof( vec3f ) ) );
    float3     *pack_pos = static_cast<float3 *>( buffer( n, sizeof( float3 ) ) );
    float3     *pack_nor = static_cast<float3 *>( buffer( n, sizeof( float3 ) ) );
    for( int run = 0; run < 7; ++run ) {
      int64 start = os::ticks();
      // As bytes: vec3f's own copy assignment makes it not trivially copyable to the compiler.
      std::memcpy(
        static_cast<void *>( copy_pos ), static_cast<const void *>( m.positions.data ),
        n * sizeof( vec3f )
      );
      std::memcpy(
        static_cast<void *>( copy_nor ), static_cast<const void *>( m.normals.data ),
        n * sizeof( vec3f )
      );
      const fp64 a = ns_since( start, 1e6 );
      copy         = a < copy ? a : copy;
      start        = os::ticks();
      to_packed( m.positions.data, pack_pos, n );
      to_packed( m.normals.data, pack_nor, n );
      const fp64 b = ns_since( start, 1e6 );
      pack         = b < pack ? b : pack;
    }
    keep_value( copy_pos[n / 2].s );
    keep_value( pack_pos[n / 2].x );
    std::printf(
      "| %s | %zu | %zu | %.3f | %.1f | %.1f | %.4f | %.4f |\n", r.name, m.indices.count / 3, n,
      build, fp64( 2 * n * sizeof( vec3f ) ) / 1024, fp64( 2 * n * sizeof( float3 ) ) / 1024, copy,
      pack
    );
    release( copy_pos );
    release( copy_nor );
    release( pack_pos );
    release( pack_nor );
  }
}

int main() {
  std::printf( "# packed float3 against vec3f\n" );
  mesh();
  kernels();
  return 0;
}
