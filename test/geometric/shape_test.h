#pragma once

namespace styx {
  namespace shape_test {
    using namespace geometric;

    inline bool within( const vec3 &a, const vec3 &b, fp64 eps = 1e-12 ) {
      return len( a - b ) <= eps;
    }

    // Directions spread over the sphere, from a fixed seed.
    inline void random_directions( vec3 *out, int n, uint32 seed ) {
      xor_shift::Rng32 rng( seed );
      for( int i = 0; i < n; ++i ) {
        vec3 d;
        do {
          d = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        } while( len_sqr( d ) > 1 || len_sqr( d ) < 1e-6 );
        out[i] = d;
      }
    }

    // Every support point is the furthest in its own direction among all the support points: a
    // support function that misses the maximum fails here.
    inline bool support_is_furthest( const shape &s ) {
      const int n = 200;
      vec3      dirs[n];
      vec3      pts[n];
      random_directions( dirs, n, 12345 );
      for( int i = 0; i < n; ++i ) {
        pts[i] = support( s, dirs[i] );
      }
      for( int i = 0; i < n; ++i ) {
        fp64 best = dot( pts[i], dirs[i] );
        for( int j = 0; j < n; ++j ) {
          if( dot( pts[j], dirs[i] ) > best + 1e-12 ) {
            return false;
          }
        }
      }
      return true;
    }

    // Centre of mass height of the rounded frustum (caps at y0 < y1, radii r0 and r1, rounding
    // r), found another way than the library: the cross-section radius at each height is the
    // largest of rho + sqrt( r^2 - ( y - y_p )^2 ) over the points ( rho, y_p ) of the slanted
    // side (concave along the side, so a ternary search finds it), integrated with the midpoint
    // rule.
    inline fp64 frustum_centroid_brute( fp64 y0, fp64 y1, fp64 r0, fp64 r1, fp64 r ) {
      const int n  = 4000;
      fp64      lo = y0 - r, hi = y1 + r;
      fp64      dy = ( hi - lo ) / n;
      fp64      v = 0, m = 0;
      for( int i = 0; i < n; ++i ) {
        fp64 y = lo + ( i + 0.5 ) * dy;
        // the part of the side within r of height y: s in [ a, b ]
        fp64 a = ( y - r - y0 ) / ( y1 - y0 );
        fp64 b = ( y + r - y0 ) / ( y1 - y0 );
        a      = a < 0 ? 0 : a;
        b      = b > 1 ? 1 : b;
        if( a > b ) {
          continue;
        }
        auto radius_at = [&]( fp64 s ) {
          fp64 rho = r0 + s * ( r1 - r0 );
          fp64 yp  = y0 + s * ( y1 - y0 );
          fp64 t   = r * r - ( y - yp ) * ( y - yp );
          return rho + ( t > 0 ? sqrt( t ) : 0 );
        };
        for( int k = 0; k < 100; ++k ) {
          fp64 m1 = a + ( b - a ) / 3, m2 = b - ( b - a ) / 3;
          if( radius_at( m1 ) < radius_at( m2 ) ) {
            a = m1;
          } else {
            b = m2;
          }
        }
        fp64 rad = radius_at( ( a + b ) / 2 );
        v += rad * rad;
        m += y * rad * rad;
      }
      return m / v;
    }

    TEST_CASE( "shape: size" ) {
      CHECK( sizeof( shape ) == 128 );
      CHECK( alignof( shape ) == 32 );
    }

    // Carlson's RG at closed forms, and the measures made from it against independent values
    // (numpy, 2026-12-20: direct integrals of the perimeter and of the ellipsoid's area).
    TEST_CASE( "shape: Carlson's integrals and the stored measures" ) {
      const fp64 pi = 3.14159265358979323846;
      CHECK( std::fabs( geometric::helpers::carlson_rg( 4, 4, 4 ) - 2 ) < 1e-15 );
      CHECK( std::fabs( geometric::helpers::carlson_rg( 0, 9, 9 ) - pi * 3 / 4 ) < 1e-15 );
      CHECK( std::fabs( geometric::helpers::carlson_rg( 0, 0, 9 ) - 1.5 ) < 1e-15 );
      CHECK( geometric::helpers::carlson_rg( 0, 0, 0 ) == 0 );
      // RF( 0, 1, 2 ) = Gamma( 1/4 )^2 / ( 4 sqrt( 2 pi ) ), and Carlson's (1995) test values
      // RD( 0, 2, 1 ) and RG( 2, 3, 4 ), given to 14 digits
      CHECK( std::fabs( geometric::helpers::carlson_rf( 0, 1, 2 ) - 1.3110287771460599 ) < 1e-15 );
      CHECK( std::fabs( geometric::helpers::carlson_rd( 0, 2, 1 ) - 1.7972103521034 ) < 1e-12 );
      CHECK( std::fabs( geometric::helpers::carlson_rg( 2, 3, 4 ) - 1.7255030280692 ) < 1e-12 );
      // RG is symmetric: every order gives the same value
      const fp64 g = geometric::helpers::carlson_rg( 0.3, 2, 5 );
      CHECK( std::fabs( geometric::helpers::carlson_rg( 5, 0.3, 2 ) - g ) < 1e-15 );
      CHECK( std::fabs( geometric::helpers::carlson_rg( 2, 5, 0.3 ) - g ) < 1e-15 );

      // An ellipse of radii 3 and 1: perimeter 13.364893220555256 (a periodic trapezoid
      // integral), a quarter of it as mean width.
      const shape e = make_ellipse( vec3( 0, 0, 0 ), quat::identity(), 3, 1 );
      CHECK( std::fabs( e.core.params.ellipse.mean_width - 13.364893220555256 / 4 ) < 1e-13 );
      // A circle's is pi r / 2, a segment's (a zero radius) half its length.
      CHECK(
        std::fabs(
          make_ellipse( vec3(), quat::identity(), 2, 2 ).core.params.ellipse.mean_width - pi
        ) < 1e-14
      );
      CHECK(
        std::fabs(
          make_ellipse( vec3(), quat::identity(), 0, 2 ).core.params.ellipse.mean_width - 2
        ) < 1e-14
      );

      // An ellipsoid of radii 1, 2 and 3: area 48.882146302583 (a Gauss-Legendre integral of
      // the parametric surface) and mean width 4.2024635749351 (its mean width over directions).
      const shape s = make_ellipsoid( vec3( 0, 0, 0 ), quat::identity(), vec3( 1, 2, 3 ) );
      CHECK( std::fabs( s.core.params.ellipsoid.area - 48.882146302583 ) < 1e-10 );
      CHECK( std::fabs( s.core.params.ellipsoid.mean_width - 4.2024635749351 ) < 1e-11 );
      // A sphere: area 4 pi r^2, mean width 2 r.
      const shape b = make_ellipsoid( vec3(), quat::identity(), vec3( 2, 2, 2 ) );
      CHECK( std::fabs( b.core.params.ellipsoid.area - 16 * pi ) < 1e-13 );
      CHECK( std::fabs( b.core.params.ellipsoid.mean_width - 4 ) < 1e-14 );
      // A zero radius is the flat ellipse: twice its area, and its mean width.
      const shape f = make_ellipsoid( vec3(), quat::identity(), vec3( 3, 0, 1 ) );
      CHECK( std::fabs( f.core.params.ellipsoid.area - 2 * pi * 3 ) < 1e-13 );
      CHECK(
        std::fabs( f.core.params.ellipsoid.mean_width - e.core.params.ellipse.mean_width ) < 1e-14
      );
    }

    // A shape's volume by sampling: points drawn evenly in its bounding box (from the support
    // along the axes) and counted inside by GJK against a point. The estimate and its standard
    // error.
    struct sampled_volume {
      fp64 volume, error;
    };

    inline sampled_volume sample_volume( const shape &s, uint32 samples, uint32 seed ) {
      const vec3 hi(
        support( s, vec3( 1, 0, 0 ) ).x, support( s, vec3( 0, 1, 0 ) ).y,
        support( s, vec3( 0, 0, 1 ) ).z
      );
      const vec3 lo(
        support( s, vec3( -1, 0, 0 ) ).x, support( s, vec3( 0, -1, 0 ) ).y,
        support( s, vec3( 0, 0, -1 ) ).z
      );
      const fp64       box = ( hi.x - lo.x ) * ( hi.y - lo.y ) * ( hi.z - lo.z );
      xor_shift::Rng32 rng( seed );
      uint32           inside = 0;
      for( uint32 i = 0; i < samples; ++i ) {
        const vec3 q( rng.drand( lo.x, hi.x ), rng.drand( lo.y, hi.y ), rng.drand( lo.z, hi.z ) );
        if( gjk_intersect( make_point( q ), s ) ) {
          ++inside;
        }
      }
      const fp64 f = fp64( inside ) / samples;
      return { box * f, box * sqrt( f * ( 1 - f ) / samples ) };
    }

    // Every core type, turned and moved, for the sampled checks: four hulls of 40 random
    // points built once, their mean widths refined so the checks are on the formulas, not on
    // the builds' estimates.
    struct sample_kinds {
      hull_data     *h;
      polygon_hull  *ph;
      hull_dataf    *hf;
      polygon_hullf *phf;
      quat           q;
      vec3           p;
    };
    constexpr int       sample_kind_count = 14;
    inline sample_kinds make_sample_kinds( mem::arena_ref a ) {
      vec3             pts[40];
      xor_shift::Rng32 rng( 9 );
      for( int i = 0; i < 40; ++i ) {
        pts[i] = vec3( rng.drand( -1, 1 ), rng.drand( -0.6, 0.6 ), rng.drand( -0.8, 0.8 ) );
      }
      vec3f ptsf[40];
      for( int i = 0; i < 40; ++i ) {
        ptsf[i] = vec3f( fp32( pts[i].x ), fp32( pts[i].y ), fp32( pts[i].z ) );
      }
      sample_kinds k;
      k.h   = const_cast<hull_data *>( make_hull_data( pts, 40, a, a ).hull );
      k.ph  = const_cast<polygon_hull *>( make_polygon_hull( pts, 40, a, a ).hull );
      k.hf  = const_cast<hull_dataf *>( make_hull_dataf( ptsf, 40, a, a ).hull );
      k.phf = const_cast<polygon_hullf *>( make_polygon_hullf( ptsf, 40, a, a ).hull );
      refine_mean_width( *k.h, a );
      refine_mean_width( *k.ph, a );
      refine_mean_width( *k.hf, a );
      refine_mean_width( *k.phf, a );
      k.q = norm( quat( 0.3, -0.5, 0.2, 0.8 ) );
      k.p = vec3( 3, -1, 2 );
      return k;
    }

    // The sample_kind_count shapes at size u and rounding radius r.
    inline void sample_shapes( const sample_kinds &k, fp64 u, fp64 r, shape *out ) {
      const quat &q = k.q;
      const vec3 &p = k.p;
      out[0]        = make_point( p, r );
      out[1]        = make_segment( p, q, 0.9 * u, r );
      out[2]        = make_rectangle( p, q, 0.9 * u, 0.4 * u, r );
      out[3]        = make_disc( p, q, 0.7 * u, r );
      out[4]        = make_ellipse( p, q, 0.9 * u, 0.3 * u, r );
      out[5]        = make_box( p, q, vec3( 0.9, 0.5, 0.3 ) * u, r );
      out[6]        = make_ellipsoid( p, q, vec3( 0.9, 0.5, 0.3 ) * u, r );
      out[7]        = make_cylinder( p, q, 0.6 * u, 0.4 * u, r );
      out[8]        = make_frustum( p, q, 1.2 * u, 0.7 * u, 0.2 * u, r );
      out[9]        = make_frustum( p, q, 1.2 * u, 0.6 * u, 0, r );
      out[10]       = make_hull( p, q, k.h, r );
      out[11]       = make_hull( p, q, k.ph, r );
      out[12]       = make_hull( p, q, k.hf, r );
      out[13]       = make_hull( p, q, k.phf, r );
    }

    // Every core type at a few sizes and radii against its sampled volume (within 5 standard
    // errors and 1e-3 of the volume, for the boundary's few points GJK may put either side).
    // Returns the number of shapes checked.
    inline int sampled_volumes( uint32 samples, int sizes ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      const sample_kinds k       = make_sample_kinds( a );
      const fp64         radii[] = { 0, 0.15, 0.6 };
      int                checked = 0;
      bool               good    = true;
      for( int j = 0; j < sizes; ++j ) {
        const fp64 u = 0.5 + 0.4 * j; // the size
        for( const fp64 rr : radii ) {
          const fp64 r = rr * u;
          shape      shapes[sample_kind_count];
          sample_shapes( k, u, r, shapes );
          for( const shape &s : shapes ) {
            const fp64 v = shape_volume( s );
            if( shape_volume_unrounded( s ) == 0 && r == 0 ) {
              good = good && v == 0;
              continue;
            }
            const sampled_volume m = sample_volume( s, samples, 77 + checked );
            if( std::fabs( m.volume - v ) > 5 * m.error + 1e-3 * v ) {
              good = false;
              INFO(
                "type " << s.core.type << " size " << u << " radius " << r << ": " << v
                        << " sampled " << m.volume << " +- " << m.error
              );
              CHECK( false );
            }
            ++checked;
          }
        }
      }
      CHECK( good );
      return checked;
    }

    TEST_CASE( "shape: volumes" ) {
      const fp64 pi = 3.14159265358979323846;
      const quat q  = norm( quat( 0.1, 0.7, -0.2, 0.6 ) );
      const vec3 p( 5, 6, 7 );
      const fp64 r = 0.3;
      // a sphere, a capsule
      CHECK( std::fabs( shape_volume( make_sphere( p, 2 ) ) - 32 * pi / 3 ) < 1e-13 );
      CHECK(
        std::fabs(
          shape_volume( make_segment( p, q, 1.5, r ) ) - ( pi * r * r * 3 + 4 * pi / 3 * r * r * r )
        ) < 1e-14
      );
      // a rounded box: the box, a slab on each face, a quarter cylinder on each edge, an eighth
      // sphere at each corner
      const fp64 x = 1, y = 2, z = 3;
      const fp64 box = 8 * x * y * z + 2 * r * ( 4 * x * y + 4 * y * z + 4 * z * x ) +
                       pi * r * r / 4 * 4 * ( 2 * x + 2 * y + 2 * z ) + 4 * pi / 3 * r * r * r;
      CHECK( std::fabs( shape_volume( make_box( p, q, vec3( x, y, z ), r ) ) - box ) < 1e-12 );
      // a wheel (a disc rounded): the slab, and the half torus by Pappus, its half disc's
      // centroid 4 r / ( 3 pi ) out from the rim
      const fp64 R     = 1.7;
      const fp64 wheel = pi * R * R * 2 * r + 2 * pi * ( R + 4 * r / ( 3 * pi ) ) * pi * r * r / 2;
      CHECK( std::fabs( shape_volume( make_disc( p, q, R, r ) ) - wheel ) < 1e-13 );
      // the frustum with equal radii is the cylinder, a disc of zero height the wheel
      CHECK(
        std::fabs(
          shape_volume( make_frustum( p, q, 2, 0.8, 0.8, r ) ) -
          shape_volume( make_cylinder( p, q, 1, 0.8, r ) )
        ) < 1e-13
      );
      // placement changes nothing; the unrounded volume drops the radius
      const shape c = make_cylinder( p, q, 1, 0.8, r );
      CHECK( shape_volume( c ) == shape_volume( c.core ) );
      CHECK( std::fabs( shape_volume_unrounded( c ) - pi * 0.64 * 2 ) < 1e-14 );
      CHECK( shape_volume_unrounded( make_disc( p, q, 2, r ) ) == 0 );
      CHECK( shape_volume_unrounded( make_segment( p, q, 2, r ) ) == 0 );
      CHECK( shape_volume( make_rectangle( p, q, 1, 2 ) ) == 0 );
      // a hull's unrounded volume is its stored volume
      mem::growing_arena a( 1 << 16, 1 << 16, 1 << 24 );
      vec3               corners[8];
      for( int i = 0; i < 8; ++i ) {
        corners[i] = vec3( i & 1 ? x : -x, i & 2 ? y : -y, i & 4 ? z : -z );
      }
      hull_data *h = const_cast<hull_data *>( make_hull_data( corners, 8, a, a ).hull );
      CHECK( shape_volume_unrounded( make_hull( p, q, h, r ) ) == h->volume );
      refine_mean_width( *h, a );
      CHECK( std::fabs( shape_volume( make_hull( p, q, h, r ) ) - box ) < 1e-12 );
      // every type against its sampled volume, small
      CHECK( sampled_volumes( 1000, 1 ) > 30 );
    }

    // ---- Mass properties ----

    // A shape's inertia tensor about its core's origin, in the core's frame: the centre tensor
    // moved back by the parallel axis theorem, so it compares with a sampled tensor directly.
    inline mat3 inertia_about_origin( const mass_properties &m ) {
      const vec3 c = m.centre;
      const fp64 v = m.volume, cc = dot( c, c );
      return m.inertia + v * mat3(
                               cc - c.x * c.x, -c.x * c.y, -c.x * c.z, -c.y * c.x, cc - c.y * c.y,
                               -c.y * c.z, -c.z * c.x, -c.z * c.y, cc - c.z * c.z
                             );
    }

    // The inertia tensor about the core's origin by sampling: points drawn evenly in the
    // shape's bounding box, counted inside by GJK against a point and summed in the core's
    // frame. Each element's estimate and its standard error.
    struct sampled_inertia {
      fp64 value[3][3], error[3][3], volume;
    };
    inline sampled_inertia sample_inertia( const shape &s, uint32 samples, uint32 seed ) {
      const vec3 hi(
        support( s, vec3( 1, 0, 0 ) ).x, support( s, vec3( 0, 1, 0 ) ).y,
        support( s, vec3( 0, 0, 1 ) ).z
      );
      const vec3 lo(
        support( s, vec3( -1, 0, 0 ) ).x, support( s, vec3( 0, -1, 0 ) ).y,
        support( s, vec3( 0, 0, -1 ) ).z
      );
      const fp64       box  = ( hi.x - lo.x ) * ( hi.y - lo.y ) * ( hi.z - lo.z );
      const quat       back = conj( s.rotation );
      xor_shift::Rng32 rng( seed );
      fp64             sum[3][3] = {}, sum2[3][3] = {};
      uint32           inside = 0;
      for( uint32 i = 0; i < samples; ++i ) {
        const vec3 q( rng.drand( lo.x, hi.x ), rng.drand( lo.y, hi.y ), rng.drand( lo.z, hi.z ) );
        if( !gjk_intersect( make_point( q ), s ) ) {
          continue;
        }
        ++inside;
        const vec3 l    = rotate( q - s.position, back );
        const fp64 r[3] = { l.x, l.y, l.z };
        const fp64 ll   = dot( l, l );
        for( int a = 0; a < 3; ++a ) {
          for( int b = 0; b < 3; ++b ) {
            const fp64 g = ( a == b ? ll : 0 ) - r[a] * r[b];
            sum[a][b] += g;
            sum2[a][b] += g * g;
          }
        }
      }
      sampled_inertia res;
      res.volume = box * inside / samples;
      for( int a = 0; a < 3; ++a ) {
        for( int b = 0; b < 3; ++b ) {
          const fp64 mean = sum[a][b] / samples, mean2 = sum2[a][b] / samples;
          res.value[a][b] = box * mean;
          res.error[a][b] = box * sqrt( ( mean2 - mean * mean ) / samples );
        }
      }
      return res;
    }

    // True when every element of m's tensor about the origin is within 5 standard errors of the
    // sampled one, plus 2e-3 of the largest diagonal element for the boundary points GJK may put
    // either side.
    inline bool matches_sampled( const shape &s, uint32 samples, uint32 seed, mem::arena_ref a ) {
      const mass_properties m     = shape_mass_properties( s, a );
      const mat3            t     = inertia_about_origin( m );
      const sampled_inertia e     = sample_inertia( s, samples, seed );
      const fp64            scale = std::fmax(
        std::fabs( t( 0, 0 ) ), std::fmax( std::fabs( t( 1, 1 ) ), std::fabs( t( 2, 2 ) ) )
      );
      bool good = true;
      for( uint32 i = 0; i < 3; ++i ) {
        for( uint32 j = 0; j < 3; ++j ) {
          if( std::fabs( t( i, j ) - e.value[i][j] ) > 5 * e.error[i][j] + 2e-3 * scale ) {
            INFO(
              "type " << s.core.type << " radius " << s.core.radius << " element " << i << j << ": "
                      << t( i, j ) << " sampled " << e.value[i][j] << " +- " << e.error[i][j]
            );
            CHECK( false );
            good = false;
          }
        }
      }
      return good;
    }

    // Every core type at a few sizes and radii against its sampled tensor about the core's
    // origin (matches_sampled), the shapes without volume skipped. Returns the number checked.
    inline int sampled_mass_properties( uint32 samples, int sizes ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      const sample_kinds k       = make_sample_kinds( a );
      const fp64         radii[] = { 0, 0.15, 0.6 };
      int                checked = 0;
      bool               good    = true;
      for( int j = 0; j < sizes; ++j ) {
        const fp64 u = 0.5 + 0.4 * j; // the size
        for( const fp64 rr : radii ) {
          shape shapes[sample_kind_count];
          sample_shapes( k, u, rr * u, shapes );
          for( const shape &s : shapes ) {
            if( shape_volume( s ) == 0 ) {
              continue;
            }
            good = matches_sampled( s, samples, 301 + uint32( checked ), a ) && good;
            ++checked;
          }
        }
      }
      CHECK( good );
      return checked;
    }

    // True when m's tensor is diagonal with ( x, y, z ), to `tol` relative to the largest.
    inline bool diagonal_is( const mat3 &m, fp64 x, fp64 y, fp64 z, fp64 tol ) {
      const fp64 scale = std::fmax( std::fabs( x ), std::fmax( std::fabs( y ), std::fabs( z ) ) );
      const fp64 want[3][3] = { { x, 0, 0 }, { 0, y, 0 }, { 0, 0, z } };
      for( uint32 a = 0; a < 3; ++a ) {
        for( uint32 b = 0; b < 3; ++b ) {
          if( std::fabs( m( a, b ) - want[a][b] ) > tol * scale ) {
            INFO( "element " << a << b << ": " << m( a, b ) << " want " << want[a][b] );
            return false;
          }
        }
      }
      return true;
    }

    TEST_CASE( "shape: mass properties" ) {
      mem::growing_arena a( 1 << 16, 1 << 16, 1 << 24 );
      const fp64         pi = 3.14159265358979323846;
      const quat         q  = norm( quat( 0.1, 0.7, -0.2, 0.6 ) );
      const vec3         p( 5, 6, 7 );

      // a sphere (a rounded point): 2/5 V R^2
      {
        const mass_properties m = shape_mass_properties( make_sphere( p, 2 ), a );
        const fp64            v = 32 * pi / 3;
        CHECK( std::fabs( m.volume - v ) < 1e-12 );
        CHECK( len( m.centre ) < 1e-14 );
        CHECK( diagonal_is( m.inertia, 0.4 * v * 4, 0.4 * v * 4, 0.4 * v * 4, 1e-13 ) );
      }
      // a box: V / 3 ( y^2 + z^2 ) with half sizes
      {
        const mass_properties m = shape_mass_properties( make_box( p, q, vec3( 1, 2, 3 ) ), a );
        CHECK( std::fabs( m.volume - 48 ) < 1e-12 );
        CHECK( diagonal_is( m.inertia, 16 * 13, 16 * 10, 16 * 5, 1e-14 ) );
      }
      // a cylinder of radius 1.5 and height 4: V R^2 / 2 along its axis, V ( 3 R^2 + H^2 ) / 12
      // across
      {
        const mass_properties m = shape_mass_properties( make_cylinder( p, q, 2, 1.5 ), a );
        const fp64            v = pi * 2.25 * 4;
        CHECK( std::fabs( m.volume - v ) < 1e-12 );
        const fp64 across = v * ( 3 * 2.25 + 16 ) / 12;
        CHECK( diagonal_is( m.inertia, across, v * 2.25 / 2, across, 1e-14 ) );
        // the frustum with equal radii is the cylinder
        const mass_properties f = shape_mass_properties( make_frustum( p, q, 4, 1.5, 1.5 ), a );
        CHECK( diagonal_is( f.inertia, across, v * 2.25 / 2, across, 1e-13 ) );
      }
      // a cone of radius 1 and height 3 about its centroid: 3/10 V R^2 along, 3/20 V R^2 +
      // 3/80 V H^2 across
      {
        const mass_properties m = shape_mass_properties( make_frustum( p, q, 3, 1, 0 ), a );
        const fp64            v = pi * 3 / 3;
        CHECK( std::fabs( m.volume - v ) < 1e-12 );
        CHECK( len( m.centre ) < 1e-12 );
        const fp64 across = v * ( 3.0 / 20 + 3.0 / 80 * 9 );
        CHECK( diagonal_is( m.inertia, across, 0.3 * v, across, 1e-13 ) );
      }
      // an ellipsoid: V / 5 ( b^2 + c^2 )
      {
        const mass_properties m =
          shape_mass_properties( make_ellipsoid( p, q, vec3( 1, 2, 3 ) ), a );
        const fp64 v = 8 * pi;
        CHECK( diagonal_is( m.inertia, v * 13 / 5, v * 10 / 5, v * 5 / 5, 1e-14 ) );
      }
      // a capsule of half length 1.5 and radius 0.5: the cylinder plus two half balls moved
      // out along the axis
      {
        const fp64            l = 1.5, r = 0.5, h = 2 * l;
        const mass_properties m  = shape_mass_properties( make_segment( p, q, l, r ), a );
        const fp64            vc = pi * r * r * h, vs = 4 * pi / 3 * r * r * r;
        CHECK( std::fabs( m.volume - ( vc + vs ) ) < 1e-12 );
        const fp64 along = vc * r * r / 2 + vs * 0.4 * r * r;
        const fp64 across =
          vc * ( h * h / 12 + r * r / 4 ) + vs * ( 0.4 * r * r + h * h / 4 + 3 * h * r / 8 );
        CHECK( diagonal_is( m.inertia, across, along, across, 1e-13 ) );
      }
      // a rounded box: its volume is shape_volume's, and the lozenge is the box with no height
      {
        const shape           s = make_box( p, q, vec3( 1, 0.5, 0.3 ), 0.2 );
        const mass_properties m = shape_mass_properties( s, a );
        CHECK( std::fabs( m.volume - shape_volume( s ) ) < 1e-12 );
        CHECK( len( m.centre ) < 1e-14 );
        const mass_properties lo = shape_mass_properties( make_rectangle( p, q, 1, 0.3, 0.2 ), a );
        const mass_properties b =
          shape_mass_properties( make_box( p, q, vec3( 1, 0, 0.3 ), 0.2 ), a );
        CHECK( std::fabs( lo.volume - b.volume ) < 1e-14 );
        CHECK(
          diagonal_is( lo.inertia, b.inertia( 0, 0 ), b.inertia( 1, 1 ), b.inertia( 2, 2 ), 1e-14 )
        );
      }
      // the rounded shapes of revolution and boxes: volumes as shape_volume, centres at the
      // origin (the frustum's within the generator's numerical centroid), placement changing
      // nothing, and the tensors against sampled ones
      {
        const shape shapes[] = {
          make_sphere( p, 0.8 ),
          make_segment( p, q, 0.9, 0.3 ),
          make_rectangle( p, q, 0.9, 0.4, 0.25 ),
          make_disc( p, q, 0.7, 0.2 ),
          make_box( p, q, vec3( 0.9, 0.5, 0.3 ), 0.3 ),
          make_cylinder( p, q, 0.6, 0.4, 0.15 ),
          make_frustum( p, q, 1.2, 0.7, 0.2, 0.2 ),
          make_frustum( p, q, 1.2, 0.6, 0, 0.3 ),
          make_box( p, q, vec3( 0.9, 0.5, 0.3 ) ),
          make_cylinder( p, q, 0.6, 0.4 ),
          make_frustum( p, q, 1.2, 0.7, 0.2 ),
          make_ellipsoid( p, q, vec3( 0.9, 0.5, 0.3 ) ),
        };
        uint32 seed = 5;
        for( const shape &s : shapes ) {
          const mass_properties m = shape_mass_properties( s, a );
          CHECK( std::fabs( m.volume - shape_volume( s ) ) < 1e-12 * m.volume );
          CHECK( len( m.centre ) < 1e-6 );
          shape moved             = s;
          moved.position          = vec3( -3, 1, 0 );
          moved.rotation          = quat::identity();
          const mass_properties n = shape_mass_properties( moved, a );
          CHECK( n.volume == m.volume );
          CHECK( n.inertia == m.inertia );
          CHECK( matches_sampled( s, 20000, seed++, a ) );
        }
      }
      // shapes without volume, and the unrounded forms of rounded ones
      {
        const mass_properties seg = shape_mass_properties( make_segment( p, q, 1 ), a );
        CHECK( seg.volume == 0 );
        CHECK( seg.inertia == mat3( 0.0 ) );
        const shape           rb = make_box( p, q, vec3( 1, 2, 3 ), 0.5 );
        const mass_properties u  = shape_mass_properties_unrounded( rb, a );
        CHECK( std::fabs( u.volume - 48 ) < 1e-12 );
        CHECK( diagonal_is( u.inertia, 16 * 13, 16 * 10, 16 * 5, 1e-14 ) );
        CHECK( shape_mass_properties_unrounded( make_sphere( p, 1 ), a ).volume == 0 );
      }
    }

    // True when two tensors agree element by element, to tol relative to a's largest element.
    inline bool tensors_close( const mat3 &a, const mat3 &b, fp64 tol ) {
      fp64 scale = 0;
      for( uint32 i = 0; i < 3; ++i ) {
        for( uint32 j = 0; j < 3; ++j ) {
          scale = std::fmax( scale, std::fabs( a( i, j ) ) );
        }
      }
      for( uint32 i = 0; i < 3; ++i ) {
        for( uint32 j = 0; j < 3; ++j ) {
          if( std::fabs( a( i, j ) - b( i, j ) ) > tol * scale ) {
            INFO( "element " << i << j << ": " << a( i, j ) << " against " << b( i, j ) );
            return false;
          }
        }
      }
      return true;
    }

    TEST_CASE( "shape: mass properties of rounded ellipses and ellipsoids" ) {
      mem::growing_arena a( 1 << 16, 1 << 16, 1 << 24 );
      const quat         q = norm( quat( 0.1, 0.7, -0.2, 0.6 ) );
      const vec3         p( 5, 6, 7 );

      // a round ellipsoid rounded is the bigger sphere, a round ellipse rounded the rounded disc
      {
        const mass_properties e =
          shape_mass_properties( make_ellipsoid( p, q, vec3( 0.7, 0.7, 0.7 ), 0.3 ), a );
        const mass_properties s = shape_mass_properties( make_sphere( p, 1 ), a );
        CHECK( std::fabs( e.volume - s.volume ) < 1e-12 * s.volume );
        CHECK( tensors_close( s.inertia, e.inertia, 1e-12 ) );
        const mass_properties c = shape_mass_properties( make_ellipse( p, q, 0.7, 0.7, 0.2 ), a );
        const mass_properties d = shape_mass_properties( make_disc( p, q, 0.7, 0.2 ), a );
        CHECK( std::fabs( c.volume - d.volume ) < 1e-12 * d.volume );
        CHECK( tensors_close( d.inertia, c.inertia, 1e-12 ) );
      }
      // volumes as shape_volume's Steiner formula, also for long thin ones (to 1000 to 1, where
      // the quadrature still converges), and centres at the origin
      {
        const shape shapes[] = {
          make_ellipsoid( p, q, vec3( 0.9, 0.5, 0.3 ), 0.2 ),
          make_ellipsoid( p, q, vec3( 1, 0.3, 0.05 ), 0.1 ),
          make_ellipsoid( p, q, vec3( 1, 0.03, 0.001 ), 0.01 ),
          make_ellipse( p, q, 0.9, 0.4, 0.2 ),
          make_ellipse( p, q, 1, 0.02, 0.05 ),
          make_ellipse( p, q, 1, 0.001, 0.01 ),
        };
        for( const shape &s : shapes ) {
          const mass_properties m = shape_mass_properties( s, a );
          INFO( "type " << s.core.type << " radius " << s.core.radius );
          CHECK( std::fabs( m.volume - shape_volume( s ) ) < 1e-10 * m.volume );
          CHECK( len( m.centre ) < 1e-14 );
          CHECK( a.pos() == 0 );
        }
      }
      // a tiny radius is near the unrounded ellipsoid, and the ellipse's layer goes to nothing
      {
        const mass_properties e =
          shape_mass_properties( make_ellipsoid( p, q, vec3( 0.9, 0.5, 0.3 ), 1e-9 ), a );
        const mass_properties u =
          shape_mass_properties( make_ellipsoid( p, q, vec3( 0.9, 0.5, 0.3 ) ), a );
        CHECK( tensors_close( u.inertia, e.inertia, 1e-8 ) );
        CHECK( shape_mass_properties( make_ellipse( p, q, 0.9, 0.4, 1e-9 ), a ).volume < 1e-8 );
        CHECK( shape_mass_properties( make_ellipse( p, q, 0.9, 0.4 ), a ).volume == 0 );
      }
      // every type against its sampled tensor, small
      CHECK( sampled_mass_properties( 1000, 1 ) == 3 * sample_kind_count - 5 );
      // the tensors against sampled ones, and placement changing nothing
      {
        const shape shapes[] = {
          make_ellipsoid( p, q, vec3( 0.9, 0.5, 0.3 ), 0.2 ),
          make_ellipsoid( p, q, vec3( 0.2, 0.8, 0.4 ), 0.3 ),
          make_ellipse( p, q, 0.9, 0.4, 0.2 ),
          make_ellipse( p, q, 0.3, 0.8, 0.35 ),
        };
        uint32 seed = 11;
        for( const shape &s : shapes ) {
          const mass_properties m     = shape_mass_properties( s, a );
          shape                 moved = s;
          moved.position              = vec3( -3, 1, 0 );
          moved.rotation              = quat::identity();
          const mass_properties n     = shape_mass_properties( moved, a );
          CHECK( n.volume == m.volume );
          CHECK( n.inertia == m.inertia );
          CHECK( matches_sampled( s, 20000, seed++, a ) );
        }
      }
    }

    TEST_CASE( "shape: mass properties of hulls" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      const quat         q = norm( quat( 0.3, -0.5, 0.2, 0.8 ) );
      const vec3         p( 3, -1, 2 );
      const fp64         r = 0.3;

      // a box hull is the box, rounded and not, in every layout and precision
      {
        vec3  pts[8];
        vec3f ptsf[8];
        for( int i = 0; i < 8; ++i ) {
          pts[i]  = vec3( i & 1 ? 1 : -1, i & 2 ? 2 : -2, i & 4 ? 3 : -3 );
          ptsf[i] = vec3f( fp32( pts[i].x ), fp32( pts[i].y ), fp32( pts[i].z ) );
        }
        const shape hulls[] = {
          make_hull( p, q, make_hull_data( pts, 8, a, a ).hull, r ),
          make_hull( p, q, make_polygon_hull( pts, 8, a, a ).hull, r ),
          make_hull( p, q, make_hull_dataf( ptsf, 8, a, a ).hull, r ),
          make_hull( p, q, make_polygon_hullf( ptsf, 8, a, a ).hull, r ),
        };
        const mass_properties box =
          shape_mass_properties( make_box( p, q, vec3( 1, 2, 3 ), r ), a );
        const mass_properties core = shape_mass_properties( make_box( p, q, vec3( 1, 2, 3 ) ), a );
        for( const shape &h : hulls ) {
          const mass_properties m = shape_mass_properties( h, a );
          const mass_properties u = shape_mass_properties_unrounded( h, a );
          CHECK( std::fabs( m.volume - box.volume ) < 1e-12 * box.volume );
          CHECK( len( m.centre ) < 1e-12 );
          CHECK( tensors_close( box.inertia, m.inertia, 1e-12 ) );
          CHECK( std::fabs( u.volume - 48 ) < 1e-12 );
          CHECK( tensors_close( core.inertia, u.inertia, 1e-12 ) );
        }
      }
      // a flat rectangle hull is the rounded rectangle, a segment hull the capsule, a point hull
      // the sphere
      {
        const vec3 rect[4] =
          { vec3( -1, 0, -0.5 ), vec3( 1, 0, -0.5 ), vec3( 1, 0, 0.5 ), vec3( -1, 0, 0.5 ) };
        const vec3            seg[2]   = { vec3( 0, -1.5, 0 ), vec3( 0, 1.5, 0 ) };
        const vec3            point[1] = { vec3( 4, 5, 6 ) };
        const mass_properties hr =
          shape_mass_properties( make_hull( p, q, make_hull_data( rect, 4, a, a ).hull, r ), a );
        const mass_properties pr =
          shape_mass_properties( make_hull( p, q, make_polygon_hull( rect, 4, a, a ).hull, r ), a );
        const mass_properties er = shape_mass_properties( make_rectangle( p, q, 1, 0.5, r ), a );
        CHECK( std::fabs( hr.volume - er.volume ) < 1e-12 * er.volume );
        CHECK( tensors_close( er.inertia, hr.inertia, 1e-12 ) );
        CHECK( tensors_close( er.inertia, pr.inertia, 1e-12 ) );
        const mass_properties hs =
          shape_mass_properties( make_hull( p, q, make_hull_data( seg, 2, a, a ).hull, r ), a );
        const mass_properties es = shape_mass_properties( make_segment( p, q, 1.5, r ), a );
        CHECK( std::fabs( hs.volume - es.volume ) < 1e-12 * es.volume );
        CHECK( tensors_close( es.inertia, hs.inertia, 1e-12 ) );
        const mass_properties hp =
          shape_mass_properties( make_hull( p, q, make_hull_data( point, 1, a, a ).hull, r ), a );
        const mass_properties ep = shape_mass_properties( make_sphere( p, r ), a );
        CHECK( std::fabs( hp.volume - ep.volume ) < 1e-12 * ep.volume );
        CHECK( len( hp.centre ) < 1e-12 );
        CHECK( tensors_close( ep.inertia, hp.inertia, 1e-12 ) );
      }
      // a lopsided tetrahedron, a flat triangle and a random hull, rounded, against sampled
      // tensors; the rounded tetrahedron's centre is off its core's origin
      {
        const vec3 tet[4] =
          { vec3( 0, 0, 0 ), vec3( 2, 0, 0 ), vec3( 0, 1, 0 ), vec3( 0, 0, 0.5 ) };
        const vec3       tri[3] = { vec3( 0, 0, 0 ), vec3( 1.5, 0, 0 ), vec3( 0, 0, 0.6 ) };
        vec3             cloud[40];
        xor_shift::Rng32 rng( 9 );
        for( int i = 0; i < 40; ++i ) {
          cloud[i] = vec3( rng.drand( -1, 1 ), rng.drand( -0.6, 0.6 ), rng.drand( -0.8, 0.8 ) );
        }
        const hull_data *t        = make_hull_data( tet, 4, a, a ).hull;
        const shape      shapes[] = {
          make_hull( p, q, t, r ),
          make_hull( p, q, make_polygon_hull( tet, 4, a, a ).hull, 0.6 ),
          make_hull( p, q, make_hull_data( tri, 3, a, a ).hull, 0.25 ),
          make_hull( p, q, make_hull_data( cloud, 40, a, a ).hull, 0.2 ),
          make_hull( p, q, make_polygon_hull( cloud, 40, a, a ).hull ),
        };
        uint32 seed = 31;
        for( const shape &s : shapes ) {
          CHECK( matches_sampled( s, 20000, seed++, a ) );
        }
        CHECK( len( shape_mass_properties( shapes[0], a ).centre ) > 1e-3 );
      }
      // a hull of points on a sphere approaches the ball: 2/5 V R^2
      {
        vec3             pts[2000];
        xor_shift::Rng32 rng( 4 );
        for( int i = 0; i < 2000; ++i ) {
          pts[i] = norm(
            vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) ) + vec3( 1e-9, 0, 0 )
          );
        }
        const mass_properties m =
          shape_mass_properties( make_hull( p, q, make_hull_data( pts, 2000, a, a ).hull ), a );
        CHECK( m.volume > 4.1 );
        CHECK( diagonal_is( m.inertia, 0.4 * m.volume, 0.4 * m.volume, 0.4 * m.volume, 0.01 ) );
      }
    }

    // How far a tensor is off another, of its size.
    inline fp64 tensor_off( const mat3 &a, const mat3 &b ) {
      fp64 off = 0, size = 0;
      for( uint32 i = 0; i < 3; ++i ) {
        for( uint32 j = 0; j < 3; ++j ) {
          off += ( a( i, j ) - b( i, j ) ) * ( a( i, j ) - b( i, j ) );
          size += b( i, j ) * b( i, j );
        }
      }
      return std::sqrt( off / size );
    }

    inline mat3 second_matrix( const second_moments &m ) {
      return mat3( vec3( m.xx, m.xy, m.zx ), vec3( m.xy, m.yy, m.yz ), vec3( m.zx, m.yz, m.zz ) );
    }

    // The mass that a hull keeps against the exact one: without a radius the same, with one close,
    // in all four layouts, a copy with its centre moved among them.
    TEST_CASE( "hull mass estimate" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 57 );
      const fp64         shares[3] = { 0, 0.05, 0.2 };
      fp64               worst[3] = {}, sum[3] = {}, copies = 0, volumes = 0, kept = 0;
      uint32             count = 0;
      for( uint32 i = 0; i < 100; ++i ) {
        const uint32 n = 5 + i % 40;
        const vec3   size( 1, rng.drand( 0.2, 1 ), rng.drand( 0.2, 1 ) );
        vec3         p[48];
        vec3f        pf[48];
        random_directions( p, n, i + 1 );
        for( uint32 k = 0; k < n; ++k ) {
          p[k]  = vec3( p[k].x * size.x + 3, p[k].y * size.y, p[k].z * size.z - 1 );
          pf[k] = vec3f( fp32( p[k].x ), fp32( p[k].y ), fp32( p[k].z ) );
        }
        const hull_data_placed base = make_hull_data( p, n, a, a );
        const fp64 reach = bound_of( make_hull( vec3(), quat::identity(), base.hull ).core );
        for( uint32 k = 0; k < 3; ++k ) {
          const fp64  r        = shares[k] * reach;
          const quat  q        = quat::identity();
          const shape hulls[4] = {
            make_hull( vec3(), q, base.hull, r ),
            make_hull( vec3(), q, make_polygon_hull( p, n, a, a ).hull, r ),
            make_hull( vec3(), q, make_hull_dataf( pf, n, a, a ).hull, r ),
            make_hull( vec3(), q, make_polygon_hullf( pf, n, a, a ).hull, r ),
          };
          for( const shape &s : hulls ) {
            const usize           mark  = a.pos();
            const mass_properties m     = shape_mass_estimate( s, a );
            const mass_properties exact = shape_mass_properties( s, a );
            CHECK( a.pos() == mark );
            const fp64 off = tensor_off( m.inertia, exact.inertia );
            worst[k]       = std::fmax( worst[k], off );
            sum[k] += off;
            volumes = std::fmax( volumes, std::fabs( m.volume / exact.volume - 1 ) );
          }
          const hull_data_placed c    = hull_rounded_copy( base, r, a, a );
          const shape            copy = make_hull( vec3(), q, c.hull, r );
          // the moments moved with the vertices are the ones the moved vertices give
          const geometric::helpers::hull_moments_res m =
            geometric::helpers::hull_data_moments( *c.hull, 0, true, a );
          const mat3 solid = second_matrix( geometric::helpers::second_of( m.solid ) );
          const mat3 outer = second_matrix( geometric::helpers::second_of( m.surface ) );
          kept             = std::fmax( kept, tensor_off( second_matrix( c.hull->solid ), solid ) );
          kept   = std::fmax( kept, tensor_off( second_matrix( c.hull->surface ), outer ) );
          copies = std::fmax(
            copies,
            tensor_off(
              shape_mass_estimate( copy, a ).inertia, shape_mass_properties( copy, a ).inertia
            )
          );
        }
        count += 4;
      }
      CHECK( worst[0] < 1e-6 ); // the float layouts' vertices are rounded
      CHECK( sum[1] / count < 0.01 );
      CHECK( worst[1] < 0.06 );
      CHECK( sum[2] / count < 0.05 );
      CHECK( worst[2] < 0.15 );
      CHECK( copies < 0.15 );
      CHECK( kept < 1e-12 );
      CHECK( volumes < 0.01 );
    }

    TEST_CASE( "hull: rounded copies" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      const quat         q = norm( quat( 0.3, -0.5, 0.2, 0.8 ) );
      const vec3         p( 3, -1, 2 );
      const fp64         r = 0.4;
      const vec3 tet[4] = { vec3( 1, 1, 1 ), vec3( 3, 1, 1 ), vec3( 1, 2, 1 ), vec3( 1, 1, 1.5 ) };
      vec3f      tetf[4];
      for( int i = 0; i < 4; ++i ) {
        tetf[i] = vec3f( fp32( tet[i].x ), fp32( tet[i].y ), fp32( tet[i].z ) );
      }
      const vec3 dirs[4] =
        { vec3( 1, 0.2, 0 ), vec3( -0.3, 1, 0.5 ), vec3( 0.1, -0.4, -1 ), vec3( -1, -1, 1 ) };
      // A base and its copy: the copy's shape turns about the rounded hull's centre of mass and
      // covers the same body as the base's placed at the build's centroid; radius 0 copies.
      struct check_copy {
        static void run(
          const shape &base, const shape &copy, fp64 tol, mem::arena_ref a, const vec3 *dirs
        ) {
          CHECK( len( shape_mass_properties( copy, a ).centre ) < tol );
          CHECK( len( shape_mass_properties( base, a ).centre ) > 1e-3 );
          // the copy's mean width is exact, so its volume is the rounded hull's exact one, which
          // the mass properties walk computes for the base too
          CHECK(
            std::fabs( shape_volume( copy ) - shape_mass_properties( base, a ).volume ) <
            tol * shape_volume( copy )
          );
          for( int i = 0; i < 4; ++i ) {
            CHECK( len( support( copy, dirs[i] ) - support( base, dirs[i] ) ) < tol );
          }
        }
      };
      {
        const hull_data_placed b = make_hull_data( tet, 4, a, a );
        const hull_data_placed c = hull_rounded_copy( b, r, a, a );
        check_copy::run(
          make_hull( p + rotate( b.centroid, q ), q, b.hull, r ),
          make_hull( p + rotate( c.centroid, q ), q, c.hull, r ), 1e-12, a, dirs
        );
        hull_data *exact = const_cast<hull_data *>( b.hull );
        refine_mean_width( *exact, a );
        CHECK( std::fabs( c.hull->mean_width - b.hull->mean_width ) < 1e-14 );
        const hull_data_placed z = hull_rounded_copy( b, 0, a, a );
        CHECK( within( z.centroid, b.centroid ) );
        for( uint32 i = 0; i < b.hull->padded_count; ++i ) {
          CHECK( std::fabs( z.hull->x[i] - b.hull->x[i] ) < 1e-15 );
        }
      }
      {
        const polygon_hull_placed b = make_polygon_hull( tet, 4, a, a );
        const polygon_hull_placed c = hull_rounded_copy( b, r, a, a );
        check_copy::run(
          make_hull( p + rotate( b.centroid, q ), q, b.hull, r ),
          make_hull( p + rotate( c.centroid, q ), q, c.hull, r ), 1e-12, a, dirs
        );
        for( uint32 f = 0; f < c.hull->face_count; ++f ) { // every vertex of a face on its plane
          for( uint32 k = c.hull->face_first[f]; k < c.hull->face_first[f + 1]; ++k ) {
            const uint32 v = c.hull->face_vertices[k];
            CHECK(
              std::fabs(
                c.hull->nx[f] * c.hull->x[v] + c.hull->ny[f] * c.hull->y[v] +
                c.hull->nz[f] * c.hull->z[v] - c.hull->offsets[f]
              ) < 1e-12
            );
          }
        }
      }
      {
        const hull_dataf_placed b = make_hull_dataf( tetf, 4, a, a );
        const hull_dataf_placed c = hull_rounded_copy( b, r, a, a );
        check_copy::run(
          make_hull( p + rotate( b.centroid, q ), q, b.hull, r ),
          make_hull( p + rotate( c.centroid, q ), q, c.hull, r ), 1e-6, a, dirs
        );
      }
      {
        const polygon_hullf_placed b = make_polygon_hullf( tetf, 4, a, a );
        const polygon_hullf_placed c = hull_rounded_copy( b, r, a, a );
        check_copy::run(
          make_hull( p + rotate( b.centroid, q ), q, b.hull, r ),
          make_hull( p + rotate( c.centroid, q ), q, c.hull, r ), 1e-6, a, dirs
        );
      }
    }

    TEST_CASE( "shape: support points of the cores" ) {
      vec3 o( 0, 0, 0 );
      quat q = quat::identity();

      CHECK( within( support( make_point( o ), vec3( 1, 2, 3 ) ), o ) );

      shape seg = make_segment( o, q, 2 );
      CHECK( within( support( seg, vec3( 0.3, -2, 0 ) ), vec3( 0, -2, 0 ) ) );

      shape rect = make_rectangle( o, q, 1, 3 );
      CHECK( within( support( rect, vec3( -1, 5, 2 ) ), vec3( -1, 0, 3 ) ) );

      shape disc = make_disc( o, q, 5 );
      CHECK( within( support( disc, vec3( 3, 7, 4 ) ), vec3( 3, 0, 4 ) ) );

      shape box = make_box( o, q, vec3( 1, 2, 3 ) );
      CHECK( within( support( box, vec3( 1, -1, 1 ) ), vec3( 1, -2, 3 ) ) );

      shape cyl = make_cylinder( o, q, 2, 5 );
      CHECK( within( support( cyl, vec3( 3, -1, 4 ) ), vec3( 3, -2, 4 ) ) );

      // The ellipsoid's support point is on its surface, with the surface normal along d.
      vec3  radii( 1, 2, 3 );
      shape ell = make_ellipsoid( o, q, radii );
      vec3  d( 0.3, -0.7, 0.5 );
      vec3  p = support( ell, d );
      vec3  u = p / radii;
      CHECK( fabs( dot( u, u ) - 1 ) < 1e-12 );
      CHECK( len( cross( p / ( radii * radii ), d ) ) < 1e-12 );

      shape ellipse = make_ellipse( o, q, 2, 3 );
      p             = support( ellipse, d );
      CHECK( p.y == 0 );
      CHECK( fabs( ( p.x / 2 ) * ( p.x / 2 ) + ( p.z / 3 ) * ( p.z / 3 ) - 1 ) < 1e-12 );

      // A cone (top radius 0): up gives the apex, down the bottom rim.
      shape cone = make_frustum( o, q, 4, 2, 0 );
      fp64  top  = cone.core.params.frustum.top_y;
      fp64  bot  = cone.core.params.frustum.bottom_y;
      CHECK( within( support( cone.core, vec3( 0, 1, 0 ) ), vec3( 0, top, 0 ) ) );
      CHECK( within( support( cone.core, vec3( 1, -1, 0 ) ), vec3( 2, bot, 0 ) ) );
    }

    TEST_CASE( "shape: rounding adds radius times the unit direction" ) {
      vec3  o( 0, 0, 0 );
      vec3  d( 1, 1, 0 );
      vec3  u = d / len( d );
      shape s = make_sphere( o, 2 );
      CHECK( within( support( s, d ), 2 * u ) );
      shape capsule = make_segment( o, quat::identity(), 3, 0.5 );
      CHECK( within( support( capsule, d ), vec3( 0, 3, 0 ) + 0.5 * u ) );
      shape rbox = make_box( o, quat::identity(), vec3( 1, 2, 3 ), 0.25 );
      CHECK( within( support( rbox, d ), vec3( 1, 2, 3 ) + 0.25 * u ) );
      // d = 0 gives a point of the core and no rounding (no division by 0).
      CHECK( within( support( s, vec3( 0, 0, 0 ) ), o ) );
    }

    TEST_CASE( "shape: every support point is the furthest" ) {
      vec3  p( 1, -2, 3 );
      quat  q        = norm( quat( 0.3, -0.5, 0.2, 0.8 ) );
      shape shapes[] = {
        make_point( p, 0.5 ),
        make_segment( p, q, 2, 0.5 ),
        make_rectangle( p, q, 1, 3, 0.5 ),
        make_disc( p, q, 2, 0.5 ),
        make_ellipse( p, q, 2, 3, 0.5 ),
        make_box( p, q, vec3( 1, 2, 3 ), 0.5 ),
        make_ellipsoid( p, q, vec3( 1, 2, 3 ), 0.5 ),
        make_cylinder( p, q, 2, 1, 0.5 ),
        make_frustum( p, q, 4, 2, 1, 0.5 ),
        make_frustum( p, q, 4, 0, 2, 0.5 ),
      };
      for( const shape &s : shapes ) {
        CHECK( support_is_furthest( s ) );
      }
    }

    TEST_CASE( "shape: placed shapes turn and move the core" ) {
      // A quarter turn about z takes x to y, so the box's y extent becomes its x extent.
      vec3  p( 10, 20, 30 );
      quat  q   = quat::rotation_z( fp64( M_PI / 2 ) );
      shape box = make_box( p, q, vec3( 1, 2, 3 ) );
      CHECK( fabs( support( box, vec3( 1, 0, 0 ) ).x - ( p.x + 2 ) ) < 1e-12 );
      CHECK( fabs( support( box, vec3( 0, 1, 0 ) ).y - ( p.y + 1 ) ) < 1e-12 );
      CHECK( fabs( support( box, vec3( 0, 0, -1 ) ).z - ( p.z - 3 ) ) < 1e-12 );
    }

    TEST_CASE( "shape: frustum centre of mass" ) {
      // Without rounding: the closed form h ( r0^2 + 2 r0 r1 + 3 r1^2 ) / ( 4 ( r0^2 + r0 r1 + r1^2
      // ) ) above the bottom cap.
      fp64 h = 4, r0 = 2, r1 = 1;
      fp64 exact =
        h * ( r0 * r0 + 2 * r0 * r1 + 3 * r1 * r1 ) / ( 4 * ( r0 * r0 + r0 * r1 + r1 * r1 ) );
      shape f = make_frustum( vec3( 0, 0, 0 ), quat::identity(), h, r0, r1 );
      CHECK( fabs( -f.core.params.frustum.bottom_y - exact ) < 1e-12 );
      CHECK( fabs( f.core.params.frustum.top_y - f.core.params.frustum.bottom_y - h ) < 1e-12 );

      // A cone: a quarter of the height.
      shape cone = make_frustum( vec3( 0, 0, 0 ), quat::identity(), h, r0, 0 );
      CHECK( fabs( -cone.core.params.frustum.bottom_y - h / 4 ) < 1e-12 );

      // Rounded with equal radii (a rounded cylinder): symmetric, so half the height.
      shape rc = make_frustum( vec3( 0, 0, 0 ), quat::identity(), h, r0, r0, 0.5 );
      CHECK( fabs( -rc.core.params.frustum.bottom_y - h / 2 ) < 1e-12 );

      // Rounded cones and frustums: the core's centre of mass, measured another way, is at the
      // origin.
      struct {
        fp64 r0, r1, r;
      } cases[] = { { 2, 0, 0.5 }, { 2, 1, 0.5 }, { 0, 3, 1 }, { 1, 0.5, 2 } };
      for( const auto &c : cases ) {
        shape s = make_frustum( vec3( 0, 0, 0 ), quat::identity(), h, c.r0, c.r1, c.r );
        const geometric::shape_params &fp  = s.core.params;
        fp64                           com = frustum_centroid_brute(
          fp.frustum.bottom_y, fp.frustum.top_y, fp.frustum.bottom_radius, fp.frustum.top_radius,
          c.r
        );
        CHECK( fabs( com ) < 1e-4 );
      }
    }

    TEST_CASE( "shape: frustum keeps its place" ) {
      // position is the middle of the axis: the rounded caps end half the height plus the
      // rounding from it, whichever way the frustum is turned.
      vec3  p( 1, 2, 3 );
      fp64  h = 4, r = 0.5;
      shape up = make_frustum( p, quat::identity(), h, 2, 1, r );
      CHECK( fabs( support( up, vec3( 0, 1, 0 ) ).y - ( p.y + h / 2 + r ) ) < 1e-12 );
      CHECK( fabs( support( up, vec3( 0, -1, 0 ) ).y - ( p.y - h / 2 - r ) ) < 1e-12 );

      // A quarter turn about x takes y to z.
      shape turned = make_frustum( p, quat::rotation_x( fp64( M_PI / 2 ) ), h, 2, 1, r );
      CHECK( fabs( support( turned, vec3( 0, 0, 1 ) ).z - ( p.z + h / 2 + r ) ) < 1e-12 );
      CHECK( fabs( support( turned, vec3( 0, 0, -1 ) ).z - ( p.z - h / 2 - r ) ) < 1e-12 );
    }

  } // namespace shape_test
} // namespace styx
