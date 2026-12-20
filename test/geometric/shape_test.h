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

    // Every core type at a few sizes and radii, turned and moved, against its sampled volume
    // (within 5 standard errors and 1e-3 of the volume, for the boundary's few points GJK may
    // put either side). The hulls' mean widths are refined first: the check is on the formula,
    // not on the build's estimate. Returns the number of shapes checked.
    inline int sampled_volumes( uint32 samples, int sizes ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      vec3               pts[40];
      xor_shift::Rng32   rng( 9 );
      for( int i = 0; i < 40; ++i ) {
        pts[i] = vec3( rng.drand( -1, 1 ), rng.drand( -0.6, 0.6 ), rng.drand( -0.8, 0.8 ) );
      }
      vec3f ptsf[40];
      for( int i = 0; i < 40; ++i ) {
        ptsf[i] = vec3f( fp32( pts[i].x ), fp32( pts[i].y ), fp32( pts[i].z ) );
      }
      hull_data     *h   = const_cast<hull_data *>( make_hull_data( pts, 40, a, a ).hull );
      polygon_hull  *ph  = const_cast<polygon_hull *>( make_polygon_hull( pts, 40, a, a ).hull );
      hull_dataf    *hf  = const_cast<hull_dataf *>( make_hull_dataf( ptsf, 40, a, a ).hull );
      polygon_hullf *phf = const_cast<polygon_hullf *>( make_polygon_hullf( ptsf, 40, a, a ).hull );
      refine_mean_width( *h, a );
      refine_mean_width( *ph, a );
      refine_mean_width( *hf, a );
      refine_mean_width( *phf, a );
      const quat q       = norm( quat( 0.3, -0.5, 0.2, 0.8 ) );
      const vec3 p       = vec3( 3, -1, 2 );
      const fp64 radii[] = { 0, 0.15, 0.6 };
      int        checked = 0;
      bool       good    = true;
      for( int k = 0; k < sizes; ++k ) {
        const fp64 u = 0.5 + 0.4 * k; // the size
        for( const fp64 rr : radii ) {
          const fp64  r        = rr * u;
          const shape shapes[] = {
            make_point( p, r ),
            make_segment( p, q, 0.9 * u, r ),
            make_rectangle( p, q, 0.9 * u, 0.4 * u, r ),
            make_disc( p, q, 0.7 * u, r ),
            make_ellipse( p, q, 0.9 * u, 0.3 * u, r ),
            make_box( p, q, vec3( 0.9, 0.5, 0.3 ) * u, r ),
            make_ellipsoid( p, q, vec3( 0.9, 0.5, 0.3 ) * u, r ),
            make_cylinder( p, q, 0.6 * u, 0.4 * u, r ),
            make_frustum( p, q, 1.2 * u, 0.7 * u, 0.2 * u, r ),
            make_frustum( p, q, 1.2 * u, 0.6 * u, 0, r ),
            make_hull( p, q, h, r ),
            make_hull( p, q, ph, r ),
            make_hull( p, q, hf, r ),
            make_hull( p, q, phf, r ),
          };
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
