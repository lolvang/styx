#pragma once

namespace styx {
  namespace gjk_test {
    using namespace geometric;

    inline quat random_rotation( xor_shift::Rng32 &rng ) {
      quat q;
      do {
        q = quat( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
      } while( dot( q, q ) > 1 || dot( q, q ) < 1e-6 );
      return norm( q );
    }

    inline vec3 random_point( xor_shift::Rng32 &rng, fp64 r ) {
      return vec3( rng.drand( -r, r ), rng.drand( -r, r ), rng.drand( -r, r ) );
    }

    // A shape of every kind (kind 0 to 9, as shape_type), random size and placement; rounded when
    // `rounded`. Hulls are made from 12 random points in `a`.
    // A seed of its own for each pair of kinds (and pass), so that the all-pairs tests draw
    // the same shapes for a pair however many kinds come before it: adding a kind adds cases
    // and changes no others. The test's seed and the indices mixed by a 32-bit finalizer
    // (murmur3's), never 0.
    inline uint32 pair_seed( uint32 seed, uint32 ka, uint32 kb, uint32 pass = 0 ) {
      uint32 h = seed ^ ( ka * 0x9E3779B9u ) ^ ( kb * 0x85EBCA6Bu ) ^ ( pass * 0xC2B2AE35u );
      h ^= h >> 16;
      h *= 0x85EBCA6Bu;
      h ^= h >> 13;
      h *= 0xC2B2AE35u;
      h ^= h >> 16;
      return h != 0 ? h : 1;
    }

    inline shape random_shape(
      xor_shift::Rng32 &rng, uint32 kind, bool rounded, fp64 spread, mem::arena_ref a
    ) {
      const vec3 p = random_point( rng, spread );
      const quat q = random_rotation( rng );
      const fp64 r = rounded ? rng.drand( 0.05, 0.4 ) : 0;
      switch( kind ) {
        case shape_point: {
          return make_point( p, rounded ? r : 0 );
        } break;
        case shape_segment: {
          return make_segment( p, q, rng.drand( 0.2, 1.5 ), r );
        } break;
        case shape_rectangle: {
          return make_rectangle( p, q, rng.drand( 0.2, 1.5 ), rng.drand( 0.2, 1.5 ), r );
        } break;
        case shape_disc: {
          return make_disc( p, q, rng.drand( 0.2, 1.5 ), r );
        } break;
        case shape_ellipse: {
          return make_ellipse( p, q, rng.drand( 0.2, 1.5 ), rng.drand( 0.2, 1.5 ), r );
        } break;
        case shape_box: {
          vec3 h( rng.drand( 0.2, 1.5 ), rng.drand( 0.2, 1.5 ), rng.drand( 0.2, 1.5 ) );
          return make_box( p, q, h, r );
        } break;
        case shape_ellipsoid: {
          vec3 h( rng.drand( 0.2, 1.5 ), rng.drand( 0.2, 1.5 ), rng.drand( 0.2, 1.5 ) );
          return make_ellipsoid( p, q, h, r );
        } break;
        case shape_cylinder: {
          return make_cylinder( p, q, rng.drand( 0.2, 1.5 ), rng.drand( 0.2, 1.5 ), r );
        } break;
        case shape_frustum: {
          return make_frustum(
            p, q, rng.drand( 0.4, 2.5 ), rng.drand( 0, 1.5 ), rng.drand( 0, 1.5 ), r
          );
        } break;
      }
      vec3 pts[12];
      for( int i = 0; i < 12; ++i ) {
        pts[i] = random_point( rng, 1.2 );
      }
      if( kind == shape_polygon_hull ) {
        return make_hull( p, q, make_polygon_hull( pts, 12, a, a ).hull, r );
      }
      return make_hull( p, q, make_hull_data( pts, 12, a, a ).hull, r );
    }

    // The closest point of triangle a, b, c to p (Ericson, Real-Time Collision Detection 5.1.5).
    inline vec3 closest_on_triangle( const vec3 &p, const vec3 &a, const vec3 &b, const vec3 &c ) {
      vec3 ab = b - a, ac = c - a, ap = p - a;
      fp64 d1 = dot( ab, ap ), d2 = dot( ac, ap );
      if( d1 <= 0 && d2 <= 0 ) {
        return a;
      }
      vec3 bp = p - b;
      fp64 d3 = dot( ab, bp ), d4 = dot( ac, bp );
      if( d3 >= 0 && d4 <= d3 ) {
        return b;
      }
      fp64 vc = d1 * d4 - d3 * d2;
      if( vc <= 0 && d1 >= 0 && d3 <= 0 ) {
        return a + ab * ( d1 / ( d1 - d3 ) );
      }
      vec3 cp = p - c;
      fp64 d5 = dot( ab, cp ), d6 = dot( ac, cp );
      if( d6 >= 0 && d5 <= d6 ) {
        return c;
      }
      fp64 vb = d5 * d2 - d1 * d6;
      if( vb <= 0 && d2 >= 0 && d6 <= 0 ) {
        return a + ac * ( d2 / ( d2 - d6 ) );
      }
      fp64 va = d3 * d6 - d5 * d4;
      if( va <= 0 && ( d4 - d3 ) >= 0 && ( d5 - d6 ) >= 0 ) {
        return b + ( c - b ) * ( ( d4 - d3 ) / ( ( d4 - d3 ) + ( d5 - d6 ) ) );
      }
      fp64 denom = 1 / ( va + vb + vc );
      return a + ab * ( vb * denom ) + ac * ( vc * denom );
    }

    // The squared distance between segments p1-q1 and p2-q2 (Ericson 5.1.9).
    inline fp64 segment_distance_sqr(
      const vec3 &p1, const vec3 &q1, const vec3 &p2, const vec3 &q2
    ) {
      vec3 d1 = q1 - p1, d2 = q2 - p2, r = p1 - p2;
      fp64 a = dot( d1, d1 ), e = dot( d2, d2 ), f = dot( d2, r );
      fp64 s = 0, t = 0;
      auto clamp01 = []( fp64 x ) { return x < 0 ? 0 : ( x > 1 ? 1 : x ); };
      if( a <= 1e-30 && e <= 1e-30 ) {
        return dot( r, r );
      }
      if( a <= 1e-30 ) {
        t = clamp01( f / e );
      } else {
        fp64 c = dot( d1, r );
        if( e <= 1e-30 ) {
          s = clamp01( -c / a );
        } else {
          fp64 b     = dot( d1, d2 );
          fp64 denom = a * e - b * b;
          s          = denom != 0 ? clamp01( ( b * f - c * e ) / denom ) : 0;
          t          = ( b * s + f ) / e;
          if( t < 0 ) {
            t = 0;
            s = clamp01( -c / a );
          } else if( t > 1 ) {
            t = 1;
            s = clamp01( ( b - c ) / a );
          }
        }
      }
      vec3 x = ( p1 + d1 * s ) - ( p2 + d2 * t );
      return dot( x, x );
    }

    inline vec3 world_vertex( const shape &s, uint32 v ) {
      const hull_data &h = *s.core.params.hull.data;
      return s.position + rotate( vec3( h.x[v], h.y[v], h.z[v] ), s.rotation );
    }

    // The squared distance between two disjoint solid hull shapes (radius 0) by brute force:
    // every vertex against every face triangle of the other, every edge against every edge. The
    // faces are those of the exact hull of each shape's vertices (make_convex_hull), since a lean
    // hull's merged faces are flat only to its tolerance and their fans are not the hull's surface.
    inline fp64 brute_distance_sqr( const shape &a, const shape &b ) {
      mem::growing_arena arena( 1 << 16, 1 << 16, 1 << 26 );
      const shape       *s[2] = { &a, &b };
      const convex_hull *hull[2];
      vec3               at[2]; // each exact hull's centroid in world space
      for( int i = 0; i < 2; ++i ) {
        const hull_data &h = *s[i]->core.params.hull.data;
        vec3            *v = arena.push_array<vec3>( h.vertex_count );
        for( uint32 k = 0; k < h.vertex_count; ++k ) {
          v[k] = world_vertex( *s[i], k );
        }
        const convex_hull_placed exact = make_convex_hull( v, h.vertex_count, arena, arena );
        hull[i]                        = exact.hull;
        at[i]                          = exact.centroid;
      }
      // The exact hulls' vertices, back in world space.
      auto vertex = []( const convex_hull &h, const vec3 &c, uint32 k ) {
        return c + vec3( h.x[k], h.y[k], h.z[k] );
      };
      fp64 best = 1e300;
      for( int side = 0; side < 2; ++side ) {
        const convex_hull &hp = *hull[side];
        const convex_hull &hq = *hull[1 - side];
        const vec3        &cp = at[side];
        const vec3        &cq = at[1 - side];
        for( uint32 v = 0; v < hp.vertex_count; ++v ) {
          vec3 x = vertex( hp, cp, v );
          for( uint32 f = 0; f < hq.face_count; ++f ) {
            const uint32 *ids   = hq.face_vertices + hq.face_first[f];
            const uint32  count = hq.face_first[f + 1] - hq.face_first[f];
            for( uint32 k = 1; k + 1 < count; ++k ) {
              vec3 c = closest_on_triangle(
                x, vertex( hq, cq, ids[0] ), vertex( hq, cq, ids[k] ), vertex( hq, cq, ids[k + 1] )
              );
              best = dot( x - c, x - c ) < best ? dot( x - c, x - c ) : best;
            }
          }
        }
      }
      const convex_hull &ha = *hull[0];
      const convex_hull &hb = *hull[1];
      for( uint32 u = 0; u < ha.vertex_count; ++u ) {
        for( uint32 k = ha.vertex_first[u]; k < ha.vertex_first[u + 1]; ++k ) {
          for( uint32 w = 0; w < hb.vertex_count; ++w ) {
            for( uint32 m = hb.vertex_first[w]; m < hb.vertex_first[w + 1]; ++m ) {
              fp64 d = segment_distance_sqr(
                vertex( ha, at[0], u ), vertex( ha, at[0], ha.vertex_neighbours[k] ),
                vertex( hb, at[1], w ), vertex( hb, at[1], hb.vertex_neighbours[m] )
              );
              best = d < best ? d : best;
            }
          }
        }
      }
      return best;
    }

    // What makes a distance result right whatever the shapes: point_a is A's furthest point
    // along -normal and point_b B's along normal (so no pair of points is closer along the
    // normal), and point_a - point_b is normal * distance. Returns the largest gap, relative to
    // `scale`.
    inline fp64 optimality_gap(
      const shape &a, const shape &b, const distance_res &r, fp64 scale
    ) {
      fp64 ga = dot( support( a, -r.normal ) - r.point_a, -r.normal );
      fp64 gb = dot( support( b, r.normal ) - r.point_b, r.normal );
      fp64 gp = len( r.point_a - r.point_b - r.normal * r.distance );
      fp64 g  = ga > gb ? ga : gb;
      g       = gp > g ? gp : g;
      g       = -ga > g ? -ga : g;
      g       = -gb > g ? -gb : g;
      return g / scale;
    }

    TEST_CASE( "gjk: spheres" ) {
      shape a = make_sphere( vec3( 1, 2, 3 ), 0.5 );
      shape b = make_sphere( vec3( 4, 6, 3 ), 1.5 );

      distance_res r = distance( a, b );
      CHECK( r.status == gjk_separated );
      CHECK( r.converged );
      CHECK( fabs( r.distance - 3 ) < 1e-14 );
      CHECK( len( r.normal - vec3( -0.6, -0.8, 0 ) ) < 1e-14 );
      CHECK( len( r.point_a - vec3( 1.3, 2.4, 3 ) ) < 1e-14 );
      CHECK( len( r.point_b - vec3( 3.1, 4.8, 3 ) ) < 1e-14 );
      CHECK( !gjk_intersect( a, b ) );

      shape        c = make_sphere( vec3( 2.5, 4, 3 ), 2.5 ); // centres 2.5 apart, radii 3
      distance_res s = distance( a, c );
      CHECK( s.status == gjk_shallow );
      CHECK( fabs( s.distance + 0.5 ) < 1e-14 ); // 0.5 deep
      CHECK( gjk_intersect( a, c ) );

      distance_res d = distance( a, make_sphere( vec3( 1, 2, 3 ), 1 ) ); // the same centre
      CHECK( d.status == gjk_deep );
      CHECK( d.distance == 0 );
      CHECK( gjk_intersect( a, make_sphere( vec3( 1, 2, 3 ), 1 ) ) );

      distance_res p = distance( make_point( vec3( 0, 0, 0 ) ), make_point( vec3( 0, 0, 0 ) ) );
      CHECK( p.status == gjk_deep );
      distance_res q = distance( make_point( vec3( 0, 0, 0 ) ), make_point( vec3( 0, 3, 4 ) ) );
      CHECK( q.status == gjk_separated );
      CHECK( q.distance == 5 );
    }

    // Capsules against the exact distance between their segments.
    TEST_CASE( "gjk: capsules against the segment distance" ) {
      xor_shift::Rng32 rng( 21 );
      fp64             worst = 0;
      int              apart = 0, shallow = 0, deep = 0;
      for( int i = 0; i < 2000; ++i ) {
        shape a = make_segment(
          random_point( rng, 2 ), random_rotation( rng ), rng.drand( 0.1, 1.5 ), rng.drand( 0, 0.5 )
        );
        shape b = make_segment(
          random_point( rng, 2 ), random_rotation( rng ), rng.drand( 0.1, 1.5 ), rng.drand( 0, 0.5 )
        );
        vec3 ea   = rotate( vec3( 0, a.core.params.segment.half_length, 0 ), a.rotation );
        vec3 eb   = rotate( vec3( 0, b.core.params.segment.half_length, 0 ), b.rotation );
        fp64 core = sqrt(
          segment_distance_sqr( a.position - ea, a.position + ea, b.position - eb, b.position + eb )
        );
        distance_res r = distance( a, b );
        CHECK( r.converged );
        if( core < 1e-9 ) {
          CHECK( r.status == gjk_deep );
          ++deep;
          continue;
        }
        REQUIRE( r.status != gjk_deep );
        fp64 exact = core - a.core.radius - b.core.radius;
        worst      = fabs( r.distance - exact ) > worst ? fabs( r.distance - exact ) : worst;
        CHECK( ( r.status == gjk_separated ) == ( exact > 0 ) );
        CHECK( gjk_intersect( a, b ) == ( exact <= 0 ) );
        ( exact > 0 ? apart : shallow ) += 1;
      }
      CHECK( worst < 1e-12 );
      CHECK( apart > 100 );
      CHECK( shallow > 100 );
    }

    // Polyhedra against the brute-force distance over every feature pair.
    inline void hulls_brute( int count ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 22 );
      fp64               worst = 0;
      int                apart = 0, deep = 0;
      for( int i = 0; i < count; ++i ) {
        shape        x = random_shape( rng, shape_hull, false, 2.5, a );
        shape        y = i % 2 == 0 ? random_shape( rng, shape_hull, false, 2.5, a ) :
                                      random_shape( rng, shape_box, false, 2.5, a );
        distance_res r = distance( x, y );
        CHECK( r.converged );
        if( r.status == gjk_deep ) {
          ++deep;
          CHECK( gjk_intersect( x, y ) );
          continue;
        }
        if( y.core.type == shape_box ) {
          continue; // the box has no hull data for the brute force; covered by the gaps below
        }
        fp64 exact = sqrt( brute_distance_sqr( x, y ) );
        worst      = fabs( r.distance - exact ) > worst ? fabs( r.distance - exact ) : worst;
        CHECK( !gjk_intersect( x, y ) );
        ++apart;
      }
      CHECK( worst < 1e-12 );
      CHECK( apart > count / 8 );
      CHECK( deep > count / 8 );
    }

    TEST_CASE( "gjk: hulls against brute force" ) { hulls_brute( 100 ); }

    // Every pair of kinds, rounded or not: the result is optimal (no closer pair along the normal),
    // symmetric, unchanged by moving both shapes together or by the starting direction, and
    // intersect agrees with it.
    inline void gjk_every_pair( int per ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 23 ), ways( 29 );
      fp64               worst_gap = 0, worst_sym = 0, worst_move = 0, worst_bound = 0;
      uint32             most      = 0;
      int                counts[3] = { 0, 0, 0 };
      bool               converged = true, agree = true, normals = true;
      for( uint32 ka = 0; ka <= shape_polygon_hull; ++ka ) {
        for( uint32 kb = 0; kb <= shape_polygon_hull; ++kb ) {
          rng.reseed( pair_seed( 23, ka, kb ) );
          for( int i = 0; i < per; ++i ) {
            bool         rounded = i % 2 == 1;
            shape        x       = random_shape( rng, ka, rounded, 2.5, a );
            shape        y       = random_shape( rng, kb, rounded && i % 4 == 1, 2.5, a );
            distance_res r       = distance( x, y );
            converged            = converged && r.converged;
            most                 = r.iterations > most ? r.iterations : most;
            counts[r.status] += 1;
            agree = agree && gjk_intersect( x, y ) == ( r.status != gjk_separated );
            // no direction gives more than the distance, or above 0 to shapes that overlap
            for( int k = 0; k < 4; ++k ) {
              const vec3 way =
                norm( k == 0 ? x.position - y.position : random_point( ways, 1 ) );
              worst_bound = fmax( worst_bound, distance_along( x, y, way ) - r.distance );
            }
            if( r.status == gjk_deep ) {
              continue;
            }
            const fp64 off = fabs( distance_along( x, y, r.normal ) - r.distance );
            worst_bound    = fmax( worst_bound, off );
            normals    = normals && fabs( len( r.normal ) - 1 ) < 1e-14;
            fp64 scale = 1 + len( x.position ) + len( y.position );
            fp64 gap   = optimality_gap( x, y, r, scale );
            worst_gap  = gap > worst_gap ? gap : worst_gap;

            distance_res back = distance( y, x );
            fp64         sym  = fabs( back.distance - r.distance ) + len( back.normal + r.normal );
            worst_sym         = sym > worst_sym ? sym : worst_sym;

            vec3 t( 3.25, -1.5, 0.75 );
            x.position += t;
            y.position += t;
            distance_res moved = distance( x, y, vec3( 0.3, 0.2, -1 ) ); // another start, too
            fp64         m     = fabs( moved.distance - r.distance );
            worst_move         = m > worst_move ? m : worst_move;
          }
        }
      }
      CHECK( converged );
      CHECK( agree );
      CHECK( normals );
      // On curved shapes rounding sometimes stops GJK before the 1e-12 tolerance, within about
      // 1e-8 of the distance (measured 1e-10 here); the order of the shapes changes nothing.
      CHECK( worst_gap < 1e-8 );
      CHECK( worst_bound < 1e-8 );
      CHECK( worst_sym == 0 );
      CHECK( worst_move < 1e-8 );
      CHECK( most < 64 );
      CHECK( counts[gjk_separated] > 1000 * per / 40 );
      CHECK( counts[gjk_shallow] > 50 * per / 40 );
      CHECK( counts[gjk_deep] > 200 * per / 40 );
    }

    TEST_CASE( "gjk: every pair of kinds" ) { gjk_every_pair( 4 ); }

    // With a reach: the distance to the bit within it, only that they are further apart beyond.
    TEST_CASE( "gjk: a reach" ) {
      xor_shift::Rng32 rng( 41 );
      uint32           wrong = 0, inside = 0, beyond = 0, fewer = 0, more = 0;
      for( uint32 i = 0; i < 3000; ++i ) {
        const fp64  radius = i % 3 == 0 ? 0.2 : 0;
        const shape a =
          make_box( random_point( rng, 2 ), random_rotation( rng ), vec3( 0.5, 0.3, 0.8 ), radius );
        const vec3         at      = random_point( rng, 2 );
        const quat         q       = random_rotation( rng );
        const shape        b       = i % 4 == 0 ? make_box( at, q, vec3( 0.4 ) ) :
                                     i % 4 == 1 ? make_cylinder( at, q, 0.4, 0.6 ) :
                                     i % 4 == 2 ? make_segment( at, q, 0.7, 0.1 ) :
                                                  make_point( at );
        const distance_res d       = distance( a, b );
        const fp64         reach[] = { 0, 0.3, 1, d.distance * 0.99, d.distance * 1.01, 1e300 };
        for( const fp64 r : reach ) {
          if( r < 0 ) {
            continue;
          }
          const bool         in = d.distance <= r;
          const distance_res w  = distance_within( a, b, r );
          wrong += gjk_within( a, b, r ) == in ? 0 : 1;
          if( w.status == gjk_beyond ) {
            wrong += in || w.distance != r ? 1 : 0;
            ++beyond;
          } else {
            const bool same = w.status == d.status && w.distance == d.distance &&
                              w.normal == d.normal && w.point_a == d.point_a &&
                              w.point_b == d.point_b;
            wrong += same ? 0 : 1;
          }
          inside += in ? 1 : 0;
          fewer += w.iterations < d.iterations ? 1 : 0;
          more += w.iterations > d.iterations ? 1 : 0;
        }
      }
      CHECK( wrong == 0 );
      CHECK( more == 0 );
      CHECK( inside > 1000 );
      CHECK( beyond > 1000 );
      CHECK( fewer > 1000 );
    }

    // GJK seeded with 1 to 4 support points (as another algorithm would hand them over) reaches
    // the same distance as from one direction, and the same intersection answer.
    inline void gjk_seeded_pairs( int per ) {
      namespace gh = geometric::helpers;
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 );
      xor_shift::Rng32   rng( 31 );
      fp64               worst = 0;
      bool               agree = true, deep_agree = true;
      for( uint32 ka = 0; ka <= shape_polygon_hull; ++ka ) {
        for( uint32 kb = 0; kb <= shape_polygon_hull; ++kb ) {
          rng.reseed( pair_seed( 31, ka, kb ) );
          for( int i = 0; i < per; ++i ) {
            const shape         x  = random_shape( rng, ka, i % 2 == 1, 2.5, a );
            const shape         y  = random_shape( rng, kb, i % 4 == 1, 2.5, a );
            const gh::gjk_shape sx = gh::gjk_prepare( x );
            const gh::gjk_shape sy = gh::gjk_prepare( y );
            const fp64          rr = x.core.radius + y.core.radius;
            gh::gjk_vertex      seed[4];
            const uint32        seeds = 1 + uint32( i ) % 4;
            for( uint32 k = 0; k < seeds; ++k ) {
              const vec3 d = random_point( rng, 1 );
              seed[k].a    = gh::gjk_support( sx, d );
              seed[k].b    = gh::gjk_support( sy, -d );
              seed[k].w    = seed[k].a - seed[k].b;
            }
            const gh::gjk_run plain  = gh::gjk( sx, sy, vec3( 0, 0, 0 ), -1 );
            const gh::gjk_run seeded = gh::gjk_seeded( sx, sy, seed, seeds, -1, 0 );
            deep_agree               = deep_agree && plain.deep == seeded.deep;
            agree = agree && gh::gjk( sx, sy, vec3( 0, 0, 0 ), rr ).intersect ==
                               gh::gjk_seeded( sx, sy, seed, seeds, rr, 0 ).intersect;
            if( !plain.deep && !seeded.deep ) {
              const fp64 scale = 1 + len( x.position ) + len( y.position );
              const fp64 gap   = fabs( len( plain.v ) - len( seeded.v ) ) / scale;
              worst            = gap > worst ? gap : worst;
            }
          }
        }
      }
      CHECK( deep_agree );
      CHECK( agree );
      CHECK( worst < 1e-8 ); // both within GJK's tolerance on curved shapes
    }

    TEST_CASE( "gjk: seeded with support points" ) { gjk_seeded_pairs( 4 ); }

    // Degenerate configurations: parallel edges and faces, touching, flat against flat.
    TEST_CASE( "gjk: degenerate configurations" ) {
      quat id = quat( 0, 0, 0, 1 );
      // Boxes face to face, 0.5 apart, the faces' overlap a square: any point of it is closest.
      shape        a = make_box( vec3( 0, 0, 0 ), id, vec3( 1, 1, 1 ) );
      shape        b = make_box( vec3( 2.5, 0.3, -0.2 ), id, vec3( 1, 1, 1 ) );
      distance_res r = distance( a, b );
      CHECK( r.status == gjk_separated );
      CHECK( fabs( r.distance - 0.5 ) < 1e-14 );
      CHECK( len( r.normal - vec3( -1, 0, 0 ) ) < 1e-14 );
      CHECK( fabs( r.point_a.x - 1 ) < 1e-14 );
      CHECK( fabs( r.point_b.x - 1.5 ) < 1e-14 );

      // Touching faces: the cores touch, so it is deep (EPA's work), and they intersect.
      shape t = make_box( vec3( 2, 0.3, -0.2 ), id, vec3( 1, 1, 1 ) );
      CHECK( distance( a, t ).status == gjk_deep );
      CHECK( gjk_intersect( a, t ) );

      // Parallel segments side by side, and in line.
      shape        s1 = make_segment( vec3( 0, 0, 0 ), id, 1 );
      shape        s2 = make_segment( vec3( 2, 0.5, 0 ), id, 1 );
      distance_res p  = distance( s1, s2 );
      CHECK( fabs( p.distance - 2 ) < 1e-14 );
      shape        s3 = make_segment( vec3( 0, 3, 0 ), id, 1 );
      distance_res q  = distance( s1, s3 );
      CHECK( fabs( q.distance - 1 ) < 1e-14 );
      CHECK( len( q.normal - vec3( 0, -1, 0 ) ) < 1e-14 );

      // Coplanar discs, apart and overlapping: no volume anywhere.
      shape d1 = make_disc( vec3( 0, 0, 0 ), id, 1 );
      shape d2 = make_disc( vec3( 3, 0, 0 ), id, 1.5 );
      CHECK( fabs( distance( d1, d2 ).distance - 0.5 ) < 1e-12 );
      shape d3 = make_disc( vec3( 2, 0, 0 ), id, 1.5 );
      CHECK( distance( d1, d3 ).status == gjk_deep );

      // A point on a box's face and just off it.
      CHECK( distance( make_point( vec3( 1, 0.2, 0.3 ) ), a ).status == gjk_deep );
      distance_res e = distance( make_point( vec3( 1 + 1e-6, 0.2, 0.3 ) ), a );
      CHECK( e.status == gjk_separated );
      CHECK( fabs( e.distance - 1e-6 ) < 1e-15 );
    }
  } // namespace gjk_test
} // namespace styx
