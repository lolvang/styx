#pragma once

namespace styx {
  namespace hull_cut_test {
    using namespace geometric;

    inline vec3 in_ball( xor_shift::Rng32 &rng ) {
      for( ;; ) {
        const vec3 p( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        if( dot( p, p ) <= 1 && dot( p, p ) > 1e-6 ) {
          return p;
        }
      }
    }

    inline const hull_data *a_box( const vec3 &half, mem::arena_ref a ) {
      vec3 p[8];
      for( int i = 0; i < 8; ++i ) {
        p[i] = vec3( i & 1 ? half.x : -half.x, i & 2 ? half.y : -half.y, i & 4 ? half.z : -half.z );
      }
      return make_hull_data( p, 8, a, a ).hull;
    }

    // A prism round z, whose caps of `sides` corners are stored in several faces.
    inline const hull_data *a_prism( uint32 sides, mem::arena_ref a ) {
      vec3 p[128];
      for( uint32 i = 0; i < sides; ++i ) {
        const fp64 t = 6.283185307179586 * i / sides;
        p[2 * i]     = vec3( cos( t ), sin( t ), 0.5 );
        p[2 * i + 1] = vec3( cos( t ), sin( t ), -0.5 );
      }
      return make_hull_data( p, 2 * sides, a, a ).hull;
    }

    inline const hull_data *a_rock( uint32 points, xor_shift::Rng32 &rng, mem::arena_ref a ) {
      vec3 p[128];
      for( uint32 i = 0; i < points; ++i ) {
        p[i] = in_ball( rng );
      }
      return make_hull_data( p, points, a, a ).hull;
    }

    // A hull's box, prism or rock.
    inline const hull_data *a_hull( int kind, xor_shift::Rng32 &rng, mem::arena_ref a ) {
      switch( kind % 3 ) {
        case 0: {
          return a_box( vec3( 1, 0.7, 0.4 ), a );
        } break;
        case 1: {
          return a_prism( 20, a );
        } break;
      }
      return a_rock( 40, rng, a );
    }

    inline vec3 corner( const hull_data &h, uint32 v ) { return vec3( h.x[v], h.y[v], h.z[v] ); }

    // Every edge is in two faces, Euler's count holds, no corner stands outside a face, and the
    // climb finds the furthest corner.
    inline bool sound( const hull_data &h, mem::arena_ref a ) {
      const uint32 slots = h.vertex_first[h.vertex_count];
      uint32      *ids   = a.push_array<uint32>( h.vertex_count );
      uint32       walks = 0;
      if( h.vertex_count + h.face_count != slots / 2 + 2 ) {
        return false;
      }
      for( uint32 f = 0; f < h.face_count; ++f ) {
        walks += geometric::helpers::hull_face( h, f, ids );
        const fp64 top = dot( h.normals[f], corner( h, ids[0] ) );
        for( uint32 v = 0; v < h.vertex_count; ++v ) {
          if( dot( h.normals[f], corner( h, v ) ) > top + 1e-5 ) {
            return false;
          }
        }
      }
      xor_shift::Rng32 rng( 5 );
      for( int i = 0; i < 50; ++i ) {
        const vec3   d    = in_ball( rng );
        const uint32 at   = geometric::helpers::hull_climb( h, 0, d );
        const uint32 best = geometric::helpers::hull_scan( h, d );
        if( dot( corner( h, best ) - corner( h, at ), d ) > 1e-12 ) {
          return false;
        }
      }
      return walks == slots;
    }

    // Each face lies where its source says: in the old hull's face, or in the plane that made it.
    inline bool sources_fit(
      const hull_piece &p, const hull_data &old, const hull_plane *planes, uint32 count,
      mem::arena_ref a
    ) {
      const hull_data &h     = *p.hull.hull;
      uint32          *ids   = a.push_array<uint32>( h.vertex_count );
      const uint32     whole = old.piece_first != 0 ? old.piece_first : old.face_count;
      for( uint32 f = 0; f < h.face_count; ++f ) {
        const uint32 from = p.face_source[f];
        if( from >= old.face_count + count || ( from >= whole && from < old.face_count ) ) {
          return false;
        }
        const vec3   n = from < whole ? old.normals[from] : planes[from - old.face_count].normal;
        const fp64   d = from < whole ? dot( n, corner( old, old.face_edges[2 * from] ) ) :
                                        planes[from - old.face_count].offset;
        const uint32 corners = geometric::helpers::hull_face( h, f, ids );
        for( uint32 k = 0; k < corners; ++k ) {
          if( fabs( dot( n, corner( h, ids[k] ) + p.hull.centroid ) - d ) > 1e-5 ) {
            return false;
          }
        }
        if( len( n - h.normals[f] ) > 1e-12 ) {
          return false;
        }
      }
      return true;
    }

    TEST_CASE( "hull_cut: a box in two" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 ), work( 1 << 20, 1 << 20, 1 << 28 );
      const hull_data   *box   = a_box( vec3( 1, 2, 3 ), a );
      const hull_plane   plane = { vec3( 1, 0, 0 ), 0.5 };
      hull_cut_options   options;
      options.face_sources     = true;
      const usize       before = work.pos();
      const hull_halves r      = split_hull( *box, plane, a, work, options );
      CHECK( work.pos() == before );
      REQUIRE( r.cut );
      CHECK( fabs( r.below.hull.hull->volume - 36 ) < 1e-12 );
      CHECK( fabs( r.above.hull.hull->volume - 12 ) < 1e-12 );
      CHECK( len( r.below.hull.centroid - vec3( -0.25, 0, 0 ) ) < 1e-12 );
      CHECK( len( r.above.hull.centroid - vec3( 0.75, 0, 0 ) ) < 1e-12 );
      const hull_piece *sides[2] = { &r.below, &r.above };
      for( int i = 0; i < 2; ++i ) {
        const hull_data &h = *sides[i]->hull.hull;
        CHECK( h.vertex_count == 8 );
        CHECK( h.face_count == 6 );
        CHECK( sound( h, a ) );
        uint32 made = 0;
        for( uint32 f = 0; f < h.face_count; ++f ) {
          made += sides[i]->face_source[f] == box->face_count ? 1 : 0;
        }
        CHECK( made == 1 );
      }
      // not asked for
      CHECK( split_hull( *box, plane, a, work ).below.face_source == nullptr );
    }

    TEST_CASE( "hull_cut: planes that don't cut" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 ), work( 1 << 20, 1 << 20, 1 << 28 );
      const hull_data   *box = a_box( vec3( 1, 1, 1 ), a );
      const vec3         x( 1, 0, 0 ), edge = norm( vec3( 1, 1, 0 ) );
      CHECK( !split_hull( *box, { x, 2 }, a, work ).cut );
      CHECK( !split_hull( *box, { x, -2 }, a, work ).cut );
      CHECK( !split_hull( *box, { x, 1 }, a, work ).cut );                    // along a face
      CHECK( !split_hull( *box, { edge, sqrt( 2.0 ) }, a, work ).cut );       // along an edge
      CHECK( split_hull( *box, { edge, sqrt( 2.0 ) - 0.01 }, a, work ).cut ); // the edge off
      const hull_halves r = split_hull( *box, { x, 2 }, a, work );
      CHECK( r.below.hull.hull == nullptr );
      CHECK( r.above.hull.hull == nullptr );

      // clip_hull gives the whole hull again, or nothing
      const hull_plane past = { x, 2 }, before = { x, -2 };
      const hull_piece whole = clip_hull( *box, &past, 1, a, work );
      REQUIRE( whole.hull.hull != nullptr );
      CHECK( whole.hull.hull != box );
      CHECK( fabs( whole.hull.hull->volume - 8 ) < 1e-12 );
      CHECK( clip_hull( *box, nullptr, 0, a, work ).hull.hull != nullptr );
      CHECK( clip_hull( *box, &before, 1, a, work ).hull.hull == nullptr );

      // flat hulls are left alone
      const vec3       square[4] = { { 0, 0, 0 }, { 1, 0, 0 }, { 1, 1, 0 }, { 0, 1, 0 } };
      const hull_data *flat      = make_hull_data( square, 4, a, a ).hull;
      REQUIRE( flat->dimension == 2 );
      CHECK( !split_hull( *flat, { x, 0 }, a, work ).cut );
      CHECK( clip_hull( *flat, &past, 1, a, work ).hull.hull == nullptr );
    }

    TEST_CASE( "hull_cut: the thinnest piece wanted" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 ), work( 1 << 20, 1 << 20, 1 << 28 );
      const hull_data   *box = a_box( vec3( 1, 1, 1 ), a );
      const vec3         x( 1, 0, 0 );
      hull_cut_options   options;
      options.thinnest = 0.1;
      CHECK( split_hull( *box, { x, 0.95 }, a, work ).cut );
      CHECK( !split_hull( *box, { x, 0.95 }, a, work, options ).cut );
      CHECK( !split_hull( *box, { x, -0.95 }, a, work, options ).cut );
      CHECK( split_hull( *box, { x, 0.85 }, a, work, options ).cut );
      // two planes that leave a slab between them
      const hull_plane slab[2] = { { x, 0.03 }, { -x, 0.03 } };
      const hull_plane more[2] = { { x, 0.06 }, { -x, 0.06 } };
      CHECK( clip_hull( *box, slab, 2, a, work ).hull.hull != nullptr );
      CHECK( clip_hull( *box, slab, 2, a, work, options ).hull.hull == nullptr );
      CHECK( clip_hull( *box, more, 2, a, work, options ).hull.hull != nullptr );
    }

    TEST_CASE( "hull_cut: random planes, and the pieces cut again" ) {
      xor_shift::Rng32   rng( 7 );
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 ), work( 1 << 20, 1 << 20, 1 << 28 );
      hull_cut_options   options;
      options.face_sources = true;
      bool cut = true, fits = true, whole = true, from = true, mass = true, touch = true;
      for( int i = 0; i < 90; ++i ) {
        a.reset();
        const hull_data *h = a_hull( i, rng, a );
        for( int depth = 0; depth < 8; ++depth ) {
          const vec3        n     = norm( in_ball( rng ) );
          const hull_plane  plane = { n, dot( n, in_ball( rng ) ) * 0.1 * h->mean_width };
          const hull_halves r     = split_hull( *h, plane, a, work, options );
          if( !r.cut ) {
            cut = false;
            break;
          }
          const hull_plane other = { -plane.normal, -plane.offset };
          const hull_data &x = *r.below.hull.hull, &y = *r.above.hull.hull;
          whole               = whole && sound( x, a ) && sound( y, a );
          fits                = fits && fabs( ( x.volume + y.volume ) / h->volume - 1 ) < 1e-5;
          from                = from && sources_fit( r.below, *h, &plane, 1, a ) &&
                                sources_fit( r.above, *h, &other, 1, a );
          const contact_res c = gjk_epa_contact(
            make_hull( r.below.hull.centroid, quat::identity(), &x ),
            make_hull( r.above.hull.centroid, quat::identity(), &y ), work, 0
          );
          touch = touch && fabs( c.distance ) < 1e-5;
          // the same body as its corners give
          vec3 *points = a.push_array<vec3>( x.vertex_count );
          for( uint32 v = 0; v < x.vertex_count; ++v ) {
            points[v] = corner( x, v );
          }
          const hull_data_placed again =
            make_hull_data( points, x.vertex_count, a, a, hull_interior_none, 0 );
          mass = mass && len( again.centroid ) < 1e-5 &&
                 fabs( again.hull->volume / x.volume - 1 ) < 1e-5 &&
                 fabs( again.hull->solid.xx / x.solid.xx - 1 ) < 1e-4;
          h    = i % 2 == 0 ? &x : &y;
        }
      }
      CHECK( cut );
      CHECK( whole );
      CHECK( fits );
      CHECK( from );
      CHECK( mass );
      CHECK( touch );
    }

    TEST_CASE( "hull_cut: planes through corners, along edges and beside faces" ) {
      xor_shift::Rng32   rng( 9 );
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 ), work( 1 << 20, 1 << 20, 1 << 28 );
      bool               whole = true, fits = true;
      uint32             cuts = 0;
      for( int i = 0; i < 600; ++i ) {
        a.reset();
        const hull_data *h      = a_hull( i, rng, a );
        const uint32     v      = uint32( rng.drand() * h->vertex_count );
        const uint32     f      = uint32( rng.drand() * h->face_count );
        const uint32     w      = h->vertex_neighbours[h->vertex_first[v]];
        const fp64       little = pow( 10, rng.drand( -12, -1 ) );
        vec3             n      = norm( in_ball( rng ) );
        fp64             d      = dot( n, corner( *h, v ) );
        if( i % 4 == 1 ) {
          n = norm( cross( corner( *h, w ) - corner( *h, v ), n ) );
          d = dot( n, corner( *h, v ) );
        } else if( i % 4 == 2 ) {
          n = h->normals[f];
          d = dot( n, corner( *h, h->face_edges[2 * f] ) ) - little;
        } else if( i % 4 == 3 ) {
          n = norm( h->normals[f] + n * little );
          d = dot( n, corner( *h, h->face_edges[2 * f] ) );
        }
        const hull_halves r = split_hull( *h, { n, d }, a, work );
        if( r.cut ) {
          const hull_data &x = *r.below.hull.hull, &y = *r.above.hull.hull;
          ++cuts;
          whole = whole && sound( x, a ) && sound( y, a );
          fits  = fits && fabs( ( x.volume + y.volume ) / h->volume - 1 ) < 1e-5;
        }
      }
      CHECK( cuts > 300 );
      CHECK( whole );
      CHECK( fits );
    }

    TEST_CASE( "hull_cut: a hull in cells" ) {
      xor_shift::Rng32   rng( 11 );
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 ), work( 1 << 20, 1 << 20, 1 << 28 );
      constexpr uint32   count = 12;
      hull_cut_options   options;
      options.face_sources = true;
      bool whole = true, from = true, same = true, given_back = true;
      for( int i = 0; i < 12; ++i ) {
        a.reset();
        const hull_data *h = a_hull( i, rng, a );
        // the cells of the points nearest to each of a few points
        vec3       at[count];
        hull_plane planes[count][count - 1];
        hull_cell  cells[count];
        for( uint32 k = 0; k < count; ++k ) {
          at[k] = in_ball( rng ) * 0.5;
        }
        for( uint32 k = 0; k < count; ++k ) {
          uint32 p = 0;
          for( uint32 j = 0; j < count; ++j ) {
            if( j != k ) {
              // each plane is worked out once, and turned round for the other cell
              const uint32 lo = k < j ? k : j, hi = k < j ? j : k;
              const vec3   n = norm( at[hi] - at[lo] );
              const fp64   d = dot( n, ( at[lo] + at[hi] ) * 0.5 );
              planes[k][p++] = k == lo ? hull_plane{ n, d } : hull_plane{ -n, -d };
            }
          }
          cells[k] = { planes[k], count - 1 };
        }
        const usize                  before = work.pos();
        const col::slice<hull_piece> pieces = clip_hull_cells( *h, cells, count, a, work, options );
        given_back                          = given_back && work.pos() == before;
        REQUIRE( pieces.count == count );
        fp64 volume = 0;
        for( uint32 k = 0; k < count; ++k ) {
          // each as clip_hull gives it alone, here with one arena for everything
          const hull_piece one = clip_hull( *h, planes[k], count - 1, a, a, options );
          const hull_data *x = pieces[k].hull.hull, *y = one.hull.hull;
          same = same && ( x == nullptr ) == ( y == nullptr );
          if( x == nullptr || y == nullptr ) {
            continue;
          }
          same = same && x->vertex_count == y->vertex_count && x->volume == y->volume &&
                 memcmp( x->x, y->x, x->vertex_count * sizeof( fp64 ) ) == 0;
          volume += x->volume;
          whole = whole && sound( *x, a );
          from  = from && sources_fit( pieces[k], *h, planes[k], count - 1, a );
        }
        CHECK( fabs( volume / h->volume - 1 ) < 1e-9 );
      }
      CHECK( whole );
      CHECK( from );
      CHECK( same );
      CHECK( given_back );
      CHECK( clip_hull_cells( *a_box( vec3( 1, 1, 1 ), a ), nullptr, 0, a, work ).count == 0 );
    }

    // A crater in the top of a cube: the bowl is a convex cell of planes, what is outside it stays
    // in one piece per plane, and what is inside it is rubble. Together they are the cube.
    TEST_CASE( "hull_cut: a crater" ) {
      xor_shift::Rng32   rng( 13 );
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 ), work( 1 << 20, 1 << 20, 1 << 28 );
      const hull_data   *cube  = a_box( vec3( 1, 1, 1 ), a );
      constexpr uint32   walls = 8, bowl = 5 + walls, stones = 15;
      // the floor first, so that all below it stays whole, then a box round the crater, then the
      // sloping walls
      hull_plane bowl_planes[bowl] =
        { { vec3( 0, 0, -1 ), -0.7 },
          { vec3( 1, 0, 0 ), 0.5 },
          { vec3( -1, 0, 0 ), 0.5 },
          { vec3( 0, 1, 0 ), 0.5 },
          { vec3( 0, -1, 0 ), 0.5 } };
      for( uint32 i = 0; i < walls; ++i ) {
        const fp64 t       = 6.283185307179586 * ( i + rng.drand( -0.2, 0.2 ) ) / walls;
        const vec3 n       = norm( vec3( cos( t ), sin( t ), -1 ) );
        bowl_planes[5 + i] = { n, dot( n, vec3( 0, 0, 1 ) + vec3( n.x, n.y, 0 ) * 0.55 ) };
      }
      hull_plane planes[bowl + stones][bowl + stones];
      hull_cell  cells[bowl + stones];
      // what stays: outside plane i, inside the ones before it
      for( uint32 i = 0; i < bowl; ++i ) {
        planes[i][0] = { -bowl_planes[i].normal, -bowl_planes[i].offset };
        for( uint32 k = 0; k < i; ++k ) {
          planes[i][k + 1] = bowl_planes[k];
        }
        cells[i] = { planes[i], i + 1 };
      }
      // the rubble: inside all of them, and nearest to its own point
      vec3 at[stones];
      for( uint32 i = 0; i < stones; ++i ) {
        at[i] = vec3( rng.drand( -0.35, 0.35 ), rng.drand( -0.35, 0.35 ), rng.drand( 0.7, 1 ) );
      }
      for( uint32 i = 0; i < stones; ++i ) {
        hull_plane *p = planes[bowl + i];
        uint32      n = 0;
        for( uint32 k = 0; k < bowl; ++k ) {
          p[n++] = bowl_planes[k];
        }
        for( uint32 j = 0; j < stones; ++j ) {
          if( j != i ) {
            const vec3 to = norm( at[j] - at[i] );
            p[n++]        = { to, dot( to, ( at[i] + at[j] ) * 0.5 ) };
          }
        }
        cells[bowl + i] = { p, n };
      }
      const col::slice<hull_piece> r    = clip_hull_cells( *cube, cells, bowl + stones, a, work );
      fp64                         rest = 0, rubble = 0;
      bool                         whole = true;
      for( uint32 i = 0; i < r.count; ++i ) {
        if( r[i].hull.hull != nullptr ) {
          whole = whole && sound( *r[i].hull.hull, a );
          ( i < bowl ? rest : rubble ) += r[i].hull.hull->volume;
        }
      }
      CHECK( whole );
      CHECK( fabs( rest + rubble - cube->volume ) < 1e-5 );
      CHECK( rubble > 0.05 );
      CHECK( rubble < 0.3 ); // the box round the crater
      REQUIRE( r[0].hull.hull != nullptr );
      CHECK( fabs( r[0].hull.hull->volume - 6.8 ) < 1e-9 ); // all below the floor, in one piece
    }

    TEST_CASE( "hull_cut: a face stored in several keeps one source" ) {
      mem::growing_arena a( 1 << 20, 1 << 20, 1 << 28 ), work( 1 << 20, 1 << 20, 1 << 28 );
      const hull_data   *prism = a_prism( 20, a );
      REQUIRE( prism->piece_first == 22 );
      hull_cut_options options;
      options.face_sources    = true;
      const hull_plane  plane = { vec3( 0, 0, 1 ), 0.1 };
      const hull_halves r     = split_hull( *prism, plane, a, work, options );
      REQUIRE( r.cut );
      const hull_data &h = *r.below.hull.hull;
      REQUIRE( h.piece_first == 22 );
      uint32 made = 0, caps = 0;
      for( uint32 f = 0; f < h.face_count; ++f ) {
        made += r.below.face_source[f] == prism->face_count ? 1 : 0;
        caps += h.normals[f].z == 1 ? 1 : 0;
      }
      CHECK( made == caps );
      CHECK( made > 1 );
      CHECK( sources_fit( r.below, *prism, &plane, 1, a ) );
    }
  } // namespace hull_cut_test
} // namespace styx
