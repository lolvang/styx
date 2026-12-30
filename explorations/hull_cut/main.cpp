// Cutting a convex hull by planes, inside a frame: straight on its faces (hull_cut.h) against
// building each piece again from its points with make_hull_data. Checks the pieces, then times one
// plane and a hull broken into many cells.
//
//   check    pieces of planes in awkward places, for several widths of "on the plane"
//   storm    pieces cut again and again
//   time     one plane, and breaking into cells
//   shapes   the same for shapes of other kinds, through shape_cut.h

#include <cmath>
#include <cstdio>
#include <cstring>

#include "../../src/styx.h"
#include "../compiler.h"

using namespace styx;
using namespace styx::geometric;
namespace gh = styx::geometric::helpers;

namespace {
  // A piece built from its points instead.
  hull_data_placed rebuild(
    const gh::cut_faces &c, mem::arena_ref out, mem::arena_ref scratch, fp64 tolerance
  ) {
    return make_hull_data( c.points, c.point_count, out, scratch, hull_interior_none, tolerance );
  }

  vec3 in_ball( xor_shift::Rng32 &rng ) {
    for( ;; ) {
      const vec3 p( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
      if( dot( p, p ) <= 1 && dot( p, p ) > 1e-6 ) {
        return p;
      }
    }
  }

  constexpr int kinds             = 6;
  const char   *kind_names[kinds] = { "box",     "prism 16", "ball 24",
                                      "ball 64", "ball 200", "rock 40" };

  hull_data_placed make_kind(
    int kind, xor_shift::Rng32 &rng, mem::arena_ref out, mem::arena_ref s
  ) {
    vec3   p[256];
    uint32 n = 0;
    if( kind == 0 ) {
      for( int i = 0; i < 8; ++i ) {
        p[n++] = vec3( i & 1 ? 1 : -1, i & 2 ? 0.7 : -0.7, i & 4 ? 0.5 : -0.5 );
      }
    } else if( kind == 1 ) {
      for( int i = 0; i < 16; ++i ) {
        const fp64 a = 6.283185307179586 * i / 16;
        p[n++]       = vec3( std::cos( a ), std::sin( a ), 0.6 );
        p[n++]       = vec3( std::cos( a ), std::sin( a ), -0.6 );
      }
    } else if( kind == 5 ) {
      for( ; n < 40; ++n ) {
        p[n] = in_ball( rng );
      }
    } else {
      const uint32 want = kind == 2 ? 24 : kind == 3 ? 64 : 200;
      for( ; n < want; ++n ) {
        p[n] = norm( in_ball( rng ) );
      }
    }
    return make_hull_data( p, n, out, s );
  }

  struct plane {
    vec3 n;
    fp64 d;
  };

  vec3 corner( const hull_data &h, uint32 v ) { return vec3( h.x[v], h.y[v], h.z[v] ); }

  constexpr int places = 5;
  const char   *place_names[places] =
    { "anywhere", "through a corner", "along an edge", "just inside a face", "nearly a face" };

  plane make_plane( int place, const hull_data &h, xor_shift::Rng32 &rng ) {
    vec3         n = norm( in_ball( rng ) );
    const uint32 v = uint32( rng.drand() * h.vertex_count );
    const uint32 f = uint32( rng.drand() * h.face_count );
    switch( place ) {
      case 0: {
        return { n, dot( n, in_ball( rng ) * 0.4 ) };
      } break;
      case 1: {
        return { n, dot( n, corner( h, v ) ) };
      } break;
      case 2: {
        const uint32 w = h.vertex_neighbours[h.vertex_first[v]];
        n              = norm( cross( corner( h, w ) - corner( h, v ), n ) );
        return { n, dot( n, corner( h, v ) ) };
      } break;
      case 3: {
        n = h.normals[f];
        return { n, dot( n, corner( h, h.face_edges[2 * f] ) ) - pow( 10, rng.drand( -12, -1 ) ) };
      } break;
    }
    // turned a little from a face, through one of its corners
    n = norm( h.normals[f] + n * pow( 10, rng.drand( -12, -1 ) ) );
    return { n, dot( n, corner( h, h.face_edges[2 * f] ) ) };
  }

  struct verdict {
    bool closed; // every edge in two faces, once each way, and Euler's count
    fp64 bulge;  // the furthest a corner stands outside a face's middle plane
    fp64 climb;  // the furthest the climb stops short of the furthest corner
    fp64 edge;   // the shortest edge between whole faces
  };

  verdict judge( const hull_data &h, const gh::cut_faces &whole, mem::arena_ref s ) {
    verdict       r     = { true, 0, 0, DBL_MAX };
    const uint32 *f     = whole.first;
    const uint32  slots = h.vertex_first[h.vertex_count];
    r.closed            = h.vertex_count + h.face_count == slots / 2 + 2;
    uint32 *ids         = s.push_array<uint32>( h.vertex_count );
    uint32  walks       = 0;
    for( uint32 i = 0; i < h.face_count; ++i ) {
      walks += geometric::helpers::hull_face( h, i, ids );
    }
    r.closed = r.closed && walks == slots;
    for( uint32 i = 0; i < whole.face_count; ++i ) {
      fp64 mid = 0, top = -DBL_MAX;
      for( uint32 k = f[i]; k < f[i + 1]; ++k ) {
        const vec3 a = whole.points[whole.corners[k]];
        const vec3 b = whole.points[whole.corners[k + 1 < f[i + 1] ? k + 1 : f[i]]];
        const fp64 l = len( b - a );
        r.edge       = l < r.edge ? l : r.edge;
        mid += dot( whole.normals[i], a ) / ( f[i + 1] - f[i] );
      }
      for( uint32 v = 0; v < whole.point_count; ++v ) {
        const fp64 t = dot( whole.normals[i], whole.points[v] );
        top          = t > top ? t : top;
      }
      r.bulge = top - mid > r.bulge ? top - mid : r.bulge;
    }
    xor_shift::Rng32 rng( 5 );
    for( int i = 0; i < 64; ++i ) {
      const vec3   d    = norm( in_ball( rng ) );
      const uint32 at   = geometric::helpers::hull_climb( h, 0, d );
      const uint32 best = geometric::helpers::hull_scan( h, d );
      const fp64   gap  = dot( corner( h, best ) - corner( h, at ), d );
      r.climb           = gap > r.climb ? gap : r.climb;
    }
    return r;
  }

  void check( mem::arena_ref out, mem::arena_ref s ) {
    const fp64 widths[4] = { 1e-12, 1e-9, 1e-6, 1e-3 };
    std::printf(
      "%-20s %6s | %7s %6s %6s | %8s %8s %8s %8s %8s | %8s %8s\n", "plane", "on", "pieces", "one",
      "open", "volume", "bulge", "climb", "edge", "apart", "re.vol", "re.bulge"
    );
    for( int place = 0; place < places; ++place ) {
      for( int w = 0; w < 4; ++w ) {
        xor_shift::Rng32 rng( 17 );
        uint32           pieces = 0, whole = 0, open = 0;
        fp64 lost = 0, bulge = 0, climb = 0, edge = DBL_MAX, apart = 0, relost = 0, rebulge = 0;
        for( int t = 0; t < 3000; ++t ) {
          const usize            mo = out.pos(), ms = s.pos();
          const hull_data_placed h      = make_kind( t % kinds, rng, out, s );
          const plane            p      = make_plane( place, *h.hull, rng );
          const gh::cut_faces    o      = gh::hull_open( *h.hull, s );
          fp64                   volume = 0, again = 0;
          uint32                 got = 0;
          hull_data_placed       placed[2];
          for( int side = 0; side < 2; ++side ) {
            const vec3          n = side == 0 ? p.n : -p.n;
            const fp64          d = side == 0 ? p.d : -p.d;
            const gh::cut_faces c =
              gh::hull_cut_faces( o, { n, d }, widths[w], h.hull->face_count, s );
            if( c.face_count == 0 ) {
              continue;
            }
            ++got;
            placed[got - 1]    = gh::hull_close( c, false, out, s ).hull;
            const hull_data *x = placed[got - 1].hull;
            const verdict    v = judge( *x, gh::hull_open( *x, s ), s );
            ++pieces;
            open += v.closed ? 0 : 1;
            volume += x->volume;
            bulge              = v.bulge > bulge ? v.bulge : bulge;
            climb              = v.climb > climb ? v.climb : climb;
            edge               = v.edge < edge ? v.edge : edge;
            const hull_data *y = rebuild( c, out, s, hull_default_tolerance ).hull;
            again += y->volume;
            if( y->dimension == 3 ) {
              const verdict u = judge( *y, gh::hull_open( *y, s ), s );
              rebulge         = u.bulge > rebulge ? u.bulge : rebulge;
            }
          }
          whole += got == 1 ? 1 : 0;
          if( got == 2 ) {
            // the two pieces where they came from should touch
            const contact_res touch = gjk_epa_contact(
              make_hull( placed[0].centroid, quat::identity(), placed[0].hull ),
              make_hull( placed[1].centroid, quat::identity(), placed[1].hull ), s, 0
            );
            apart = fabs( touch.distance ) > apart ? fabs( touch.distance ) : apart;
          }
          const fp64 full = h.hull->volume;
          if( got > 0 ) {
            lost   = fabs( volume / full - 1 ) > lost ? fabs( volume / full - 1 ) : lost;
            relost = fabs( again / full - 1 ) > relost ? fabs( again / full - 1 ) : relost;
          }
          out.pop( out.pos() - mo );
          s.pop( s.pos() - ms );
        }
        std::printf(
          "%-20s %6.0e | %7u %6u %6u | %8.1e %8.1e %8.1e %8.1e %8.1e | %8.1e %8.1e\n",
          place_names[place], widths[w], pieces, whole, open, lost, bulge, climb, edge, apart,
          relost, rebulge
        );
      }
    }
  }

  // One hull cut, a piece of it cut, and so on: errors would pile up here.
  void storm( mem::arena_ref out, mem::arena_ref s ) {
    const fp64 widths[4] = { 1e-12, 1e-9, 1e-6, 1e-3 };
    std::printf(
      "\n%6s | %8s %6s %6s | %8s %8s %8s | %6s\n", "on", "cuts", "none", "open", "bulge", "climb",
      "volume", "most v"
    );
    for( int w = 0; w < 4; ++w ) {
      xor_shift::Rng32 rng( 23 );
      uint32           cuts = 0, failed = 0, open = 0, most = 0;
      fp64             bulge = 0, climb = 0, lost = 0;
      for( int t = 0; t < 600; ++t ) {
        const usize      mo = out.pos(), ms = s.pos();
        const hull_data *h = make_kind( t % kinds, rng, out, s ).hull;
        for( int depth = 0; depth < 40; ++depth ) {
          // through a point near the middle, the piece about half
          const fp64          size = cbrt( h->volume );
          const vec3          n    = norm( in_ball( rng ) );
          const fp64          d    = dot( n, in_ball( rng ) * ( 0.1 * size ) );
          const fp64          on   = widths[w] * size;
          const gh::cut_faces o    = gh::hull_open( *h, s );
          const gh::cut_faces a    = gh::hull_cut_faces( o, { n, d }, on, 0, s );
          const gh::cut_faces b    = gh::hull_cut_faces( o, { -n, -d }, on, 0, s );
          ++cuts;
          if( a.face_count == 0 || b.face_count == 0 ) {
            ++failed;
            break;
          }
          const hull_data *x = gh::hull_close( a, false, out, s ).hull.hull;
          const hull_data *y = gh::hull_close( b, false, out, s ).hull.hull;
          const verdict    v = judge( *x, gh::hull_open( *x, s ), s );
          const fp64       e = fabs( ( x->volume + y->volume ) / h->volume - 1 );
          open += v.closed ? 0 : 1;
          const fp64 left = cbrt( x->volume );
          bulge           = v.bulge / left > bulge ? v.bulge / left : bulge;
          climb           = v.climb / left > climb ? v.climb / left : climb;
          lost            = e > lost ? e : lost;
          most            = x->vertex_count > most ? x->vertex_count : most;
          h               = x;
        }
        out.pop( out.pos() - mo );
        s.pop( s.pos() - ms );
      }
      std::printf(
        "%6.0e | %8u %6u %6u | %8.1e %8.1e %8.1e | %6u\n", widths[w], cuts, failed, open, bulge,
        climb, lost, most
      );
    }
  }

  fp64 now() { return fp64( os::ticks() ) * os::tick_seconds(); }

  // The best of several runs over `sets` hulls, in ns per hull.
  template <class F>
  fp64 best_of( int runs, int sets, mem::arena_ref out, mem::arena_ref s, F work ) {
    fp64 best = DBL_MAX;
    for( int r = 0; r < runs; ++r ) {
      const fp64 t0 = now();
      for( int i = 0; i < sets; ++i ) {
        const usize mo = out.pos(), ms = s.pos();
        work( i );
        out.pop( out.pos() - mo );
        s.pop( s.pos() - ms );
      }
      const fp64 t = now() - t0;
      best         = t < best ? t : best;
    }
    return 1e9 * best / sets;
  }

  // Many hulls: over a few dozen the branch predictor learns them by heart.
  constexpr int sets = 1024;

  void time_one( mem::arena_ref out, mem::arena_ref s ) {
    std::printf(
      "\none plane, both pieces, ns\n%-9s %4s %6s | %6s %6s %6s | %7s %7s %6s\n", "hull", "v",
      "v out", "open", "+cut", "+close", "direct", "rebuild", "ratio"
    );
    for( int kind = 0; kind < kinds; ++kind ) {
      xor_shift::Rng32        rng( 31 );
      static hull_data_placed h[sets];
      static plane            p[sets];
      fp64                    v = 0, vo = 0;
      const usize             mo = out.pos();
      for( int i = 0; i < sets; ++i ) {
        h[i] = make_kind( kind, rng, out, s );
        p[i] = make_plane( 0, *h[i].hull, rng );
        v += h[i].hull->vertex_count;
      }
      uint32 sink  = 0;
      auto   stage = [&]( int i, int how ) {
        const gh::cut_faces o = gh::hull_open( *h[i].hull, s );
        sink += o.face_count;
        if( how == 0 ) {
          return;
        }
        for( int side = 0; side < 2; ++side ) {
          const vec3          n = side == 0 ? p[i].n : -p[i].n;
          const fp64          d = side == 0 ? p[i].d : -p[i].d;
          const gh::cut_faces c = gh::hull_cut_faces( o, { n, d }, 1e-9, 0, s );
          sink += c.face_count;
          if( how == 2 ) {
            sink += gh::hull_close( c, false, out, s ).hull.hull->vertex_count;
          } else if( how == 3 ) {
            sink += rebuild( c, out, s, hull_default_tolerance ).hull->vertex_count;
          }
        }
      };
      fp64 t[4];
      for( int how = 0; how < 4; ++how ) {
        t[how] = best_of( 8, sets, out, s, [&]( int i ) { stage( i, how ); } );
      }
      for( int i = 0; i < sets; ++i ) {
        const gh::cut_faces c =
          gh::hull_cut_faces( gh::hull_open( *h[i].hull, s ), { p[i].n, p[i].d }, 1e-9, 0, s );
        vo += gh::hull_close( c, false, out, s ).hull.hull->vertex_count;
      }
      std::printf(
        "%-9s %4.0f %6.0f | %6.0f %6.0f %6.0f | %7.0f %7.0f %6.2f\n", kind_names[kind], v / sets,
        vo / sets, t[0], t[1] - t[0], t[2] - t[1], t[2], t[3], t[3] / t[2]
      );
      keep_value( sink );
      out.pop( out.pos() - mo );
    }
  }

  // Broken into the cells round `cells` points: each cell is the hull cut by the planes halfway
  // to the other points. `near_first`: the nearest first, stopping when the next plane is too far
  // off to reach what is left of the cell.
  void time_cells( mem::arena_ref out, mem::arena_ref s ) {
    std::printf(
      "\ninto cells, us for the whole hull\n%-9s %5s | %6s %6s %6s | %7s %7s | %8s\n", "hull",
      "cells", "cuts/c", "all", "sorted", "+close", "rebuild", "volume"
    );
    const int counts[3] = { 4, 10, 30 };
    for( int kind = 0; kind < kinds; ++kind ) {
      for( int c = 0; c < 3; ++c ) {
        const int        cells = counts[c], some = 64;
        xor_shift::Rng32 rng( 37 );
        hull_data_placed h[some];
        static vec3      at[some][100];
        const usize      mo = out.pos();
        for( int i = 0; i < some; ++i ) {
          h[i] = make_kind( kind, rng, out, s );
          for( int k = 0; k < cells; ++k ) {
            at[i][k] = in_ball( rng ) * 0.5;
          }
        }
        uint32 cuts = 0;
        fp64   lost = 0;
        auto   work = [&]( int i, int how ) {
          const gh::cut_faces o      = gh::hull_open( *h[i].hull, s );
          fp64                volume = 0;
          for( int k = 0; k < cells; ++k ) {
            const usize   ms = s.pos();
            gh::cut_faces f  = o;
            uint32        order[100];
            fp64          key[100];
            int           n = 0;
            for( int j = 0; j < cells; ++j ) {
              if( j != k ) {
                const vec3 to = at[i][j] - at[i][k];
                int        q  = n++;
                const fp64 d2 = dot( to, to );
                while( how != 0 && q > 0 && key[q - 1] > d2 ) {
                  key[q]   = key[q - 1];
                  order[q] = order[q - 1];
                  --q;
                }
                key[q]   = d2;
                order[q] = uint32( j );
              }
            }
            fp64 reach = DBL_MAX;
            for( int q = 0; q < n && f.face_count != 0; ++q ) {
              // the plane is half the points' distance away
              if( how != 0 && key[q] > 4 * reach ) {
                break;
              }
              const vec3   to   = at[i][order[q]] - at[i][k];
              const vec3   m    = to / sqrt( key[q] );
              const uint32 were = f.point_count;
              const vec3  *old  = f.points;
              f                 = gh::hull_cut_faces(
                f, { m, dot( m, ( at[i][order[q]] + at[i][k] ) * 0.5 ) }, 1e-9, order[q], s
              );
              if( how != 0 && ( f.points != old || f.point_count != were ) ) {
                ++cuts;
                reach = 0;
                for( uint32 v = 0; v < f.point_count; ++v ) {
                  const vec3 e = f.points[v] - at[i][k];
                  reach        = dot( e, e ) > reach ? dot( e, e ) : reach;
                }
              }
            }
            if( f.face_count != 0 && how >= 2 ) {
              const hull_data_placed x = how == 2 ? gh::hull_close( f, false, out, s ).hull :
                                                    rebuild( f, out, s, hull_default_tolerance );
              volume += x.hull->volume;
            }
            s.pop( s.pos() - ms );
          }
          if( how == 2 ) {
            const fp64 e = fabs( volume / h[i].hull->volume - 1 );
            lost         = e > lost ? e : lost;
          }
        };
        fp64 t[4];
        for( int how = 0; how < 4; ++how ) {
          t[how] = best_of( 3, some, out, s, [&]( int i ) { work( i, how ); } ) / 1000;
        }
        std::printf(
          "%-9s %5d | %6.1f %6.1f %6.1f | %7.1f %7.1f | %8.1e\n", kind_names[kind], cells,
          fp64( cuts ) / ( 3 * 3 * some * cells ), t[0], t[1], t[2], t[3], lost
        );
        out.pop( out.pos() - mo );
      }
    }
  }

  // The same for shapes of other kinds (shape_cut.h): one plane, and ten cells, in us.
  void time_shapes( mem::arena_ref out, mem::arena_ref s ) {
    constexpr int some = 256, cells = 10, count = 9;
    const char   *names[count] = { "box straight", "box",     "box rounded", "cylinder", "cone",
                                   "sphere",       "capsule", "ellipsoid",   "hull 40" };
    std::printf(
      "\nshapes, us\n%-13s | %8s %8s | %8s %8s | %8s\n", "shape", "corners", "a piece", "one plane",
      "10 cells", "volume"
    );
    for( int kind = 0; kind < count; ++kind ) {
      xor_shift::Rng32  rng( 41 );
      static shape      shapes[some];
      static hull_plane planes[some];
      static hull_plane walls[some][cells][cells - 1];
      static hull_cell  lists[some][cells];
      const usize       mo = out.pos();
      for( int i = 0; i < some; ++i ) {
        const vec3 p = in_ball( rng ) * 10;
        const quat q =
          norm( quat( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), 0.5 ) );
        vec3 n = norm( in_ball( rng ) );
        switch( kind ) {
          case 0: {
            n         = rotate( vec3( 0, 1, 0 ), q );
            shapes[i] = make_box( p, q, vec3( 1, 0.7, 0.5 ) );
          } break;
          case 1: {
            shapes[i] = make_box( p, q, vec3( 1, 0.7, 0.5 ) );
          } break;
          case 2: {
            shapes[i] = make_box( p, q, vec3( 1, 0.7, 0.5 ), 0.02 );
          } break;
          case 3: {
            shapes[i] = make_cylinder( p, q, 0.8, 0.6 );
          } break;
          case 4: {
            shapes[i] = make_frustum( p, q, 1.6, 0.8, 0 );
          } break;
          case 5: {
            shapes[i] = make_sphere( p, 0.9 );
          } break;
          case 6: {
            shapes[i] = make_segment( p, q, 0.6, 0.5 );
          } break;
          case 7: {
            shapes[i] = make_ellipsoid( p, q, vec3( 1, 0.7, 0.5 ) );
          } break;
          default: {
            shapes[i] = make_hull( p, q, make_kind( 5, rng, out, s ).hull );
          } break;
        }
        planes[i] = { n, dot( n, shapes[i].position + in_ball( rng ) * 0.2 ) };
        vec3 at[cells];
        for( int k = 0; k < cells; ++k ) {
          at[k] = shapes[i].position + in_ball( rng ) * 0.5;
        }
        for( int k = 0; k < cells; ++k ) {
          int w = 0;
          for( int j = 0; j < cells; ++j ) {
            if( j != k ) {
              const vec3 to  = norm( at[j] - at[k] );
              walls[i][k][w] = { to, dot( to, ( at[j] + at[k] ) * 0.5 ) };
              for( int b = w++; b > 0; --b ) { // the nearest first
                const hull_plane u = walls[i][k][b], v = walls[i][k][b - 1];
                if( u.offset - dot( u.normal, at[k] ) < v.offset - dot( v.normal, at[k] ) ) {
                  walls[i][k][b]     = v;
                  walls[i][k][b - 1] = u;
                }
              }
            }
          }
          lists[i][k] = { walls[i][k], cells - 1 };
        }
      }
      fp64 corners = 0, piece = 0, volume = 0;
      for( int i = 0; i < some; ++i ) {
        const shape        h = make_hull_of( shapes[i], out, s );
        const shape_halves r = split_shape( shapes[i], planes[i], out, s );
        corners += h.core.params.hull.data->vertex_count;
        piece += r.cut && r.below.placed.core.type == shape_hull ?
                   r.below.placed.core.params.hull.data->vertex_count :
                   0;
        const col::slice<shape_piece> all = clip_shape_cells( shapes[i], lists[i], cells, out, s );
        fp64                          sum = 0;
        for( usize k = 0; k < all.count; ++k ) {
          sum += all[k].left ? shape_volume( all[k].placed ) : 0;
        }
        volume += sum / shape_volume( shapes[i] ) / some;
      }
      uint32     sink = 0;
      const fp64 one  = best_of( 12, some, out, s, [&]( int i ) {
        sink += split_shape( shapes[i], planes[i], out, s ).cut ? 1 : 0;
      } );
      const fp64 ten  = best_of( 6, some, out, s, [&]( int i ) {
        sink += uint32( clip_shape_cells( shapes[i], lists[i], cells, out, s ).count );
      } );
      keep_value( sink );
      std::printf(
        "%-13s | %8.0f %8.0f | %8.2f %8.1f | %8.3f\n", names[kind], corners / some, piece / some,
        one / 1000, ten / 1000, volume
      );
      out.pop( out.pos() - mo );
    }
    // what the most corners of a sphere and a capsule buy
    std::printf(
      "\n%-9s %5s | %8s %8s %8s | %8s\n", "shape", "most", "corners", "error", "volume", "one plane"
    );
    for( int kind = 0; kind < 3; ++kind ) {
      const uint32 limits[5] = { 32, 64, 128, 256, 0 };
      for( int l = 0; l < 5; ++l ) {
        shape_cut_options options;
        options.max_corners = limits[l];
        xor_shift::Rng32 rng( 43 );
        const vec3       o( 0, 0, 0 );
        const quat       q     = quat::identity();
        const shape      a     = kind == 0 ? make_sphere( o, 1 ) :
                                 kind == 1 ? make_segment( o, q, 1, 1 ) :
                                             make_cylinder( o, q, 1, 1 );
        const usize      mo    = out.pos();
        const shape      h     = make_hull_of( a, out, s, options );
        fp64             error = 0;
        hull_plane       planes[256];
        for( int i = 0; i < 20000; ++i ) {
          const vec3 d    = norm( in_ball( rng ) );
          const fp64 e    = dot( support( a, d ) - support( h, d ), d );
          error           = e > error ? e : error;
          planes[i % 256] = { d, dot( d, in_ball( rng ) * 0.2 ) };
        }
        uint32     sink = 0;
        const fp64 one  = best_of( 12, 256, out, s, [&]( int i ) {
          sink += split_shape( a, planes[i], out, s, options ).cut ? 1 : 0;
        } );
        keep_value( sink );
        std::printf(
          "%-9s %5u | %8u %8.3f %8.3f | %8.2f\n",
          kind == 0 ? "sphere" :
          kind == 1 ? "capsule" :
                      "cylinder",
          limits[l], h.core.params.hull.data->vertex_count, error,
          shape_volume( h ) / shape_volume( a ), one / 1000
        );
        out.pop( out.pos() - mo );
      }
    }
  }
} // namespace

int main( int argc, char **argv ) {
  bool all = true;
  for( int i = 1; i < argc; ++i ) {
    all = all && std::strcmp( argv[i], "check" ) != 0 && std::strcmp( argv[i], "storm" ) != 0 &&
          std::strcmp( argv[i], "time" ) != 0 && std::strcmp( argv[i], "shapes" ) != 0;
  }
  auto asked = [&]( const char *name ) {
    for( int i = 1; i < argc; ++i ) {
      if( std::strcmp( argv[i], name ) == 0 ) {
        return true;
      }
    }
    return all;
  };
  mem::growing_arena out( 1 << 24, 1 << 24, usize( 1 ) << 32 );
  mem::growing_arena scratch( 1 << 24, 1 << 24, usize( 1 ) << 32 );
  if( asked( "check" ) ) {
    check( out, scratch );
  }
  if( asked( "storm" ) ) {
    storm( out, scratch );
  }
  if( asked( "time" ) ) {
    time_one( out, scratch );
    time_cells( out, scratch );
  }
  if( asked( "shapes" ) ) {
    time_shapes( out, scratch );
  }
  return 0;
}
