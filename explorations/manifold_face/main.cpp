// How much it matters which hull face the contact manifold clips against: the library's face
// (the one whose normal is closest to the contact normal, found by scanning every normal)
// against the face round the support vertex for that normal (found from the lean hull's
// neighbours, which keep each vertex's faces in turn), alone (C) and followed by a climb over
// neighbouring faces while one is closer (C+). C and C+ need no normals scan; on hulls with
// many nearly coplanar faces they often pick another face (explorations/hull_faces).
//
// The manifold here is a copy of geometric::manifold() with only the hull face's choice made a
// parameter. Two scenes:
//
//   resting  a hull rests on a ground box with one of its faces turned down, tilted by 0 to 8
//            degrees, 1 mm into the ground (margin 1 cm). The true contact is the hull's
//            vertices within the margin of its lowest: their area seen from above and whether
//            the centre of mass lies over them (the hull would stand). Each manifold is judged
//            by its points' area against that, and by whether it holds the hull up too.
//   pairs    two random hulls in random poses, 2 mm into each other: each choice's manifold
//            against the library's (points, area on the contact plane).
//
// All storage is arenas. Run with "small" for a quick smoke run.
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "../../src/styx.h"

using namespace styx;
using namespace styx::geometric;

namespace {
  namespace gh = styx::geometric::helpers;

  // The face choices; the last two also cut the incident face at the margin, as the library
  // now does.
  enum face_mode {
    face_scan     = 0,
    face_round    = 1,
    face_climb    = 2,
    face_scan_cut = 3,
    face_patch    = 4
  };
  const int   mode_count = 5;
  const char *mode_names[] =
    { "scan (before)", "round (C)", "climb (C+)", "scan + cut", "merged + cut (lib)" };

  quat turn( const vec3 &axis, fp64 angle ) {
    return quat( axis / len( axis ) * std::sin( angle / 2 ), std::cos( angle / 2 ) );
  }

  vec3 in_ball( xor_shift::Rng32 &rng ) {
    for( ;; ) {
      const vec3 p( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
      if( dot( p, p ) <= 1 && dot( p, p ) > 1e-6 ) {
        return p;
      }
    }
  }

  vec3 random_unit( xor_shift::Rng32 &rng ) { return norm( in_ball( rng ) ); }

  quat random_rotation( xor_shift::Rng32 &rng ) {
    return norm(
      quat( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) )
    );
  }

  // ---- The face choice ----

  inline vec3 hp( const hull_data &h, uint32 v ) { return vec3( h.x[v], h.y[v], h.z[v] ); }

  inline fp64 cos_key( const vec3 &n, const vec3 &d ) {
    const fp64 a = dot( n, d );
    return a * std::fabs( a ) / dot( n, n );
  }

  // The face left of the edge u -> w, walked along the lean hull's neighbours into ids.
  uint32 walk_face( const hull_data &h, uint32 u, uint32 w, uint32 *ids ) {
    const uint32 start = u;
    uint32       count = 0;
    ids[count++]       = u;
    while( w != start && count < h.vertex_count ) {
      ids[count++]      = w;
      const uint32 next = gh::hull_after( h, w, u );
      u                 = w;
      w                 = next;
    }
    return count;
  }

  // The face of h (local space) closest to l by the mode, as its corners' vertices and its
  // normal (length 1). Returns the corner count.
  uint32 pick_face( const hull_data &h, const vec3 &l, face_mode mode, uint32 *ids, vec3 &normal ) {
    if( mode == face_scan || mode == face_scan_cut ) {
      uint32 best = 0;
      fp64   most = -2;
      for( uint32 k = 0; k < h.face_count; ++k ) {
        const fp64 a = dot( h.normals[k], l );
        if( a > most ) {
          most = a;
          best = k;
        }
      }
      normal = h.normals[best];
      return gh::hull_face( h, best, ids );
    }
    // The faces round the support vertex v: between neighbours a and c (c after a) lies the
    // face with corners a, v, c.
    const uint32 v = gh::hull_support_from( h, l, gh::hull_no_warm ).vertex;
    const uint32 b = h.vertex_first[v], e = h.vertex_first[v + 1];
    const vec3   pv   = hp( h, v );
    uint32       out  = h.vertex_neighbours[b];
    fp64         best = -2;
    vec3         bn( 0, 0, 0 );
    for( uint32 k = b; k < e; ++k ) {
      const uint32 a = h.vertex_neighbours[k];
      const uint32 c = h.vertex_neighbours[k + 1 < e ? k + 1 : b];
      const vec3   n = cross( pv - hp( h, a ), hp( h, c ) - pv );
      const fp64   x = cos_key( n, l );
      if( x > best ) {
        best = x;
        out  = c;
        bn   = n;
      }
    }
    // Walk it from the edge v -> out.
    uint32 count = walk_face( h, v, out, ids );
    if( mode == face_climb ) {
      for( int guard = 0; guard < 64; ++guard ) {
        bool   moved = false;
        uint32 mu = 0, mv = 0;
        for( uint32 i = 0; i < count; ++i ) {
          // The face across the edge p -> q holds q -> p, with corner q, p, r.
          const uint32 p = ids[i], q = ids[i + 1 < count ? i + 1 : 0];
          const uint32 r = gh::hull_after( h, p, q );
          const vec3   n = cross( hp( h, p ) - hp( h, q ), hp( h, r ) - hp( h, p ) );
          const fp64   x = cos_key( n, l );
          if( x > best ) {
            best  = x;
            bn    = n;
            mu    = q;
            mv    = p;
            moved = true;
          }
        }
        if( !moved ) {
          break;
        }
        count = walk_face( h, mu, mv, ids );
      }
    }
    normal = norm( bn );
    return count;
  }

  // helpers::feature with the hull face chosen by mode.
  gh::manifold_feature feature(
    const shape &s, const vec3 &d, mem::arena_ref scratch, face_mode mode
  ) {
    if( s.core.type != shape_hull || mode == face_patch ) {
      return gh::feature( s, d, scratch );
    }
    const vec3           l = rotate( d, conj( s.rotation ) );
    gh::manifold_feature f;
    vec3                 normal( 0, 0, 0 );
    const hull_data     &h   = *s.core.params.hull.data;
    uint32              *ids = scratch.push_array<uint32>( h.vertex_count );
    vec3                 fn;
    const uint32         count = gh::hull_has_faces( h ) ? pick_face( h, l, mode, ids, fn ) : 0;
    if( count >= 3 && ( h.dimension == 3 || dot( fn, l ) >= gh::feature_cos ) ) {
      f.count  = count;
      f.points = scratch.push_array<vec3>( count );
      for( uint32 k = 0; k < count; ++k ) {
        f.points[k] = hp( h, ids[k] );
      }
      normal = fn;
    } else {
      f.count     = 1;
      f.points    = scratch.push_array<vec3>( 1 );
      f.points[0] = gh::core_support( s.core, l );
    }
    for( uint32 k = 0; k < f.count; ++k ) {
      f.points[k] = s.position + rotate( f.points[k], s.rotation );
    }
    f.normal = rotate( normal, s.rotation );
    return f;
  }

  // geometric::manifold() (manifold.inl, 2026-12-14) with the face choice as a parameter.
  manifold_res manifold_by(
    const shape &a, const shape &b, mem::arena_ref scratch, fp64 margin, face_mode mode
  ) {
    manifold_res res;
    res.contact = contact( a, b, scratch, margin, vec3( 0, 0, 0 ) );
    res.normal  = res.contact.normal;
    res.count   = 0;
    if( res.contact.status == contact_separated ) {
      return res;
    }
    res.count              = 1;
    res.points[0].point_a  = res.contact.point_a;
    res.points[0].point_b  = res.contact.point_b;
    res.points[0].distance = res.contact.distance;

    const shape                ma    = gh::contact_shape( a, margin );
    const shape                mb    = gh::contact_shape( b, margin );
    const fp64                 ra    = ma.core.radius;
    const fp64                 rb    = mb.core.radius;
    const std::size_t          start = scratch.pos();
    vec3                       n     = res.contact.normal;
    const gh::manifold_feature fa    = feature( ma, -n, scratch, mode );
    const gh::manifold_feature fb    = feature( mb, n, scratch, mode );

    const fp64 align_a = std::fabs( dot( fa.normal, n ) );
    const fp64 align_b = std::fabs( dot( fb.normal, n ) );
    bool       ref_a;
    if(
      fa.count >= 3 &&
      ( fb.count < 3 || align_a + manifold_options().reference_hysteresis >= align_b )
    ) {
      ref_a = true;
    } else if( fb.count >= 3 ) {
      ref_a = false;
    } else if( fa.count == 2 && fb.count == 2 ) {
      ref_a = true;
    } else {
      scratch.pop( scratch.pos() - start );
      return res;
    }
    const gh::manifold_feature &ref = ref_a ? fa : fb;
    const gh::manifold_feature &inc = ref_a ? fb : fa;

    const uint32 room = inc.count + ref.count + 2;
    vec3        *buf0 = scratch.push_array<vec3>( room );
    vec3        *buf1 = scratch.push_array<vec3>( room );
    for( uint32 k = 0; k < inc.count; ++k ) {
      buf0[k] = inc.points[k];
    }
    uint32 count = inc.count;
    if( ref.count >= 3 ) {
      vec3 centre( 0, 0, 0 );
      for( uint32 k = 0; k < ref.count; ++k ) {
        centre += ref.points[k];
      }
      centre = centre / fp64( ref.count );
      for( uint32 k = 0; k < ref.count && count > 0; ++k ) {
        const vec3 &p = ref.points[k];
        const vec3 &q = ref.points[k + 1 == ref.count ? 0 : k + 1];
        vec3        m = cross( q - p, n );
        if( dot( m, m ) == 0 ) {
          continue;
        }
        if( dot( m, centre - p ) > 0 ) {
          m = -m;
        }
        count   = gh::clip( buf0, count, m, dot( m, p ), buf1 );
        vec3 *t = buf0;
        buf0    = buf1;
        buf1    = t;
      }
      // Then, face against face (the incident face within the hysteresis of the normal, about
      // 11.5 degrees), the part beyond the margin goes: cut at the margin rather than losing a
      // corner past it, so that a face resting on a larger one keeps the area of it in contact.
      // Edges and steep faces keep only their points within the margin.
      const fp64 nn = dot( ref.normal, n );
      const bool flat =
        inc.count >= 3 &&
        std::fabs( dot( inc.normal, n ) ) + manifold_options().reference_hysteresis >= 1;
      if( mode >= face_scan_cut && flat && std::fabs( nn ) >= 0.1 && count > 0 ) {
        const fp64 s     = ref_a ? 1 : -1;
        const fp64 reach = ( margin > 0 ? margin : 0 ) + ra + rb;
        const vec3 m     = ref.normal * ( -s / nn );
        count = gh::clip( buf0, count, m, reach - s * dot( ref.normal, ref.points[0] ) / nn, buf1 );
        vec3 *t = buf0;
        buf0    = buf1;
        buf1    = t;
      }
    } else {
      const vec3 e = ref.points[1] - ref.points[0];
      count        = gh::clip( buf0, count, -e, -dot( e, ref.points[0] ), buf1 );
      count        = gh::clip( buf1, count, e, dot( e, ref.points[1] ), buf0 );
    }

    manifold_point *pts     = scratch.push_array<manifold_point>( count > 0 ? count : 1 );
    uint32          kept    = 0;
    const fp64      size    = 1 + len( res.contact.point_a );
    const fp64      tol     = 1e-9 * size;
    const fp64      keep    = ( margin > 0 ? margin : 0 ) + tol;
    fp64            deepest = 1e300;
    for( uint32 k = 0; k < count; ++k ) {
      const vec3 q = buf0[k];
      vec3       other;
      if( ref.count >= 3 ) {
        const fp64 nn = dot( ref.normal, n );
        if( std::fabs( nn ) < 0.1 ) {
          continue;
        }
        other = q + n * ( dot( ref.normal, ref.points[0] - q ) / nn );
      } else {
        const vec3 e  = ref.points[1] - ref.points[0];
        const fp64 ee = dot( e, e );
        fp64       t  = ee > 0 ? dot( q - ref.points[0], e ) / ee : 0;
        t             = t < 0 ? 0 : ( t > 1 ? 1 : t );
        other         = ref.points[0] + e * t;
      }
      const vec3 pa_core  = ref_a ? other : q;
      const vec3 pb_core  = ref_a ? q : other;
      const vec3 g        = pa_core - pb_core;
      const fp64 d_core   = dot( g, n );
      const fp64 lateral  = len( g - n * d_core );
      const fp64 distance = d_core - ra - rb;
      if( distance > keep || lateral > keep ) {
        continue;
      }
      bool same = false;
      for( uint32 j = 0; j < kept; ++j ) {
        same = same || len( pts[j].point_b - ( pb_core + n * rb ) ) <= tol;
      }
      if( same ) {
        continue;
      }
      pts[kept].point_a  = pa_core - n * ra;
      pts[kept].point_b  = pb_core + n * rb;
      pts[kept].distance = distance;
      deepest            = distance < deepest ? distance : deepest;
      ++kept;
    }

    if( kept > 0 ) {
      res.normal = n;
      uint32 pick[4];
      uint32 picked = 0;
      if( kept <= 4 ) {
        for( uint32 k = 0; k < kept; ++k ) {
          pick[k] = k;
        }
        picked = kept;
      } else {
        picked = gh::reduce( pts, kept, n, pick );
      }
      uint32 out = 0;
      if( deepest > res.contact.distance + 1e-8 * size ) {
        out = 1;
        if( picked == 4 ) {
          uint32 shallow = 0;
          for( uint32 k = 1; k < 4; ++k ) {
            if( pts[pick[k]].distance > pts[pick[shallow]].distance ) {
              shallow = k;
            }
          }
          pick[shallow] = pick[3];
          picked        = 3;
        }
      }
      for( uint32 k = 0; k < picked; ++k ) {
        res.points[out++] = pts[pick[k]];
      }
      res.count = out;
    }
    scratch.pop( scratch.pos() - start );
    return res;
  }

  // ---- Polygons in a plane ----

  // The convex hull (counter-clockwise) of n points given as ( u, v ), into hu / hv; its count.
  uint32 hull2( const fp64 *u, const fp64 *v, uint32 n, fp64 *hu, fp64 *hv ) {
    if( n < 3 ) {
      for( uint32 i = 0; i < n; ++i ) {
        hu[i] = u[i];
        hv[i] = v[i];
      }
      return n;
    }
    uint32 idx[4096];
    for( uint32 i = 0; i < n; ++i ) {
      idx[i] = i;
    }
    for( uint32 i = 1; i < n; ++i ) {
      const uint32 t = idx[i];
      uint32       j = i;
      while( j > 0 &&
             ( u[idx[j - 1]] > u[t] || ( u[idx[j - 1]] == u[t] && v[idx[j - 1]] > v[t] ) ) ) {
        idx[j] = idx[j - 1];
        --j;
      }
      idx[j] = t;
    }
    uint32 k = 0;
    uint32 out[8200];
    for( int pass = 0; pass < 2; ++pass ) {
      const uint32 base = k;
      for( uint32 j = 0; j < n; ++j ) {
        const uint32 i = pass == 0 ? idx[j] : idx[n - 1 - j];
        while( k >= base + 2 ) {
          const uint32 p = out[k - 2], q = out[k - 1];
          if( ( u[q] - u[p] ) * ( v[i] - v[p] ) - ( v[q] - v[p] ) * ( u[i] - u[p] ) > 1e-15 ) {
            break;
          }
          --k;
        }
        out[k++] = i;
      }
      --k;
    }
    for( uint32 i = 0; i < k; ++i ) {
      hu[i] = u[out[i]];
      hv[i] = v[out[i]];
    }
    return k;
  }

  fp64 area2( const fp64 *u, const fp64 *v, uint32 n ) {
    fp64 a = 0;
    for( uint32 i = 0; i < n; ++i ) {
      const uint32 j = i + 1 < n ? i + 1 : 0;
      a += u[i] * v[j] - u[j] * v[i];
    }
    return a / 2;
  }

  // Whether ( x, y ) is inside the counter-clockwise polygon, by more than `in`.
  bool inside2( const fp64 *u, const fp64 *v, uint32 n, fp64 x, fp64 y, fp64 in ) {
    if( n < 3 ) {
      return false;
    }
    for( uint32 i = 0; i < n; ++i ) {
      const uint32 j  = i + 1 < n ? i + 1 : 0;
      const fp64   ex = u[j] - u[i], ey = v[j] - v[i];
      const fp64   c = ( ex * ( y - v[i] ) - ey * ( x - u[i] ) ) / std::sqrt( ex * ex + ey * ey );
      if( c < in ) {
        return false;
      }
    }
    return true;
  }

  // ---- Hulls ----

  const int   kind_count   = 6;
  const char *kind_names[] = { "sphere 64",  "sphere 256",  "ellipsoid 128",
                               "cube cloud", "scanned box", "prism 32" };

  uint32 make_points( int kind, xor_shift::Rng32 &rng, vec3 *out ) {
    uint32 n = 0;
    switch( kind ) {
      case 0:
      case 1: {
        const uint32 c = kind == 0 ? 64 : 256;
        for( ; n < c; ++n ) {
          out[n] = random_unit( rng );
        }
      } break;
      case 2: {
        for( ; n < 128; ++n ) {
          const vec3 p = random_unit( rng );
          out[n]       = vec3( p.x, 0.6 * p.y, 0.3 * p.z );
        }
      } break;
      case 3: {
        for( ; n < 300; ++n ) {
          out[n] = vec3( rng.drand( -1, 1 ), rng.drand( -1, 1 ), rng.drand( -1, 1 ) );
        }
      } break;
      case 4: {
        // A box (1 x 0.6 x 0.4 half extents) sampled on its faces with noise of 1e-4 across them,
        // as a scanned or remeshed box: its sides are many nearly coplanar slivers.
        for( int i = 0; i < 8; ++i ) {
          out[n++] = vec3( i & 1 ? 1 : -1, i & 2 ? 0.6 : -0.6, i & 4 ? 0.4 : -0.4 );
        }
        for( int i = 0; i < 400; ++i ) {
          vec3       p( rng.drand( -1, 1 ), rng.drand( -0.6, 0.6 ), rng.drand( -0.4, 0.4 ) );
          const int  ax = i % 3;
          const fp64 s  = ( i / 3 ) % 2 ? 1 : -1;
          const fp64 j  = rng.drand( -1e-4, 1e-4 );
          if( ax == 0 ) {
            p.x = s * 1 + j;
          } else if( ax == 1 ) {
            p.y = s * 0.6 + j;
          } else {
            p.z = s * 0.4 + j;
          }
          out[n++] = p;
        }
      } break;
      case 5: {
        for( uint32 j = 0; j < 32; ++j ) {
          const fp64 a = 6.283185307179586 * j / 32;
          out[n++]     = vec3( 0.8 * std::cos( a ), -0.5, 0.8 * std::sin( a ) );
          out[n++]     = vec3( 0.8 * std::cos( a ), 0.5, 0.8 * std::sin( a ) );
        }
      } break;
    }
    return n;
  }

  // The rotation that turns the local direction from onto to.
  quat rotation_onto( const vec3 &from, const vec3 &to ) {
    const vec3 a = cross( from, to );
    const fp64 c = dot( from, to );
    if( len( a ) < 1e-12 ) {
      if( c > 0 ) {
        return quat::identity();
      }
      const vec3 p = std::fabs( from.x ) < 0.6 ? vec3( 1, 0, 0 ) : vec3( 0, 1, 0 );
      return turn( cross( from, p ), 3.141592653589793 );
    }
    return turn( a, std::atan2( len( a ), c ) );
  }
} // namespace

// A lean hull as before the merge (only coplanar faces joined) and as the library builds it
// now (faces within the merge tolerance of one plane joined, the vertices inside them dropped).
struct hull_pair {
  const hull_data *exact;
  const hull_data *merged;
  vec3             shift; // the merged hull's centroid minus the exact one's
};

hull_pair make_pair( const vec3 *pts, uint32 n, mem::arena_ref arena, mem::arena_ref scratch ) {
  const std::size_t      mark  = scratch.pos();
  const hull_data_placed exact = make_hull_data( pts, n, arena, scratch, hull_interior_unknown, 0 );
  const hull_data_placed merged = make_hull_data( pts, n, arena, scratch );
  scratch.pop( scratch.pos() - mark );
  return { exact.hull, merged.hull, merged.centroid - exact.centroid };
}

// The merged hull placed where the exact one is at position at and rotation q (their centroids
// differ a little).
shape place_merged( const hull_pair &h, const vec3 &at, const quat &q ) {
  return make_hull( at + rotate( h.shift, q ), q, h.merged );
}

int main( int argc, char **argv ) {
  const bool         small  = argc > 1 && std::strcmp( argv[1], "small" ) == 0;
  const int          trials = small ? 50 : 2000;
  const fp64         margin = 0.01;
  mem::growing_arena arena( 1 << 20, 1 << 20, 1u << 30 );
  mem::growing_arena scratch( 1 << 20, 1 << 20, 1u << 30 );
  xor_shift::Rng32   rng( 2026 );
  static vec3        pts[4096];
  static fp64        tu[4096], tv[4096], hu[8200], hv[8200];
  const shape        ground  = make_box( vec3( 0, -1, 0 ), quat::identity(), vec3( 10, 1, 10 ) );
  const fp64         tilts[] = { 0, 1, 3, 8 };

  std::printf(
    "Resting: a hull on a ground box, one face turned down and tilted, 1 mm deep, margin 1 cm;\n"
    "%d poses per row, a new hull every 20. 'true' = the contact the hull has (its vertices "
    "within\n"
    "the margin of the ground, with where its edges cross the margin). Per face choice: points "
    "(mean count); area = the points' area "
    "seen\n"
    "from above / the true contact's, mean over poses whose true area is above 1e-6 (1 = all of "
    "it,\n"
    "higher is better); held = percent of the poses the true contact holds up (centre of mass "
    "over\n"
    "it by 1 mm) that the manifold's points hold up too (higher is better); diff = percent of "
    "poses\n"
    "whose points differ from the scan's (the library before). The last choice runs on the merged\n"
    "hull make_hull_data now builds, the others on the exact one it built before.\n\n",
    trials
  );
  std::printf(
    "%-14s %5s | %-30s | %-30s | %-30s | %-30s | %-30s\n", "kind", "tilt", mode_names[0],
    mode_names[1], mode_names[2], mode_names[3], mode_names[4]
  );
  std::printf( "%-14s %5s |", "", "" );
  for( int m = 0; m < mode_count; ++m ) {
    std::printf( " %6s %6s %6s %6s  |", "points", "area", "held", "diff" );
  }
  std::printf( "\n" );

  for( int kind = 0; kind < kind_count; ++kind ) {
    for( const fp64 tilt : tilts ) {
      fp64 sum_points[5] = { 0, 0, 0, 0, 0 }, sum_area[5] = { 0, 0, 0, 0, 0 };
      int  area_n = 0, holds = 0, held[5] = { 0, 0, 0, 0, 0 }, diff[5] = { 0, 0, 0, 0, 0 };
      const hull_data *h    = nullptr;
      hull_pair        hp2  = { nullptr, nullptr };
      std::size_t      mark = arena.pos();
      for( int t = 0; t < trials; ++t ) {
        if( t % 20 == 0 ) {
          arena.pop( arena.pos() - mark );
          const uint32 n = make_points( kind, rng, pts );
          hp2            = make_pair( pts, n, arena, scratch );
          h              = hp2.exact;
        }
        // A random face down, tilted about a random horizontal axis.
        const uint32 f   = uint32( rng.drand( 0, h->face_count - 1e-9 ) );
        quat         q   = rotation_onto( h->normals[f], vec3( 0, -1, 0 ) );
        const fp64   ang = rng.drand( 0, 6.283185307179586 );
        q = turn( vec3( std::cos( ang ), 0, std::sin( ang ) ), tilt * 3.141592653589793 / 180 ) * q;
        q = turn( vec3( 0, 1, 0 ), rng.drand( 0, 6.283185307179586 ) ) * q;
        fp64 lowest = 1e300;
        for( uint32 v = 0; v < h->vertex_count; ++v ) {
          lowest = std::fmin( lowest, rotate( hp( *h, v ), q ).y );
        }
        const vec3  at( rng.drand( -1, 1 ), -lowest - 0.001, rng.drand( -1, 1 ) );
        const shape s  = make_hull( at, q, h );
        const shape sm = place_merged( hp2, at, q );
        // The true contact, seen from above: the part of the hull within the margin of the
        // ground (y = 0), its vertices there and where its edges cross y = margin.
        uint32 tn = 0;
        for( uint32 v = 0; v < h->vertex_count; ++v ) {
          const vec3 w = at + rotate( hp( *h, v ), q );
          if( w.y > margin ) {
            continue;
          }
          tu[tn]   = w.x;
          tv[tn++] = w.z;
          for( uint32 k = h->vertex_first[v]; k < h->vertex_first[v + 1] && tn < 4096; ++k ) {
            const vec3 x = at + rotate( hp( *h, h->vertex_neighbours[k] ), q );
            if( x.y > margin ) {
              const fp64 f = ( margin - w.y ) / ( x.y - w.y );
              tu[tn]       = w.x + ( x.x - w.x ) * f;
              tv[tn++]     = w.z + ( x.z - w.z ) * f;
            }
          }
        }
        const uint32 th       = hull2( tu, tv, tn, hu, hv );
        const fp64   tarea    = th >= 3 ? area2( hu, hv, th ) : 0;
        const bool   holds_up = inside2( hu, hv, th, at.x, at.z, 0.001 );
        holds += holds_up;
        area_n += tarea > 1e-6;
        manifold_res r[5];
        for( int m = 0; m < mode_count; ++m ) {
          r[m] = manifold_by( m == face_patch ? sm : s, ground, scratch, margin, face_mode( m ) );
          scratch.reset();
          fp64 mu[4], mv[4], gu[8], gv[8];
          for( uint32 k = 0; k < r[m].count; ++k ) {
            mu[k] = r[m].points[k].point_a.x;
            mv[k] = r[m].points[k].point_a.z;
          }
          const uint32 mh = hull2( mu, mv, r[m].count, gu, gv );
          sum_points[m] += r[m].count;
          if( tarea > 1e-6 ) {
            sum_area[m] += ( mh >= 3 ? area2( gu, gv, mh ) : 0 ) / tarea;
          }
          if( holds_up && inside2( gu, gv, mh, at.x, at.z, 0.001 ) ) {
            ++held[m];
          }
          bool same = r[m].count == r[0].count;
          for( uint32 k = 0; same && k < r[m].count; ++k ) {
            bool found = false;
            for( uint32 j = 0; j < r[0].count; ++j ) {
              found = found || len( r[m].points[k].point_a - r[0].points[j].point_a ) < 1e-9;
            }
            same = found;
          }
          diff[m] += !same;
        }
      }
      arena.pop( arena.pos() - mark );
      std::printf( "%-14s %5.0f |", kind_names[kind], tilt );
      for( int m = 0; m < mode_count; ++m ) {
        std::printf(
          " %6.2f %6.3f %6.1f %6.1f  |", sum_points[m] / trials,
          area_n ? sum_area[m] / area_n : 0.0, holds ? 100.0 * held[m] / holds : 0.0,
          100.0 * diff[m] / trials
        );
      }
      std::printf( "  (true holds %.0f%%)\n", 100.0 * holds / trials );
    }
  }

  // Pairs of hulls.
  std::printf(
    "\nPairs: two random hulls of the kinds above in random poses, 2 mm into each other, %d "
    "pairs.\nPer face choice: points (mean count); area = the points' area on the contact plane "
    "/ the\nscan's, mean over the face contacts (the scan's area above 1e-3; an edge contact's "
    "is a\nline); diff = percent of pairs whose points differ from the scan's; less / more = "
    "percent of\nthe face contacts where the choice's area is under half / over twice the "
    "scan's.\n\n",
    trials * 3
  );
  {
    fp64 sum_points[5] = { 0, 0, 0, 0, 0 }, sum_area[5] = { 0, 0, 0, 0, 0 };
    int  area_n = 0, diff[5] = { 0, 0, 0, 0, 0 }, less[5] = { 0, 0, 0, 0, 0 },
         more[5] = { 0, 0, 0, 0, 0 };
    for( int t = 0; t < trials * 3; ++t ) {
      const std::size_t mark = arena.pos();
      const int         ka   = int( rng.drand( 0, kind_count - 1e-9 ) );
      const int         kb   = int( rng.drand( 0, kind_count - 1e-9 ) );
      uint32            n    = make_points( ka, rng, pts );
      const hull_pair   pa   = make_pair( pts, n, arena, scratch );
      n                      = make_points( kb, rng, pts );
      const hull_pair  pb    = make_pair( pts, n, arena, scratch );
      const hull_data *ha    = pa.exact;
      const hull_data *hb    = pb.exact;
      const shape      a     = make_hull( vec3( 0, 0, 0 ), random_rotation( rng ), ha );
      const vec3       dir   = random_unit( rng );
      shape            b     = make_hull( dir * 3, random_rotation( rng ), hb );
      scratch.reset();
      // Move b along -dir so that the distance becomes -2 mm (gjk_epa_contact gives it apart
      // too; the distance changes by about the move along the normal, a few steps settle it).
      for( int it = 0; it < 6; ++it ) {
        const contact_res ci = gjk_epa_contact( a, b, scratch, 0 );
        scratch.reset();
        const fp64 along = dot( ci.normal, dir ) * -1;
        const fp64 step =
          ( ci.distance + 0.002 ) / ( std::fabs( along ) > 0.2 ? std::fabs( along ) : 0.2 );
        b = make_hull( b.position - dir * step, b.rotation, hb );
      }
      manifold_res r[5];
      fp64         area[5];
      const shape  am = place_merged( pa, a.position, a.rotation );
      const shape  bm = place_merged( pb, b.position, b.rotation );
      for( int m = 0; m < mode_count; ++m ) {
        r[m] = m == face_patch ? manifold_by( am, bm, scratch, margin, face_mode( m ) ) :
                                 manifold_by( a, b, scratch, margin, face_mode( m ) );
        scratch.reset();
        vec3       e1, e2;
        const vec3 nn = r[m].normal;
        e1 = norm( cross( std::fabs( nn.x ) < 0.6 ? vec3( 1, 0, 0 ) : vec3( 0, 1, 0 ), nn ) );
        e2 = cross( nn, e1 );
        fp64 mu[4], mv[4], gu[8], gv[8];
        for( uint32 k = 0; k < r[m].count; ++k ) {
          mu[k] = dot( r[m].points[k].point_a, e1 );
          mv[k] = dot( r[m].points[k].point_a, e2 );
        }
        const uint32 mh = hull2( mu, mv, r[m].count, gu, gv );
        area[m]         = mh >= 3 ? std::fabs( area2( gu, gv, mh ) ) : 0;
        sum_points[m] += r[m].count;
        bool same = r[m].count == r[0].count;
        for( uint32 k = 0; same && k < r[m].count; ++k ) {
          bool found = false;
          for( uint32 j = 0; j < r[0].count; ++j ) {
            found = found || len( r[m].points[k].point_a - r[0].points[j].point_a ) < 1e-9;
          }
          same = found;
        }
        diff[m] += !same;
      }
      if( area[0] > 1e-3 ) {
        ++area_n;
        for( int m = 0; m < mode_count; ++m ) {
          sum_area[m] += area[m] / area[0];
          less[m] += area[m] < 0.5 * area[0];
          more[m] += area[m] > 2 * area[0];
        }
      }
      arena.pop( arena.pos() - mark );
    }
    for( int m = 0; m < mode_count; ++m ) {
      std::printf(
        "  %-18s points %.2f, area %.3f, diff %4.1f%%, less %4.1f%%, more %4.1f%%\n", mode_names[m],
        sum_points[m] / ( trials * 3 ), area_n ? sum_area[m] / area_n : 0.0,
        100.0 * diff[m] / ( trials * 3 ), area_n ? 100.0 * less[m] / area_n : 0.0,
        area_n ? 100.0 * more[m] / area_n : 0.0
      );
    }
  }

  // The cost: ns per manifold for the scan and the flat patch, on the resting poses.
  std::printf(
    "\nCost: ns per manifold (hull on the ground, 1 mm deep), the library before (exact hull,\n"
    "scan) and now (merged hull, cut), 400 poses per row run 20 times; lower is better.\n\n"
  );
  std::printf( "%-14s %5s %10s %10s %8s\n", "kind", "tilt", "before ns", "now ns", "ratio" );
  for( int kind = 0; kind < kind_count; ++kind ) {
    for( const fp64 tilt : { 0.0, 3.0 } ) {
      const std::size_t mark = arena.pos();
      static shape      poses[400], merged_poses[400];
      const hull_data  *h  = nullptr;
      hull_pair         pr = { nullptr, nullptr };
      for( int t = 0; t < 400; ++t ) {
        if( t % 20 == 0 ) {
          const uint32 n = make_points( kind, rng, pts );
          pr             = make_pair( pts, n, arena, scratch );
          h              = pr.exact;
        }
        const uint32 f   = uint32( rng.drand( 0, h->face_count - 1e-9 ) );
        quat         q   = rotation_onto( h->normals[f], vec3( 0, -1, 0 ) );
        const fp64   ang = rng.drand( 0, 6.283185307179586 );
        q = turn( vec3( std::cos( ang ), 0, std::sin( ang ) ), tilt * 3.141592653589793 / 180 ) * q;
        fp64 lowest = 1e300;
        for( uint32 v = 0; v < h->vertex_count; ++v ) {
          lowest = std::fmin( lowest, rotate( hp( *h, v ), q ).y );
        }
        poses[t]        = make_hull( vec3( 0, -lowest - 0.001, 0 ), q, h );
        merged_poses[t] = place_merged( pr, poses[t].position, q );
      }
      fp64   ns[2];
      uint32 sink = 0;
      for( int m = 0; m < 2; ++m ) {
        const face_mode mode = m == 0 ? face_scan : face_patch;
        fp64            best = 1e300;
        for( int rep = 0; rep < 20; ++rep ) {
          const auto t0 = std::chrono::steady_clock::now();
          for( int t = 0; t < 400; ++t ) {
            sink +=
              manifold_by( m == 0 ? poses[t] : merged_poses[t], ground, scratch, margin, mode )
                .count;
            scratch.reset();
          }
          const fp64 e =
            std::chrono::duration<fp64, std::nano>( std::chrono::steady_clock::now() - t0 )
              .count() /
            400;
          best = e < best ? e : best;
        }
        ns[m] = best;
      }
      std::printf(
        "%-14s %5.0f %10.0f %10.0f %8.2f%s\n", kind_names[kind], tilt, ns[0], ns[1], ns[1] / ns[0],
        sink == 0 ? " " : ""
      );
      arena.pop( arena.pos() - mark );
    }
  }

  // The build: make_hull_data with the merge off (as before) and on, time and size.
  std::printf(
    "\nBuild: make_hull_data on 20 point sets per kind, the merge off (before) and on (now): ns\n"
    "per build (fastest of 10 runs, lower is better), the hull's vertices and faces and the bytes\n"
    "it takes in its arena (means, lower is smaller).\n\n"
  );
  std::printf(
    "%-14s %10s %10s %6s | %6s %6s %6s | %6s %6s %6s\n", "kind", "before ns", "now ns", "ratio",
    "verts", "faces", "bytes", "verts", "faces", "bytes"
  );
  for( int kind = 0; kind < kind_count; ++kind ) {
    static vec3 sets[20][512];
    uint32      counts[20];
    for( int k = 0; k < 20; ++k ) {
      counts[k] = make_points( kind, rng, sets[k] );
    }
    fp64 ns[2], verts[2], faces[2], bytes[2];
    for( int m = 0; m < 2; ++m ) {
      const fp64 tolerance = m == 0 ? 0 : hull_default_tolerance;
      fp64       best      = 1e300;
      verts[m] = faces[m] = bytes[m] = 0;
      for( int rep = 0; rep < 10; ++rep ) {
        const auto t0 = std::chrono::steady_clock::now();
        for( int k = 0; k < 20; ++k ) {
          const std::size_t at = arena.pos();
          const hull_data  *h =
            make_hull_data( sets[k], counts[k], arena, scratch, hull_interior_unknown, tolerance )
              .hull;
          scratch.reset();
          if( rep == 0 ) {
            verts[m] += h->vertex_count / 20.0;
            faces[m] += h->face_count / 20.0;
            bytes[m] += ( arena.pos() - at ) / 20.0;
          }
          arena.pop( arena.pos() - at );
        }
        const fp64 e =
          std::chrono::duration<fp64, std::nano>( std::chrono::steady_clock::now() - t0 ).count() /
          20;
        best = e < best ? e : best;
      }
      ns[m] = best;
    }
    std::printf(
      "%-14s %10.0f %10.0f %6.2f | %6.0f %6.0f %6.0f | %6.0f %6.0f %6.0f\n", kind_names[kind],
      ns[0], ns[1], ns[1] / ns[0], verts[0], faces[0], bytes[0], verts[1], faces[1], bytes[1]
    );
  }
  return 0;
}
