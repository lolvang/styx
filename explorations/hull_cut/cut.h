// cut.h: a convex hull cut by planes, straight on its faces.
//
// The hull is opened once into whole faces with their corners listed (open_hull), each plane then
// cuts those lists (cut_faces), and only what is left at the end is made into a hull_data
// (close_hull). The hull itself is only read. Everything but the finished hull is in scratch.
#pragma once

namespace cut {
  using namespace styx;
  namespace gh = styx::geometric::helpers;

  constexpr uint32 none = 0xFFFFFFFFu;

  // Whole faces over a list of points. `source`: the face of the hull it began as, or the hull's
  // face count plus the number of the cut that made it, so a renderer can tell the inside of the
  // stone from its outside.
  struct faces {
    const vec3   *points;
    const uint32 *first; // face_count + 1
    const uint32 *corners;
    const vec3   *normals;
    const uint32 *source;
    uint32        point_count;
    uint32        face_count; // 0: nothing left
    uint32        grazed;     // cuts left out because the plane only grazed the hull
  };

  // The hull's faces with the pieces of split faces put together again. An edge whose two faces
  // have the same normal to the bit is a chord inside a split face; the walk round a face passes
  // it by turning on to the next edge round the vertex.
  inline faces open_hull( const geometric::hull_data &h, mem::arena_ref scratch ) {
    const uint32  nv = h.vertex_count, slots = h.vertex_first[nv];
    const uint32 *vf = h.vertex_first, *vn = h.vertex_neighbours;
    vec3         *points = scratch.push_array<vec3>( nv );
    for( uint32 v = 0; v < nv; ++v ) {
      points[v] = vec3( h.x[v], h.y[v], h.z[v] );
    }
    // Slot k of vertex v is the edge v -> vn[k]: the slot after it on its face, and the face.
    uint32 *next = scratch.push_array<uint32>( slots );
    uint32 *face = scratch.push_array<uint32>( slots );
    for( uint32 v = 0; v < nv; ++v ) {
      for( uint32 k = vf[v]; k < vf[v + 1]; ++k ) {
        const uint32 w = vn[k], b = vf[w], e = vf[w + 1];
        for( uint32 j = b; j < e; ++j ) {
          if( vn[j] == v ) {
            next[k] = j + 1 < e ? j + 1 : b; // the neighbour of w after v
            break;
          }
        }
      }
    }
    for( uint32 f = 0; f < h.face_count; ++f ) {
      const uint32 u = h.face_edges[2 * f], w = h.face_edges[2 * f + 1];
      uint32       k = vf[u];
      while( vn[k] != w ) {
        ++k;
      }
      for( uint32 j = k;; ) {
        face[j] = f;
        j       = next[j];
        if( j == k ) {
          break;
        }
      }
    }
    // The other way along slot k, w -> v, is the one before next[k] round w.
    uint32 *first   = scratch.push_array<uint32>( h.face_count + 1 );
    uint32 *corners = scratch.push_array<uint32>( slots );
    vec3   *normals = scratch.push_array<vec3>( h.face_count );
    uint32 *source  = scratch.push_array<uint32>( h.face_count );
    uint32 *owner   = scratch.push_array<uint32>( slots );
    bool   *chord   = scratch.push_array_zeroed<bool>( slots );
    for( uint32 v = 0; v < nv; ++v ) {
      for( uint32 k = vf[v]; k < vf[v + 1]; ++k ) {
        owner[k] = v;
        if( h.piece_first != 0 ) {
          const uint32 w = vn[k], back = next[k] > vf[w] ? next[k] - 1 : vf[w + 1] - 1;
          const vec3   a = h.normals[face[k]], b = h.normals[face[back]];
          chord[k] = a.x == b.x && a.y == b.y && a.z == b.z;
        }
      }
    }
    uint32 nf = 0, nc = 0;
    first[0] = 0;
    for( uint32 k = 0; k < slots; ++k ) {
      if( chord[k] || face[k] == none ) {
        continue;
      }
      const uint32 f = face[k];
      for( uint32 j = k; face[j] != none; ) {
        corners[nc++] = owner[j];
        face[j]       = none;
        uint32 n      = next[j];
        while( chord[n] ) {
          const uint32 v = owner[n];
          n              = n + 1 < vf[v + 1] ? n + 1 : vf[v];
        }
        j = n;
      }
      normals[nf] = h.normals[f];
      source[nf]  = f;
      first[++nf] = nc;
    }
    return faces{ points, first, corners, normals, source, nv, nf, 0 };
  }

  // A corner made on an edge, listed by the edge's kept end.
  struct crossing {
    uint32 gone;
    uint32 point;
    uint32 next;
  };

  // The part where dot( n, p ) <= d. A point within `on` of the plane counts as on it and stays
  // where it is: no piece then gets an edge much shorter than that, and both sides of a plane
  // share the point. A new corner is worked out from its edge's ends in the same order for both
  // sides, so the two pieces' corners are the same to the bit. `made`: the new face's source.
  //
  // A plane that grazes an edge can cut off so little that the new face has under three corners,
  // or that rounding leaves its rim open. The cut is then left out: the side with the deepest
  // corner is the whole hull, and the other side is nothing.
  inline faces cut_faces(
    const faces &in, const vec3 &n, fp64 d, fp64 on, uint32 made, mem::arena_ref scratch
  ) {
    const uint32 nv    = in.point_count;
    fp64        *s     = scratch.push_array<fp64>( nv );
    uint32       above = 0, below = 0;
    fp64         high = 0, low = 0;
    for( uint32 v = 0; v < nv; ++v ) {
      const fp64 t = dot( n, in.points[v] ) - d;
      s[v]         = fabs( t ) <= on ? 0 : t;
      above += s[v] > 0 ? 1 : 0;
      below += s[v] < 0 ? 1 : 0;
      high = s[v] > high ? s[v] : high;
      low  = s[v] < low ? s[v] : low;
    }
    faces r = in;
    if( above == 0 ) {
      return r;
    }
    r.face_count = 0;
    if( below == 0 ) {
      return r;
    }
    const uint32 old = in.first[in.face_count], room = nv + old / 2;
    vec3        *points  = scratch.push_array<vec3>( room );
    uint32      *first   = scratch.push_array<uint32>( in.face_count + 2 );
    uint32      *corners = scratch.push_array<uint32>( 2 * old + in.face_count );
    vec3        *normals = scratch.push_array<vec3>( in.face_count + 1 );
    uint32      *source  = scratch.push_array<uint32>( in.face_count + 1 );
    uint32      *to      = scratch.push_array<uint32>( nv );
    uint32      *head    = scratch.push_array<uint32>( nv );
    crossing    *cross   = scratch.push_array<crossing>( old / 2 );
    uint32      *after   = scratch.push_array<uint32>( room ); // the rim, on the plane's points
    uint32       np = 0, nx = 0, nf = 0, nc = 0;
    for( uint32 v = 0; v < nv; ++v ) {
      head[v] = none;
      to[v]   = none;
      if( s[v] <= 0 ) {
        to[v]        = np;
        after[np]    = none;
        points[np++] = in.points[v];
      }
    }
    const uint32 kept = np;
    first[0]          = 0;
    for( uint32 f = 0; f < in.face_count; ++f ) {
      const uint32 b = in.first[f], e = in.first[f + 1];
      uint32       under = 0, over = 0;
      for( uint32 k = b; k < e; ++k ) {
        under += s[in.corners[k]] < 0 ? 1 : 0;
        over += s[in.corners[k]] > 0 ? 1 : 0;
      }
      if( under == 0 ) {
        continue;
      }
      uint32 u = in.corners[e - 1];
      for( uint32 k = b; k < e; ++k ) {
        const uint32 v = in.corners[k];
        if( over != 0 && s[u] * s[v] < 0 ) {
          const uint32 a = s[u] < 0 ? u : v, g = s[u] < 0 ? v : u;
          uint32       c = head[a];
          while( c != none && cross[c].gone != g ) {
            c = cross[c].next;
          }
          if( c == none ) {
            const uint32 lo = u < v ? u : v, hi = u < v ? v : u;
            c         = nx++;
            cross[c]  = crossing{ g, np, head[a] };
            head[a]   = c;
            after[np] = none;
            points[np++] =
              in.points[lo] + ( in.points[hi] - in.points[lo] ) * ( s[lo] / ( s[lo] - s[hi] ) );
          }
          corners[nc++] = cross[c].point;
        }
        if( s[v] <= 0 ) {
          corners[nc++] = to[v];
        }
        u = v;
      }
      normals[nf] = in.normals[f];
      source[nf]  = in.source[f];
      first[++nf] = nc;
    }
    // The rim: the edges along the plane that only one kept face has. The new face has them the
    // other way round.
    uint32 rim = 0, start = none;
    bool   closed = true;
    // Which new points are on the plane.
    bool *on_plane = scratch.push_array_zeroed<bool>( np );
    for( uint32 v = 0; v < nv; ++v ) {
      if( s[v] == 0 ) {
        on_plane[to[v]] = true;
      }
    }
    for( uint32 p = kept; p < np; ++p ) {
      on_plane[p] = true;
    }
    for( uint32 k0 = 0, f = 0; f < nf; ++f ) {
      const uint32 e = first[f + 1];
      uint32       u = corners[e - 1];
      for( uint32 k = k0; k < e; ++k ) {
        const uint32 v = corners[k];
        if( on_plane[u] && on_plane[v] ) {
          if( after[v] == u ) {
            after[v] = none;
            --rim;
          } else if( after[u] != none ) {
            closed = false;
          } else {
            after[u] = v;
            ++rim;
          }
        }
        u = v;
      }
      k0 = e;
    }
    for( uint32 p = 0; p < np && start == none; ++p ) {
      start = after[p] != none ? p : none;
    }
    closed = closed && rim >= 3 && start != none;
    if( closed ) {
      uint32 at = start, got = 0;
      do {
        ++got;
        corners[nc + rim - got] = at;
        at                      = after[at];
      } while( at != none && at != start && got < rim );
      closed = at == start && got == rim;
    }
    if( !closed ) {
      r.grazed     = in.grazed + 1;
      r.face_count = -low >= high ? in.face_count : 0;
      return r;
    }
    nc += rim;
    normals[nf]   = n;
    source[nf]    = made;
    first[++nf]   = nc;
    r.points      = points;
    r.first       = first;
    r.corners     = corners;
    r.normals     = normals;
    r.source      = source;
    r.point_count = np;
    r.face_count  = nf;
    return r;
  }

  // The finished hull, with the library's own last steps: its mass, its big faces split, its
  // neighbours, gaps and start table. A corner that only two faces meet in, which a wide `on`
  // can leave on a face's edge, is left out.
  inline geometric::hull_data_placed close_hull(
    const faces &c, mem::arena_ref out, mem::arena_ref scratch
  ) {
    const uint32 total = c.first[c.face_count];
    uint32      *meet  = scratch.push_array_zeroed<uint32>( c.point_count );
    for( uint32 k = 0; k < total; ++k ) {
      ++meet[c.corners[k]];
    }
    gh::qh_polys polys( scratch, c.face_count, total );
    for( uint32 f = 0; f < c.face_count; ++f ) {
      for( uint32 k = c.first[f]; k < c.first[f + 1]; ++k ) {
        if( meet[c.corners[k]] > 2 ) {
          polys.verts.push( c.corners[k] );
        }
      }
      polys.close( c.normals[f] );
    }
    const gh::qh_mass   m = gh::qh_mass_of( c.points, polys );
    const gh::hull_form h =
      gh::qh_form( c.points, c.point_count, polys, nullptr, 0, 3, m.volume, m.centroid, scratch );
    return { gh::hull_form_lean( h, out, scratch ), m.centroid };
  }

  // The same piece built from its points.
  inline geometric::hull_data_placed rebuild(
    const faces &c, mem::arena_ref out, mem::arena_ref scratch, fp64 tolerance
  ) {
    return geometric::make_hull_data(
      c.points, c.point_count, out, scratch, geometric::hull_interior_none, tolerance
    );
  }
} // namespace cut
