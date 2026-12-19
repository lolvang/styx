#pragma once

// The cap manifold's caps of a float hull (hull_dataf, polygon_hullf): overloads of
// cap_manifold_helpers.inl's, in a file of their own so that each storage can compute its own
// way. For now each widens what it reads to fp64 and computes as the double one, so every cap is
// the double hull's on the widened values. Included at the end of cap_manifold_helpers.inl, which
// declares them.

namespace styx {
  namespace geometric {
    namespace helpers {
      inline vec3 hull_point( const hull_dataf &h, uint32 v ) {
        return vec3( h.x[v], h.y[v], h.z[v] );
      }

      inline cap hull_cap(
        const hull_dataf &h, const shape &s, const vec3 &e, fp64 w, const cap_frame &f,
        mem::arena_ref scratch
      ) {
        const vec3      l  = rotate( e, conj( s.rotation ) );
        const cap_frame fl = local_frame( s, f );
        cap             c;
        c.room                 = 4 * h.vertex_count + 16;
        c.count                = 0;
        c.planes               = 0;
        c.points               = scratch.push_array<vec3>( c.room );
        c.plane                = scratch.push_array<cap_plane>( c.room );
        c.edges                = 0;
        c.edge                 = scratch.push_array<vec3>( 2 * c.room );
        c.vertex               = scratch.push_array<bool>( c.room );
        uint32      *in        = scratch.push_array<uint32>( c.room );
        const uint32 v0        = hull_support_from( h, l, hull_no_warm ).vertex;
        const fp64   floor     = dot( hull_point( h, v0 ), l ) - w;
        uint32       n_in      = 1;
        in[0]                  = v0;
        const uint32 seen_bits = 8, seen_slots = 1u << seen_bits;
        uint32      *seen_set = scratch.push_array<uint32>( seen_slots );
        for( uint32 k = 0; k < seen_slots; ++k ) {
          seen_set[k] = ~0u;
        }
        seen_set[( v0 * 2654435761u ) >> ( 32 - seen_bits )] = v0;

        bool   has_exit = false;
        uint32 exit_in = 0, exit_out = 0;
        for( uint32 i = 0; i < n_in; ++i ) {
          const uint32 v     = in[i];
          const vec3   pv    = hull_point( h, v );
          const uint32 first = h.vertex_first[v], last = h.vertex_first[v + 1];
          const vec3   qv = on_plane( fl, pv );
          add_point( c, qv, true );

          for( uint32 k = first; k < last; ++k ) {
            const uint32 u  = h.vertex_neighbours[k];
            const vec3   pu = hull_point( h, u );
            const fp64   du = dot( pu, l );
            if( du >= floor ) {
              // Seen before: a small hash set of the walked vertices, a scan once it is half full.
              bool seen = false;
              if( n_in < seen_slots / 2 ) {
                uint32 hs = ( u * 2654435761u ) >> ( 32 - seen_bits );
                while( seen_set[hs] != ~0u && !seen ) {
                  seen = seen_set[hs] == u;
                  hs   = ( hs + 1 ) & ( seen_slots - 1 );
                }
                if( !seen ) {
                  seen_set[hs] = u;
                }
              } else {
                for( uint32 j = 0; j < n_in && !seen; ++j ) {
                  seen = in[j] == u;
                }
              }
              if( !seen && n_in < c.room ) {
                in[n_in++] = u;
              }
              if( v < u ) {
                add_edge( c, qv, on_plane( fl, pu ) );
              }
            } else if( !has_exit ) {
              has_exit = true; // where the boundary walk below starts
              exit_in  = v;
              exit_out = u;
            }
            // The triangle v, u, next neighbour lies in one of v's faces. Each triangle is taken
            // once, from its lowest-numbered corner in the slab.
            const uint32 u2 = h.vertex_neighbours[k + 1 < last ? k + 1 : first];
            if( ( u < v && du >= floor ) || ( u2 < v && dot( hull_point( h, u2 ), l ) >= floor ) ) {
              continue;
            }
            vec3       m  = cross( pu - pv, hull_point( h, u2 ) - pv );
            const fp64 ml = len( m );
            if( ml <= 0 ) {
              continue;
            }
            m = m / ml;
            if( dot( m, pv ) < 0 ) {
              m = -m;
            }
            if( dot( m, l ) <= 1e-9 ) {
              continue; // not facing the other shape
            }
            if( c.planes < c.room ) {
              c.plane[c.planes++] = height_plane( fl, m, pv );
            }
          }
        }
        // The boundary: from an edge x -> y leaving the slab, go round the face after y round x
        // (corners x, then the neighbour after the one before, ...) to its first corner below the
        // floor; the edge into it is the next crossing. The slab's part of a convex hull is a disc,
        // so this goes once round the cap, in turn.
        c.ring_first = c.count;
        c.ring_count = 0;
        if( has_exit ) {
          uint32 x = exit_in, y = exit_out;
          for( uint32 steps = 0; steps < c.room; ++steps ) {
            const vec3 px = hull_point( h, x ), py = hull_point( h, y );
            const fp64 dx = dot( px, l ), dy = dot( py, l );
            const vec3 wx = on_plane( fl, px + ( py - px ) * ( ( dx - floor ) / ( dx - dy ) ) );
            add_point( c, wx, false );
            add_edge( c, on_plane( fl, px ), wx );
            ++c.ring_count;
            uint32 a = x, b = hull_after( h, x, y );
            for( uint32 t = 0; t < h.vertex_count && dot( hull_point( h, b ), l ) >= floor; ++t ) {
              const uint32 next = hull_after( h, b, a );
              a                 = b;
              b                 = next;
            }
            x = a;
            y = b;
            if( x == exit_in && y == exit_out ) {
              break;
            }
          }
        }
        return c;
      }

      inline cap hull_cap(
        const polygon_hullf &h, const shape &s, const vec3 &e, fp64 w, const cap_frame &f,
        mem::arena_ref scratch
      ) {
        const vec3      l   = rotate( e, conj( s.rotation ) );
        const cap_frame fl  = local_frame( s, f );
        fp64           *d   = scratch.push_array<fp64>( h.vertex_count );
        bool           *in  = scratch.push_array<bool>( h.vertex_count );
        fp64            top = -1e300;
        for( uint32 v = 0; v < h.vertex_count; ++v ) {
          d[v] = fp64( h.x[v] ) * l.x + fp64( h.y[v] ) * l.y + fp64( h.z[v] ) * l.z;
          top  = d[v] > top ? d[v] : top;
        }
        const fp64 floor = top - w;
        cap        c;
        c.room       = 4 * h.vertex_count + 16;
        c.count      = 0;
        c.planes     = 0;
        c.edges      = 0;
        c.points     = scratch.push_array<vec3>( c.room );
        c.plane      = scratch.push_array<cap_plane>( c.room );
        c.edge       = scratch.push_array<vec3>( 2 * c.room );
        c.vertex     = scratch.push_array<bool>( c.room );
        c.ring_first = 0;
        c.ring_count = 0;
        for( uint32 v = 0; v < h.vertex_count; ++v ) {
          in[v] = d[v] >= floor;
          if( in[v] ) {
            add_point( c, on_plane( fl, vec3( h.x[v], h.y[v], h.z[v] ) ), true );
          }
        }
        for( uint32 fc = 0; fc < h.face_count; ++fc ) {
          const uint32 first = h.face_first[fc], last = h.face_first[fc + 1];
          bool         touch = false;
          for( uint32 k = first; k < last; ++k ) {
            const uint32 a = h.face_vertices[k];
            const uint32 b = h.face_vertices[k + 1 < last ? k + 1 : first];
            touch          = touch || in[a];
            if( a > b || !( in[a] || in[b] ) ) {
              continue;
            }
            const vec3 pa( h.x[a], h.y[a], h.z[a] ), pb( h.x[b], h.y[b], h.z[b] );
            if( in[a] && in[b] ) {
              add_edge( c, on_plane( fl, pa ), on_plane( fl, pb ) );
            } else {
              const vec3 x  = pa + ( pb - pa ) * ( ( d[a] - floor ) / ( d[a] - d[b] ) );
              const vec3 wx = on_plane( fl, x );
              add_point( c, wx, false );
              add_edge( c, on_plane( fl, in[a] ? pa : pb ), wx );
            }
          }
          const vec3 m( h.nx[fc], h.ny[fc], h.nz[fc] );
          if( touch && dot( m, l ) > 1e-9 && std::fabs( dot( m, fl.n ) ) > 1e-12 ) {
            const uint32 a = h.face_vertices[first];
            add_plane( c, height_plane( fl, m, vec3( h.x[a], h.y[a], h.z[a] ) ) );
          }
        }
        return c;
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
