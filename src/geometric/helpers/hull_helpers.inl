#pragma once
#include <cfloat>

#include "../../memory/copy.h"
#include "../../memory/equal.h"
#include "../../memory/set.h"
#include "../../util/swap.h"
#include "hooks.inl"
#include "segment_helpers.inl"

namespace styx {
  namespace geometric {
    namespace helpers {
      using styx::helpers::pi;

      // ---- The face mesh, shared by Quickhull and (later) EPA ----------------------------------

      // A point waiting above a face in Quickhull: its coordinates copied next to its index, so
      // that taking a face's points and testing them reads one block in order instead of the
      // input at scattered indices.
      struct qh_point {
        fp64   x, y, z;
        uint32 index; // in the input
        uint32 pad;
      };

      // A triangle of the mesh: its corners counter-clockwise seen from outside, the face across
      // each edge (edge e runs from v[e] to v[( e + 1 ) % 3]), its plane, and (Quickhull) the
      // points that lie above it, side by side in one block.
      struct fm_face {
        vec3      normal; // outward, length 1 (0 for a degenerate triangle)
        fp64      offset; // dot( normal, p ) == offset on the plane
        uint32    v[3];
        uint32    n[3];
        qh_point *bucket;       // the points above the face (Quickhull), bucket_count of them
        uint32    bucket_count; //
        uint32    eye;          // the furthest of them, an input index
        uint32    mark;         // the search that last visited the face
        uint32    born;         // the face's creation number: its slot is reused once it dies
        bool      alive;
      };

      // A face slot and the creation number its face had: still that face while the numbers
      // match.
      struct fm_born {
        uint32 face;
        uint32 born;
      };

      // A horizon edge as add_cone needs it: its corners, the face beyond it and that face's edge.
      struct fm_rim {
        uint32 a;
        uint32 b;
        uint32 g;
        uint32 ge;
      };

      // An edge of the horizon: edge e of a face that the eye sees, whose neighbour it doesn't.
      struct fm_edge {
        uint32 face;
        uint32 e;
      };

      // A frame of the horizon search: a visible face and which of its edges are left.
      struct fm_frame {
        uint32 face;
        uint32 first; // the first edge to look across
        uint32 done;  // edges looked across so far
        uint32 count; // edges to look across: 3 for the first face, 2 after (not the way in)
      };

      // How the mesh keeps its lists. In blocks (fm_blocks), for EPA, whose polytope's size isn't
      // known: the lists grow without limit in blocks of Large and Small bytes, as template
      // arguments so that indexing shifts by constants (explorations/hull_memory builds with
      // other sizes). Dead faces' slots are reused, so the faces take room for the most alive at
      // once, not for every face ever made. Flat (fm_flat), for Quickhull: each list one array,
      // taken at once with the room n points can need, so indexing needs no directory.
      template <usize Large, usize Small> struct fm_blocks {
        template <class T> using big    = col::block_array<T, Large>;
        template <class T> using little = col::block_array<T, Small>;
        template <class A> static A make( mem::arena_ref a, usize ) { return A( a ); }
        static constexpr bool       flat = false; // the lists are blocks, not arrays
      };

      struct fm_flat {
        template <class T> using big    = col::fixed_array<T>;
        template <class T> using little = col::fixed_array<T>;
        template <class A> static A make( mem::arena_ref a, usize room ) {
          return A( a, room );
        }
        static constexpr bool flat = true; // every list is one array
      };

      // The room a flat mesh takes for n points. Faces: the mesh starts as 4 faces on 4 points
      // and each point added turns k visible faces into one per horizon edge, h of them. The
      // search reaches the k faces across k - 1 of their edges, each one of their 3k edge slots
      // twice, so h <= 3k - 2 ( k - 1 ) = k + 2: a point adds at most 2 faces, and V points have
      // at most 2V - 4. The visible faces die before the cone is made, so the slots are as many
      // as the most faces alive at once. Edges: each horizon edge is also a slot of a face the
      // point doesn't see, so with F faces alive h <= 3 ( F - k ) too; both together give
      // h <= ( 3F + 6 ) / 4, under 1.5n. These hold for any mesh whose links pair up, which
      // add_cone keeps whatever rounding does to the geometry. The edge lists have batch::pad
      // more for the fan's padded lanes, and both a margin.
      inline usize fm_face_room( usize n ) { return 2 * n + 8; }
      inline usize fm_edge_room( usize n ) { return n + n / 2 + 8 + batch::pad; }

      template <class Storage> struct fm_mesh_of {
        template <class T> using big    = typename Storage::template big<T>;
        template <class T> using little = typename Storage::template little<T>;

        big<vec3>        points;
        big<fm_face>     faces;
        little<uint32>   free;    // dead faces' slots, to reuse
        little<uint32>   visible; // the last search's visible faces
        little<fm_edge>  horizon; // the last search's horizon, a loop
        little<fm_frame> stack;
        little<fm_rim>   rim;     // add_cone's horizon, read up front
        little<uint32>   cone;    // the last add_cone's faces, in order
        big<uint32>      seen_at; // per point: the last search whose horizon started an edge there
        // A flat mesh's fan planes from batch::fan_planes, padded (unused in a block mesh,
        // whose points aren't one array).
        little<vec3> fan_normals;
        little<fp64> fan_offsets;
        // Faces within rounding of the eye's plane that find_horizon took in because a fan face
        // would fold over them, for the eye being added (few; at most fm_forced_room).
        static constexpr uint32 fm_forced_room = 16;
        uint32                  forced[fm_forced_room];
        uint32                  forced_count = 0;
        // Whether the last horizon wasn't one simple loop of three edges or more, as it always is
        // without rounding: the faces have folded over each other, and the build can't go on. While
        // it is one, the triangles close, however they lie.
        bool broken = false;
        uint32                  search; // the current search's mark
        uint32                  born;   // faces made so far
        fp64                    eps;    // a point further than this above a face sees it
        fp64 outside; // Quickhull: a point further than this above a face is outside

        // n: the points the mesh will hold, which sizes a flat mesh's lists (blocks ignore it).
        explicit fm_mesh_of( mem::arena_ref a, usize n = 0 )
        : points( Storage::template make<big<vec3>>( a, n ) ),
          faces( Storage::template make<big<fm_face>>( a, fm_face_room( n ) ) ),
          free( Storage::template make<little<uint32>>( a, fm_face_room( n ) ) ),
          visible( Storage::template make<little<uint32>>( a, fm_face_room( n ) ) ),
          horizon( Storage::template make<little<fm_edge>>( a, fm_edge_room( n ) ) ),
          stack( Storage::template make<little<fm_frame>>( a, fm_face_room( n ) ) ),
          rim( Storage::template make<little<fm_rim>>( a, fm_edge_room( n ) ) ),
          cone( Storage::template make<little<uint32>>( a, fm_edge_room( n ) ) ),
          seen_at( Storage::template make<big<uint32>>( a, n ) ),
          fan_normals( Storage::template make<little<vec3>>( a, fm_edge_room( n ) ) ),
          fan_offsets( Storage::template make<little<fp64>>( a, fm_edge_room( n ) ) ), search( 0 ),
          born( 0 ), eps( 0 ), outside( 0 ) {}

        fp64 distance( uint32 f, const vec3 &p ) const {
          return dot( faces[f].normal, p ) - faces[f].offset;
        }

        void add_point( const vec3 &p ) {
          points.push( p );
          seen_at.push( 0 );
        }

        uint32 add_face( uint32 a, uint32 b, uint32 c ) {
          const vec3 n      = cross( points[b] - points[a], points[c] - points[a] );
          const fp64 l      = len( n );
          const vec3 normal = l > 0 ? n / l : vec3( 0, 0, 0 );
          return add_face( a, b, c, normal, dot( normal, points[a] ) );
        }

        // A face whose plane is known (batch::fan_planes gives add_face's bits).
        uint32 add_face( uint32 a, uint32 b, uint32 c, const vec3 &normal, fp64 offset ) {
          // Written in its slot, not built aside and copied (the record is about 100 bytes).
          uint32 slot;
          if( free.count > 0 ) {
            slot = *free.last();
            free.pop();
          } else {
            slot = uint32( faces.count );
            faces.push();
          }
          fm_face &f = faces[slot];
          f.normal   = normal;
          f.offset   = offset;
          f.v[0]     = a;
          f.v[1]     = b;
          f.v[2]     = c;
          f.n[0] = f.n[1] = f.n[2] = qh_none;
          f.bucket                 = nullptr;
          f.bucket_count           = 0;
          f.eye                    = qh_none;
          f.mark                   = 0;
          f.born                   = born++;
          f.alive                  = true;
          return slot;
        }

        // Which edge of face f borders face g.
        uint32 edge_to( uint32 f, uint32 g ) const {
          const fm_face &x = faces[f];
          return x.n[0] == g ? 0 : ( x.n[1] == g ? 1 : 2 );
        }

        // Whether the fan face over edge e of face f, to the eye, would fold over the face g
        // beyond that edge: its normal turned against g's, or g's third corner more than eps
        // above it. Asked only when the eye is within rounding of g's plane, where the fan face
        // lies almost in it.
        bool folds( uint32 f, uint32 e, uint32 g, const vec3 &eye ) const {
          const fm_face &x = faces[f];
          const fm_face &y = faces[g];
          const uint32   a = x.v[e];
          const uint32   b = x.v[( e + 1 ) % 3];
          const uint32   c =
            y.v[0] != a && y.v[0] != b ? y.v[0] : ( y.v[1] != a && y.v[1] != b ? y.v[1] : y.v[2] );
          const vec3 n = cross( points[b] - points[a], eye - points[a] );
          return dot( n, y.normal ) < 0 || dot( n, points[c] - points[a] ) > eps * len( n );
        }

        // Finds the faces that the point `eye` sees, starting from `start` (which must see it),
        // and the horizon around them: the edges between a face it sees and one it doesn't, as a
        // closed loop, each edge's end the next one's start. A face within rounding of the eye's
        // plane (64 eps) that a fan face would lie turned over on goes with the seen ones: that is
        // decided per face once the horizon is known, and the search run again (rare).
        // False when the mesh is broken.
        bool find_horizon( uint32 start, const vec3 &eye ) {
          forced_count = 0;
          for( ;; ) {
            search_from( start, eye );
            bool more = false;
            for( usize i = 0; i < horizon.count && forced_count < fm_forced_room; ++i ) {
              const fm_edge &he = horizon[i];
              const uint32   g  = faces[he.face].n[he.e];
              if(
                faces[g].mark != search && distance( g, eye ) > -64 * eps &&
                folds( he.face, he.e, g, eye )
              ) {
                faces[g].mark          = search; // listed once
                forced[forced_count++] = g;
                more                   = true;
              }
            }
            if( !more ) {
              more = force_islands();
            }
            if( !more ) {
              return !broken;
            }
          }
        }

        // The horizon is one simple loop unless rounding left faces the eye doesn't see inside
        // the ones it sees, an island (impossible exactly: both sides of the horizon are one
        // piece each). The search's order then splices the island's loop in where it touches,
        // so a vertex starts two edges: the faces beyond the shorter stretch between them go
        // with the seen ones. True if any did. Else `broken` says whether the horizon still isn't
        // one simple loop: an island that touches nowhere is a jump from one edge to the next.
        bool force_islands() {
          const usize h = horizon.count;
          usize       i = 0, j = h;
          broken        = h < 3;
          uint32 end    = h > 0 ? end_of( horizon[h - 1] ) : 0;
          for( usize k = 0; k < h; ++k ) {
            const uint32 v = start_of( horizon[k] );
            broken         = broken || v != end;
            end            = end_of( horizon[k] );
            if( seen_at[v] == search ) {
              j = k;
              break;
            }
            seen_at[v] = search;
          }
          if( j == h ) {
            return false;
          }
          broken         = true;
          const uint32 v = start_of( horizon[j] );
          while( start_of( horizon[i] ) != v ) {
            ++i;
          }
          // Edges i .. j - 1 are one stretch, the rest the other.
          const bool inner = 2 * ( j - i ) <= h;
          bool       more  = false;
          for( usize k = 0; k < h && forced_count < fm_forced_room; ++k ) {
            const bool in_stretch = k >= i && k < j;
            if( in_stretch != inner ) {
              continue;
            }
            const uint32 g = faces[horizon[k].face].n[horizon[k].e];
            if( faces[g].mark != search ) {
              faces[g].mark          = search;
              forced[forced_count++] = g;
              more                   = true;
            }
          }
          return more;
        }

        uint32 start_of( const fm_edge &x ) const { return faces[x.face].v[x.e]; }
        uint32 end_of( const fm_edge &x ) const { return faces[x.face].v[( x.e + 1 ) % 3]; }

        bool is_forced( uint32 g ) const {
          for( uint32 i = 0; i < forced_count; ++i ) {
            if( forced[i] == g ) {
              return true;
            }
          }
          return false;
        }

        // One depth-first search over the faces, crossing each edge the way the faces are wound.
        void search_from( uint32 start, const vec3 &eye ) {
          ++search;
          visible.clear();
          horizon.clear();
          stack.clear();
          faces[start].mark = search;
          visible.push( start );
          stack.push( fm_frame{ start, 0, 0, 3 } );
          while( stack.count > 0 ) {
            fm_frame &top = *stack.last();
            if( top.done == top.count ) {
              stack.pop();
              continue;
            }
            uint32 f = top.face;
            uint32 e = ( top.first + top.done ) % 3;
            top.done += 1;
            uint32 g = faces[f].n[e];
            if( faces[g].mark == search ) {
              continue;
            }
            const fp64 d = distance( g, eye );
            if( d > eps || ( forced_count > 0 && is_forced( g ) ) ) {
              faces[g].mark = search;
              visible.push( g );
              stack.push( fm_frame{ g, ( edge_to( g, f ) + 1 ) % 3, 0, 2 } );
            } else {
              horizon.push( fm_edge{ f, e } );
            }
          }
        }

        // Replaces the visible faces with a fan of new faces from the horizon to vertex `eye`, in
        // horizon order, listed in `cone`. The visible faces die first and their slots are
        // reused, so everything the fan needs from them is read before.
        void add_cone( uint32 eye ) {
          rim.clear();
          for( usize i = 0; i < horizon.count; ++i ) {
            const fm_edge &he = horizon[i];
            const fm_face &f  = faces[he.face];
            const uint32   g  = f.n[he.e];
            rim.push( fm_rim{ f.v[he.e], f.v[( he.e + 1 ) % 3], g, edge_to( g, he.face ) } );
          }
          for( usize i = 0; i < visible.count; ++i ) {
            faces[visible[i]].alive = false;
            free.push( visible[i] );
          }
          cone.clear();
          const usize h = rim.count;
          if constexpr( Storage::flat ) {
            // The fan's planes lanes at a time, from the rim's edges and the points in place. The
            // rim is padded by repeating its last edge (fm_edge_room has room for the padding).
            static_assert(
              sizeof( fm_rim ) == 4 * sizeof( uint32 ), "each rim record starts with its edge"
            );
            for( usize k = 0; k < batch::pad - 1; ++k ) {
              rim.data[h + k] = rim.data[h - 1];
            }
            batch::fan_planes(
              points.data, &rim.data[0].a, 4, eye, h, fan_normals.data, fan_offsets.data
            );
            for( usize i = 0; i < h; ++i ) {
              const fm_rim &r = rim[i];
              const uint32 nf = add_face( r.a, r.b, eye, fan_normals.data[i], fan_offsets.data[i] );
              faces[nf].n[0]  = r.g;
              faces[r.g].n[r.ge] = nf;
              cone.push( nf );
            }
          } else {
            for( usize i = 0; i < h; ++i ) {
              const fm_rim &r    = rim[i];
              const uint32  nf   = add_face( r.a, r.b, eye );
              faces[nf].n[0]     = r.g;
              faces[r.g].n[r.ge] = nf;
              cone.push( nf );
            }
          }
          // Each fan face's neighbours along the fan, the previous and next carried along (two
          // divisions by h per face, as % h, cost more than the rest of this loop).
          uint32 prev = cone[h - 1];
          for( usize i = 0; i < h; ++i ) {
            const uint32 nf = cone[i];
            faces[nf].n[1]  = cone[i + 1 < h ? i + 1 : 0];
            faces[nf].n[2]  = prev;
            prev            = nf;
          }
        }
      };

      // The mesh with the library's block sizes.
      template <usize Large, usize Small>
      using fm_mesh_sized = fm_mesh_of<fm_blocks<Large, Small>>;
      using fm_mesh       = fm_mesh_sized<4096, 1024>;

      // ---- Small helpers ----------------------------------------------------------------------

      // The normal of the plane through a, b and c, where a to b is the longest of the three
      // sides (the first tetrahedron's furthest pair): the cross product of a to b with only
      // the part of a to c across it. Rounding then turns the normal about the line a b, along
      // which the points span least on a needle, rather than tilting it towards that line;
      // cross( b - a, c - a ) of two nearly parallel sides tilts it by about eps over their sine.
      inline vec3 qh_plane_normal( const vec3 &a, const vec3 &b, const vec3 &c ) {
        const vec3 u = norm( b - a );
        const vec3 w = c - a;
        return norm( cross( u, w - u * dot( w, u ) ) );
      }

      // Distance from p to the line through a with direction u (length 1).
      inline fp64 qh_line_distance( const vec3 &p, const vec3 &a, const vec3 &u ) {
        vec3 d = p - a;
        return len( d - u * dot( d, u ) );
      }

      // Indices by ( u[i], v[i] ), then index.
      struct qh_by_uv {
        const fp64 *u, *v;

        bool before( uint32 a, uint32 b ) const {
          if( u[a] != u[b] ) {
            return u[a] < u[b];
          }
          if( v[a] != v[b] ) {
            return v[a] < v[b];
          }
          return a < b;
        }
      };

      // How well a face's three corners define its plane: twice its area over its longest edge
      // squared, the sine of its smallest angle or more (0 for a sliver).
      template <typename Mesh> inline fp64 qh_shape( const Mesh &m, const vec3 *points, uint32 f ) {
        const vec3 a = points[m.faces[f].v[0]], b = points[m.faces[f].v[1]],
                   c = points[m.faces[f].v[2]];
        const fp64 e =
          fmax( dot( b - a, b - a ), fmax( dot( c - b, c - b ), dot( a - c, a - c ) ) );
        return e > 0 ? len( cross( b - a, c - a ) ) / e : 0;
      }

      // ---- The result, before it is written out -----------------------------------------------

      // Polygons over input point indices, in scratch memory.
      // Flat arrays sized up front: at most `faces` polygons and `corners` corners in all.
      struct qh_polys {
        col::fixed_array<uint32> first; // polygon k: verts[first[k] .. first[k + 1])
        col::fixed_array<uint32> verts;
        col::fixed_array<vec3>   normals;

        qh_polys( mem::arena_ref a, usize faces, usize corners )
        : first( a, faces + 1 ), verts( a, corners ), normals( a, faces ) {
          first.push( 0 );
        }

        void close( const vec3 &normal ) {
          first.push( uint32( verts.count ) );
          normals.push( normal );
        }

        usize count() const { return normals.count; }
      };

      // A built hull before it is stored: the form every builder family hands on and every
      // storage layout is converted from (plan: one family's structure, many layouts). Its
      // vertices are the input points the faces use, in input order, moved onto the centroid;
      // its faces are polygons, corners counter-clockwise round their outward normals. A flat
      // hull has its polygon twice (both sides), a segment and a point no faces. All of it lies
      // in the scratch arena it was made in.
      struct hull_form {
        const fp64   *x; // padded_count each, the padding repeating vertex 0
        const fp64   *y;
        const fp64   *z;
        const uint32 *input;      // vertex_count: each vertex's index in the input
        const vec3   *normals;    // face_count, outward, length 1
        const uint32 *face_first; // face_count + 1: face f's corners are
        const uint32 *corners;    // corners[face_first[f] .. face_first[f + 1]), vertex indices
        uint32        vertex_count;
        uint32        padded_count;
        uint32        face_count;
        uint32        dimension; // 3 a solid, 2 flat, 1 a segment, 0 a point
        fp64          volume;
        vec3          centroid;
      };

      // Where a build writes: the arena, and which hull it writes there. The full hull
      // (convex_hull, make_convex_hull) keeps the face lists and their planes; the lean one
      // (hull_data, make_hull_data) keeps only what a shape reads, simplified within
      // `tolerance` (make_hull_data's; the full hull ignores it).
      struct qh_target {
        mem::arena_ref arena;
        bool           full;
        fp64           tolerance     = 0;
        uint32         vertex_limit  = 0; // the count budget of a solid (quickhull_options), 0 none
        uint32         face_limit    = 0; // in triangles of the build
        bool           form_only     = false; // stop at the shared form, in scratch (hull_form)
        bool           coplanar_list = false; // quickhull_options::coplanar_list
        fp64           margin        = 1;     // times the rounding that the build allows for
      };

      // A build's result: the hull it was asked for, the other one null.
      struct qh_result {
        const convex_hull *full;
        const hull_data   *lean;
        bool               budget_reached = false; // the count budget ended the build
        hull_form          form           = {};    // the shared form, in scratch
        bool             unclosed       = false; // the faces didn't close, and nothing is written
      };

      // ---- The shared form and its converters -------------------------------------------------

      // Quickhull's polygons (corners as input indices) as the shared form: the vertices the
      // polygons use, or `extra` when there are none (a segment's ends, a point).
      inline hull_form qh_form(
        const vec3 *points, usize n, const qh_polys &polys, const uint32 *extra,
        usize extra_count, uint32 dimension, fp64 volume, const vec3 &centroid,
        mem::arena_ref scratch
      ) {
        uint32 *remap = scratch.push_array<uint32>( n );
        for( usize i = 0; i < n; ++i ) {
          remap[i] = qh_none;
        }
        for( usize i = 0; i < polys.verts.count; ++i ) {
          remap[polys.verts[i]] = 0;
        }
        for( usize i = 0; i < extra_count; ++i ) {
          remap[extra[i]] = 0;
        }
        uint32 nv = 0;
        for( usize i = 0; i < n; ++i ) {
          if( remap[i] != qh_none ) {
            remap[i] = nv++;
          }
        }
        const uint32 padded = ( nv + 3 ) & ~uint32( 3 );
        fp64        *x      = scratch.push_array<fp64>( padded );
        fp64        *y      = scratch.push_array<fp64>( padded );
        fp64        *z      = scratch.push_array<fp64>( padded );
        uint32      *input  = scratch.push_array<uint32>( nv );
        for( usize i = 0; i < n; ++i ) {
          if( remap[i] != qh_none ) {
            const vec3 p    = points[i] - centroid;
            x[remap[i]]     = p.x;
            y[remap[i]]     = p.y;
            z[remap[i]]     = p.z;
            input[remap[i]] = uint32( i );
          }
        }
        for( uint32 i = nv; i < padded; ++i ) {
          x[i] = x[0];
          y[i] = y[0];
          z[i] = z[0];
        }
        const uint32 nf      = uint32( polys.count() );
        uint32      *ffirst  = scratch.push_array<uint32>( nf + 1 );
        uint32      *corners = scratch.push_array<uint32>( polys.verts.count );
        vec3        *normals = scratch.push_array<vec3>( nf );
        for( usize i = 0; i < polys.verts.count; ++i ) {
          corners[i] = remap[polys.verts[i]];
        }
        for( uint32 f = 0; f <= nf; ++f ) {
          ffirst[f] = polys.first[f];
        }
        for( uint32 f = 0; f < nf; ++f ) {
          normals[f] = polys.normals[f];
        }
        return hull_form{ x,  y,      z,  input,     normals, ffirst,  corners,
                          nv, padded, nf, dimension, volume,  centroid };
      }

      inline uint32 *hull_form_twins( const hull_form &h, mem::arena_ref scratch ) {
        return hull_corner_twins( h.face_first, h.corners, h.face_count, h.vertex_count, scratch );
      }

      // ---- Area and mean width ------------------------------------------------------------------

      // A hull rounded by r has the volume V + A r + 2 pi w r^2 + 4/3 pi r^3 (Steiner's formula):
      // V its volume, A its surface area and w its mean width, the average over all directions of
      // its width between two support planes. For a polytope 2 pi w is the volume coefficient of
      // the wedges the rounding puts along its edges, half the sum over the edges of length times
      // the angle between the two faces' normals.

      // 32 directions spread evenly over the upper half of the sphere (Fibonacci points), which
      // with their opposites spread evenly over the whole of it, none on an axis or a diagonal:
      // equal weights then estimate the mean width within 2.2% on boxes and plates and 1.1% on
      // cubes at any rotation, within 0.1% on rounded hulls (2026-12-20, numerically).
      constexpr uint32 hull_width_directions                           = 32;
      constexpr fp64   hull_width_direction[3 * hull_width_directions] = {
        0.063808712703682074,  -0.16411674977923171,  0.984375,
        -0.27134569813949994,  0.1338814642741383,    0.953125,
        0.37204393259659108,   0.1083041854826636,    0.921875,
        -0.23609053141103661,  -0.38864941831045413,  0.890625,
        -0.099452793214542798, 0.5015812509422829,    0.859375,
        0.45180010151727718,   -0.33179158012821552,  0.828125,
        -0.60061108626961512,  -0.065242297821528156, 0.796875,
        0.4246400102205648,    0.48321757117770309,   0.765625,
        0.014025106917771066,  -0.67859903901416274,  0.734375,
        -0.49104996467250578,  0.51428121351078993,   0.703125,
        0.73900906341003292,   -0.049493318466496468, 0.671875,
        -0.5995855814426192,   -0.47968400004702705,  0.640625,
        0.12194313936463708,   0.78344877314148409,   0.609375,
        0.45207467558817471,   -0.67926428734833888,  0.578125,
        -0.81282887535652726,  0.2005915096948101,    0.546875,
        0.75205602617697731,   0.41053939258723227,   0.515625,
        -0.28306625928882001,  -0.82780091340082163,  0.484375,
        -0.35709137337312902,  0.81680076238792321,   0.453125,
        0.82895281127103682,   -0.36723115480694823,  0.421875,
        -0.87247527934787528,  -0.29359665580835004,  0.390625,
        0.45112649883473616,   0.8169054360353547,    0.359375,
        0.22185204734195418,   -0.91821329410174812,  0.328125,
        -0.79236270828233601,  0.53294143477354217,   0.296875,
        0.95331822861485838,   0.14362351606066689,   0.265625,
        -0.61100286783512969,  -0.756137457657169,    0.234375,
        -0.060663103221904893, 0.97727182619908182,   0.203125,
        0.70916346413694209,   -0.68377347528863097,  0.171875,
        -0.98973996652746477,  0.025286518803760413,  0.140625,
        0.74985471531835701,   0.65249905386124951,   0.109375,
        -0.11249484107422018,  -0.99057629444010309,  0.078125,
        -0.58732525095615395,  0.8079924405365998,    0.046875,
        0.97982397370022167,   -0.19925069620281746,  0.015625,
      };

      // A solid's mean width estimated from its vertices: the mean of its widths along the 32
      // directions, in one pass over the vertices that keeps each direction's highest and lowest
      // value (the inner loop over the directions vectorises). The builds store it;
      // refine_mean_width (hull.h) replaces it with the exact value.
      inline fp64 hull_mean_width_estimate(
        const fp64 *x, const fp64 *y, const fp64 *z, uint32 n
      ) {
        constexpr uint32 m = hull_width_directions;
        fp64             dx[m], dy[m], dz[m], high[m], low[m];
        for( uint32 k = 0; k < m; ++k ) {
          dx[k]   = hull_width_direction[3 * k];
          dy[k]   = hull_width_direction[3 * k + 1];
          dz[k]   = hull_width_direction[3 * k + 2];
          high[k] = ( x[0] * dx[k] + y[0] * dy[k] ) + z[0] * dz[k];
          low[k]  = high[k];
        }
        for( uint32 i = 1; i < n; ++i ) {
          const fp64 px = x[i], py = y[i], pz = z[i];
          for( uint32 k = 0; k < m; ++k ) {
            const fp64 h = ( px * dx[k] + py * dy[k] ) + pz * dz[k];
            high[k]      = h > high[k] ? h : high[k];
            low[k]       = h < low[k] ? h : low[k];
          }
        }
        fp64 sum = 0;
        for( uint32 k = 0; k < m; ++k ) {
          sum += high[k] - low[k];
        }
        return sum / m;
      }

      // A solid's exact mean width from its faces: face f's corners are
      // corners[face_first[f] .. face_first[f + 1]), counter-clockwise round its outward normal (
      // nx[f], ny[f], nz[f] ). Each edge is two corners, one in each face (hull_corner_twins), and
      // is counted at the lower one; faces in one plane (a split face's pieces) meet at an angle of
      // 0. Its scratch is popped before it returns.
      inline fp64 hull_faces_mean_width(
        const fp64 *x, const fp64 *y, const fp64 *z, uint32 vertices, const uint32 *face_first,
        const uint32 *corners, uint32 faces, const fp64 *nx, const fp64 *ny, const fp64 *nz,
        mem::arena_ref scratch
      ) {
        const usize mark = scratch.pos();
        const uint32     *twin = hull_corner_twins( face_first, corners, faces, vertices, scratch );
        uint32           *face = scratch.push_array<uint32>( face_first[faces] );
        for( uint32 f = 0; f < faces; ++f ) {
          for( uint32 k = face_first[f]; k < face_first[f + 1]; ++k ) {
            face[k] = f;
          }
        }
        fp64 sum = 0;
        for( uint32 f = 0; f < faces; ++f ) {
          const uint32 b = face_first[f], e = face_first[f + 1];
          const vec3   n( nx[f], ny[f], nz[f] );
          for( uint32 k = b; k < e; ++k ) {
            if( twin[k] == qh_none || twin[k] < k ) {
              continue;
            }
            const uint32 u = corners[k], v = corners[k + 1 < e ? k + 1 : b], g = face[twin[k]];
            const vec3   m( nx[g], ny[g], nz[g] );
            const vec3   l( x[v] - x[u], y[v] - y[u], z[v] - z[u] );
            sum += len( l ) * styx::atan2( len( cross( n, m ) ), dot( n, m ) );
          }
        }
        scratch.pop( scratch.pos() - mark );
        return sum / ( 4 * pi ); // ( sum / 2 ) / ( 2 pi )
      }

      // The form's surface area (both sides of a flat hull) and mean width, which every writer
      // stores. A solid's area is its polygons' areas summed and its mean width the estimate
      // above; a flat hull's mean width is a quarter of its perimeter and a segment's half its
      // length, both exact. With them a solid's second moments (hull_data::solid and surface).
      // Computed in fp64 from the form before any face is split, so every layout and precision
      // stores the same values.
      struct hull_measured {
        fp64           area, mean_width;
        second_moments solid, surface;
      };

      // A solid's, from a fan of triangles over each face, each with the tetrahedron it makes with
      // the origin. A triangle's second moments are its area over 12 times the sum of p p^T over
      // its corners and their sum, a tetrahedron's its volume over 20 times the same sum.
      inline hull_measured hull_solid_measure( const hull_form &h ) {
        body_moments solid = no_moments(), surface = no_moments();
        for( uint32 f = 0; f < h.face_count; ++f ) {
          const uint32 b = h.face_first[f], e = h.face_first[f + 1];
          const vec3   n = h.normals[f];
          const vec3   p0( h.x[h.corners[b]], h.y[h.corners[b]], h.z[h.corners[b]] );
          for( uint32 k = b + 1; k + 1 < e; ++k ) {
            const uint32 u = h.corners[k], v = h.corners[k + 1];
            const vec3   p1( h.x[u], h.y[u], h.z[u] ), p2( h.x[v], h.y[v], h.z[v] );
            const vec3   s     = p0 + p1 + p2;
            const fp64   twice = dot( cross( p1 - p0, p2 - p0 ), n );
            body_moments sum   = no_moments();
            add_outer( sum, p0, p0, 1 );
            add_outer( sum, p1, p1, 1 );
            add_outer( sum, p2, p2, 1 );
            add_outer( sum, s, s, 1 );
            surface.volume += twice;
            add_second( surface, sum, twice / 24 );
            add_second( solid, sum, dot( p0, cross( p1, p2 ) ) / 120 );
          }
        }
        return hull_measured{ surface.volume / 2,
                              hull_mean_width_estimate( h.x, h.y, h.z, h.vertex_count ),
                              second_of( solid ), second_of( surface ) };
      }

      inline hull_measured hull_form_measure( const hull_form &h ) {
        if( h.dimension == 3 ) {
          return hull_solid_measure( h );
        }
        const second_moments none{ 0, 0, 0, 0, 0, 0 };
        if( h.dimension == 1 ) {
          const vec3 d( h.x[1] - h.x[0], h.y[1] - h.y[0], h.z[1] - h.z[0] );
          return { 0, len( d ) / 2, none, none };
        }
        if( h.face_count == 0 ) {
          return { 0, 0, none, none };
        }
        fp64 area = 0;
        for( uint32 f = 0; f < h.face_count; ++f ) {
          const uint32 b = h.face_first[f], e = h.face_first[f + 1];
          const vec3   n = h.normals[f];
          const vec3   p0( h.x[h.corners[b]], h.y[h.corners[b]], h.z[h.corners[b]] );
          for( uint32 k = b + 1; k + 1 < e; ++k ) {
            const uint32 u = h.corners[k], v = h.corners[k + 1];
            area += dot(
              cross( vec3( h.x[u], h.y[u], h.z[u] ) - p0, vec3( h.x[v], h.y[v], h.z[v] ) - p0 ), n
            );
          }
        }
        fp64         perimeter = 0;
        const uint32 b = h.face_first[0], e = h.face_first[1];
        for( uint32 k = b; k < e; ++k ) {
          const uint32 u = h.corners[k], v = h.corners[k + 1 < e ? k + 1 : b];
          perimeter += len( vec3( h.x[v] - h.x[u], h.y[v] - h.y[u], h.z[v] - h.z[u] ) );
        }
        return { area / 2, perimeter / 4, none, none };
      }

      // Each vertex's neighbours along the edges, into out. Full (face order): each directed edge
      // a -> b of a face gives a its neighbour b (a closed hull has every edge in two faces, once
      // each way). Walked (the lean hull's, in turn round each vertex, since its faces are
      // walked): a face with corners a, v, c (in its order) gives v the pair a -> c, and v's pairs
      // chain into one cycle, so that c comes right after a; after the edge u -> v comes v's
      // neighbour after u. A flat hull's vertices have their two polygon neighbours (either order
      // walks: after one comes the other), from its first face, and a segment's two ends are
      // each other's neighbours.
      struct hull_neighbours {
        uint32 *first;
        uint32 *neighbours;
        bool    rings; // walked: whether each vertex's neighbours made one ring, each in it once
      };

      inline hull_neighbours hull_form_neighbours(
        const hull_form &h, bool walked, mem::arena_ref out, mem::arena_ref scratch
      ) {
        const uint32  nv        = h.vertex_count;
        const uint32  nf        = h.face_count;
        const uint32  dimension = h.dimension;
        const uint32 *ffirst    = h.face_first;
        const uint32 *fverts    = h.corners;
        uint32       *vfirst    = out.push_array_zeroed<uint32>( nv + 1 );
        uint32        scan      = dimension == 2 ? 1 : nf;
        for( uint32 f = 0; f < scan; ++f ) {
          for( uint32 k = ffirst[f]; k < ffirst[f + 1]; ++k ) {
            vfirst[fverts[k] + 1] += dimension == 2 ? 2 : 1;
          }
        }
        if( dimension == 1 ) {
          vfirst[1] = 1;
          vfirst[2] = 1;
        }
        for( uint32 v = 0; v < nv; ++v ) {
          vfirst[v + 1] += vfirst[v];
        }
        uint32 *vn    = out.push_array<uint32>( vfirst[nv] );
        uint32 *fill  = scratch.push_array<uint32>( nv + 1 );
        bool    rings = true;
        for( uint32 v = 0; v <= nv; ++v ) {
          fill[v] = vfirst[v];
        }
        if( dimension == 3 && walked ) {
          // Each slot gets a corner's pair (in vn, out in `after`); then each vertex's pairs
          // chain through `next`, indexed by neighbour (only this vertex's entries are read), so
          // a vertex of high degree (a cone's apex) costs no more than its pairs. (A search among
          // the pairs instead, for the usual six, was slower: its branches mispredict.)
          uint32 *after = scratch.push_array<uint32>( vfirst[nv] );
          uint32 *next  = scratch.push_array<uint32>( nv );
          for( uint32 f = 0; f < nf; ++f ) {
            uint32 b = ffirst[f], e = ffirst[f + 1];
            for( uint32 k = b; k < e; ++k ) {
              uint32 v = fverts[k];
              uint32 s = fill[v]++;
              vn[s]    = fverts[k == b ? e - 1 : k - 1];
              after[s] = fverts[k + 1 < e ? k + 1 : b];
            }
          }
          for( uint32 v = 0; v < nv; ++v ) {
            uint32 b = vfirst[v], e = vfirst[v + 1];
            for( uint32 k = b; k < e; ++k ) {
              next[vn[k]] = after[k];
            }
            const uint32 start = vn[b];
            uint32       cur   = start;
            uint32       back  = 0; // how often the walk came back to its start
            for( uint32 k = b; k < e; ++k ) {
              vn[k] = cur;
              cur   = next[cur];
              back += cur == start ? 1 : 0;
            }
            rings = rings && back == 1 && cur == start;
          }
        } else {
          for( uint32 f = 0; f < scan; ++f ) {
            uint32 b = ffirst[f], e = ffirst[f + 1];
            for( uint32 k = b; k < e; ++k ) {
              uint32 a      = fverts[k];
              uint32 c      = fverts[k + 1 < e ? k + 1 : b];
              vn[fill[a]++] = c;
              if( dimension == 2 ) {
                vn[fill[c]++] = a;
              }
            }
          }
        }
        if( dimension == 1 ) {
          vn[0] = 1;
          vn[1] = 0;
        }
        return hull_neighbours{ vfirst, vn, rings };
      }

      // Each face's gap (hull_data's face_gap) into out. The nearest corner to a face's plane is a
      // neighbour of one of the face's corners: on a convex hull every corner off the plane has a
      // neighbour nearer to it. nb: the form's neighbours, in any order. Their coordinates are
      // first gathered in blocks of four per vertex (four x, four y, four z, the last neighbour
      // repeated to fill the last block), so the faces read them in order and four at a time;
      // reading them through the indices took up to twice as long.
      //
      // Every face at a vertex reads all its neighbours, so a cone's tip would cost the square of
      // them. A face with a corner of more than hull_gap_neighbours gets 0 instead: many faces
      // round one corner are mostly narrow and near each other's planes, and too small a gap is
      // the safe way to be wrong (such a face gives its cap, which is slower but holds).
      constexpr uint32 hull_gap_neighbours = 32;

      inline const fp32 *hull_form_gaps(
        const hull_form &h, const hull_neighbours &nb, fp64 mean_width, mem::arena_ref out,
        mem::arena_ref scratch
      ) {
        fp32 *gap = out.push_array<fp32>( h.face_count );
        if( h.dimension != 3 ) {
          for( uint32 f = 0; f < h.face_count; ++f ) {
            gap[f] = FLT_MAX;
          }
          return gap;
        }
        const usize mark  = scratch.pos();
        uint32     *block = scratch.push_array<uint32>( h.vertex_count + 1 );
        block[0]          = 0;
        for( uint32 v = 0; v < h.vertex_count; ++v ) {
          const uint32 count = nb.first[v + 1] - nb.first[v];
          block[v + 1]       = block[v] + ( count > hull_gap_neighbours ? 0 : ( count + 3 ) / 4 );
        }
        const uint32 blocks = block[h.vertex_count];
        fp64        *at     = scratch.push_array<fp64>( 12 * usize( blocks ) );
        uint32      *id     = scratch.push_array<uint32>( 4 * usize( blocks ) );
        for( uint32 v = 0; v < h.vertex_count; ++v ) {
          uint32       from = nb.first[v];
          const uint32 last = nb.first[v + 1] - 1;
          for( uint32 b = block[v]; b < block[v + 1]; ++b ) {
            for( uint32 i = 0; i < 4; ++i ) {
              const uint32 u     = nb.neighbours[from];
              from               = from < last ? from + 1 : last;
              at[12 * b + i]     = h.x[u];
              at[12 * b + 4 + i] = h.y[u];
              at[12 * b + 8 + i] = h.z[u];
              id[4 * b + i]      = u;
            }
          }
        }
        for( uint32 f = 0; f < h.face_count; ++f ) {
          const uint32 first = h.face_first[f], end = h.face_first[f + 1];
          const vec3   n       = h.normals[f];
          fp64         on      = -DBL_MAX;
          fp64         off[4]  = { -DBL_MAX, -DBL_MAX, -DBL_MAX, -DBL_MAX };
          bool         crowded = false;
          uint32       before  = h.corners[end - 1];
          for( uint32 k = first; k < end && !crowded; ++k ) {
            const uint32 v     = h.corners[k];
            crowded            = block[v] == block[v + 1]; // left out above
            const uint32 after = h.corners[k + 1 < end ? k + 1 : first];
            const fp64   d     = n.x * h.x[v] + n.y * h.y[v] + n.z * h.z[v];
            on                 = d > on ? d : on;
            for( uint32 b = block[v]; b < block[v + 1]; ++b ) {
              const fp64   *c = at + 12 * b;
              const uint32 *u = id + 4 * b;
              for( uint32 i = 0; i < 4; ++i ) {
                const fp64 e   = n.x * c[i] + n.y * c[4 + i] + n.z * c[8 + i];
                const bool own = ( u[i] == before ) | ( u[i] == after );
                const fp64 w   = own ? -DBL_MAX : e;
                off[i]         = w > off[i] ? w : off[i];
              }
            }
            before = v;
          }
          const fp64 top =
            std::fmax( std::fmax( off[0], off[1] ), std::fmax( off[2], off[3] ) );
          const fp64 below = ( on - top ) / mean_width;
          if( crowded || below < 0 ) {
            gap[f] = 0;
          } else {
            gap[f] = below < FLT_MAX ? fp32( below ) : FLT_MAX;
          }
        }
        scratch.pop( scratch.pos() - mark );
        return gap;
      }

      inline const fp32 *hull_copy_gaps( const fp32 *gap, uint32 face_count, mem::arena_ref out ) {
        return gap != nullptr ? out.push_array<fp32>( gap, face_count ) : nullptr;
      }

      // The form's vertices and normals, copied to out.
      struct hull_copied {
        fp64 *x;
        fp64 *y;
        fp64 *z;
        vec3 *normals;
      };

      inline hull_copied hull_form_copy( const hull_form &h, mem::arena_ref out ) {
        hull_copied c;
        c.x = out.push_array<fp64>( h.padded_count );
        c.y = out.push_array<fp64>( h.padded_count );
        c.z = out.push_array<fp64>( h.padded_count );
        mem::copy( c.x, h.x, sizeof( fp64 ) * h.padded_count );
        mem::copy( c.y, h.y, sizeof( fp64 ) * h.padded_count );
        mem::copy( c.z, h.z, sizeof( fp64 ) * h.padded_count );
        c.normals = out.push_array<vec3>( h.face_count );
        for( uint32 f = 0; f < h.face_count; ++f ) {
          c.normals[f] = h.normals[f];
        }
        return c;
      }

      // The full hull (convex_hull) from the form: its face lists, the planes through the
      // vertices (the corners' largest distance along the normal), the neighbours in face order.
      inline const convex_hull *hull_form_full(
        const hull_form &h, mem::arena_ref out, mem::arena_ref scratch
      ) {
        const hull_measured mz     = hull_form_measure( h );
        const hull_copied   c      = hull_form_copy( h, out );
        const uint32        nf     = h.face_count;
        uint32             *ffirst = out.push_array<uint32>( nf + 1 );
        uint32             *fverts = out.push_array<uint32>( h.face_first[nf] );
        mem::copy( ffirst, h.face_first, sizeof( uint32 ) * ( nf + 1 ) );
        mem::copy( fverts, h.corners, sizeof( uint32 ) * h.face_first[nf] );
        const hull_neighbours nb      = hull_form_neighbours( h, false, out, scratch );
        fp64                 *offsets = out.push_array<fp64>( nf );
        for( uint32 f = 0; f < nf; ++f ) {
          fp64 o = -DBL_MAX;
          for( uint32 k = ffirst[f]; k < ffirst[f + 1]; ++k ) {
            uint32 v = fverts[k];
            fp64   d = dot( c.normals[f], vec3( c.x[v], c.y[v], c.z[v] ) );
            o        = d > o ? d : o;
          }
          offsets[f] = o;
        }
        convex_hull *r       = out.push<convex_hull>();
        r->x                 = c.x;
        r->y                 = c.y;
        r->z                 = c.z;
        r->normals           = c.normals;
        r->offsets           = offsets;
        r->face_first        = ffirst;
        r->face_vertices     = fverts;
        r->vertex_first      = nb.first;
        r->vertex_neighbours = nb.neighbours;
        r->vertex_count      = h.vertex_count;
        r->padded_count      = h.padded_count;
        r->face_count        = nf;
        r->dimension         = h.dimension;
        r->volume            = h.volume;
        r->area              = mz.area;
        r->mean_width        = mz.mean_width;
        return r;
      }

      // ---- Split faces ------------------------------------------------------------------------

      // A face of many corners bends by the storage's rounding, and the climb can stop on it
      // short of the true support, by up to about the bend times the face's radius over its edge.
      // The lean hull splits each face of hull_split_from or more corners into pieces of up to
      // hull_piece_most corners, adding no vertex: one piece of corners spread evenly round the
      // face, then each arc of the rim between two of them, closed by their chord, the same way.
      // Each piece's own corners (all but its chord's ends) are then lowered, parents first,
      // along the face's -normal until they lie on or under the planes of the piece across the
      // chord, in steps of the storage's rounding (hull_lower_point); the float conversion lowers
      // them again in fp32. The surface is then convex at every chord, and the climb's chords
      // cross the face at every scale.
      //
      // Every piece keeps its whole face's normal, not its own plane's: the pieces of a face then
      // tie exactly in hull_feature's search, which takes the lowest index on a tie, so the
      // manifold gets the face's first piece, in the face's own place, and grows it into the
      // pieces across its chords where the other shape's feature reaches past them
      // (refine_feature). Nothing else reads a lean hull's normals but the debug mesh's shading.
      constexpr uint32 hull_split_from = 5;
      constexpr uint32 hull_piece_most = 4;

      // Pieces as corner rings, in the order made (parents first), each with the piece across its
      // chord (qh_none for a face's first piece).
      struct hull_pieces {
        uint32 *first; // count + 1
        uint32 *corners;
        uint32 *parent;
        uint32  count;
        uint32  used;
      };

      inline void hull_add_piece( hull_pieces &p, const uint32 *c, uint32 n, uint32 parent ) {
        p.first[p.count] = p.used;
        for( uint32 i = 0; i < n; ++i ) {
          p.corners[p.used++] = c[i];
        }
        p.parent[p.count] = parent;
        ++p.count;
        p.first[p.count] = p.used;
      }

      // The pieces of the polygon c[0 .. n). A whole face (closed) gets one piece of corners
      // spread evenly round it; an arc (open: c[0] to c[n - 1] along the rim, closed by their
      // chord) gets one with both chord ends first and last, so the chord is its last edge. Then
      // each arc between two of the piece's corners, the same way. A whole face comes as its ring
      // twice over, so its last arc is read in place like the others.
      inline void hull_split_polygon(
        const uint32 *c, uint32 n, bool closed, uint32 parent, hull_pieces &p
      ) {
        if( n <= hull_piece_most ) {
          hull_add_piece( p, c, n, parent );
          return;
        }
        const uint32 k = hull_piece_most;
        uint32       at[hull_piece_most + 1], top[hull_piece_most];
        for( uint32 i = 0; i < k; ++i ) {
          at[i]  = closed ? i * n / k : i * ( n - 1 ) / ( k - 1 );
          top[i] = c[at[i]];
        }
        at[k]             = n; // a closed ring comes doubled, so c[n] is c[0]
        const uint32 arcs = closed ? k : k - 1;
        const uint32 me   = p.count;
        hull_add_piece( p, top, k, parent );
        for( uint32 i = 0; i < arcs; ++i ) {
          const uint32 m = at[i + 1] - at[i] + 1; // the arc's corners with both ends
          if( m >= 3 ) {
            hull_split_polygon( c + at[i], m, false, me, p );
          }
        }
      }

      // A form with its big faces split: each kept face and each big face's first piece where the
      // face was, the other pieces from piece_first on, parents first. parent: for faces from
      // piece_first on, the face across its chord. Every piece has its whole face's normal.
      struct hull_split {
        hull_form     form;
        const uint32 *parent;
        const bool   *piece;       // face_count: split off a bigger face (a first piece too)
        uint32        piece_first; // 0 when nothing was split
      };

      inline hull_split hull_split_form( const hull_form &h, mem::arena_ref scratch ) {
        hull_split r = { h, nullptr, nullptr, 0 };
        if( h.dimension != 3 ) {
          return r;
        }
        const uint32 nf = h.face_count, nc = h.face_first[nf];
        uint32       nbig = 0;
        for( uint32 f = 0; f < nf; ++f ) {
          nbig += h.face_first[f + 1] - h.face_first[f] >= hull_split_from ? 1 : 0;
        }
        if( nbig == 0 ) {
          return r;
        }
        hull_pieces p =
          { scratch.push_array<uint32>( nc + 1 ), scratch.push_array<uint32>( 4 * nc ),
            scratch.push_array<uint32>( nc ), 0, 0 };
        uint32 *whole = scratch.push_array<uint32>( nc );     // each piece's face
        uint32 *ring2 = scratch.push_array<uint32>( 2 * nc ); // a face's ring, twice
        for( uint32 f = 0; f < nf; ++f ) {
          const uint32 b = h.face_first[f], n = h.face_first[f + 1] - b;
          if( n < hull_split_from ) {
            continue;
          }
          for( uint32 i = 0; i < n; ++i ) {
            ring2[i]     = h.corners[b + i];
            ring2[n + i] = h.corners[b + i];
          }
          const uint32 before = p.count;
          hull_split_polygon( ring2, n, true, qh_none, p );
          for( uint32 q = before; q < p.count; ++q ) {
            whole[q] = f;
          }
        }
        // Where each piece goes: a face's first piece in the face's place, the others in turn
        // from nf on.
        const uint32 f2   = nf - nbig + p.count;
        uint32      *at   = scratch.push_array<uint32>( p.count );
        uint32       next = nf;
        for( uint32 q = 0; q < p.count; ++q ) {
          at[q] = p.parent[q] == qh_none ? whole[q] : next++;
        }
        uint32 *count = scratch.push_array_zeroed<uint32>( f2 );
        uint32 *src   = scratch.push_array<uint32>( f2 ); // a kept face's own index, or a piece's
        bool   *piece = scratch.push_array<bool>( f2 );
        for( uint32 f = 0; f < nf; ++f ) {
          count[f] = h.face_first[f + 1] - h.face_first[f];
          src[f]   = f;
          piece[f] = false;
        }
        for( uint32 q = 0; q < p.count; ++q ) {
          count[at[q]] = p.first[q + 1] - p.first[q];
          src[at[q]]   = q;
          piece[at[q]] = true;
        }
        uint32 *ff     = scratch.push_array<uint32>( f2 + 1 );
        uint32 *parent = scratch.push_array<uint32>( f2 );
        vec3   *nm     = scratch.push_array<vec3>( f2 );
        ff[0]          = 0;
        for( uint32 f = 0; f < f2; ++f ) {
          ff[f + 1] = ff[f] + count[f];
        }
        uint32 *cor = scratch.push_array<uint32>( ff[f2] );
        for( uint32 f = 0; f < f2; ++f ) {
          const uint32 *c = piece[f] ? p.corners + p.first[src[f]] : h.corners + h.face_first[f];
          for( uint32 i = 0; i < count[f]; ++i ) {
            cor[ff[f] + i] = c[i];
          }
          parent[f] = piece[f] && p.parent[src[f]] != qh_none ? at[p.parent[src[f]]] : qh_none;
          nm[f]     = h.normals[piece[f] ? whole[src[f]] : f];
        }
        r.form.normals    = nm;
        r.form.face_first = ff;
        r.form.corners    = cor;
        r.form.face_count = f2;
        r.parent          = parent;
        r.piece           = piece;
        r.piece_first     = nf;
        return r;
      }

      // One step of the storage's rounding from v, down (towards -inf) or up.
      // (std::nextafter on the bits: a finite value's neighbour is one unit away in its bits,
      // up in magnitude away from 0; 0's are the smallest subnormals.)
      inline fp64 hull_round_step( fp64 v, bool down, bool to_fp32 ) {
        if( to_fp32 ) {
          const fp32 f = fp32( v );
          uint32     b = 1;
          if( f != 0 ) {
            mem::copy<4>( &b, &f );
            b = ( f > 0 ) != down ? b + 1 : b - 1;
          } else {
            b |= down ? 0x80000000u : 0u;
          }
          fp32 r;
          mem::copy<4>( &r, &b );
          return fp64( r );
        }
        uint64 b = 1;
        if( v != 0 ) {
          mem::copy<8>( &b, &v );
          b = ( v > 0 ) != down ? b + 1 : b - 1;
        } else {
          b |= down ? 0x8000000000000000ull : 0ull;
        }
        fp64 r;
        mem::copy<8>( &r, &b );
        return r;
      }

      // v rounded to the storage, down or up.
      inline fp64 hull_round_towards( fp64 v, bool down, bool to_fp32 ) {
        if( !to_fp32 ) {
          return v;
        }
        const fp64 r = fp64( fp32( v ) );
        return ( down ? r > v : r < v ) ? hull_round_step( r, down, true ) : r;
      }

      // The planes through a piece's chord a, b and each of its parent's other corners, not
      // normalised, turned to the face normal u's side: a corner is on or under them all when no
      // dot( n, p - a ) is positive.
      struct hull_chord_planes {
        vec3   a;
        vec3   n[hull_piece_most - 2];
        fp64   along[hull_piece_most - 2]; // dot( n, u ), at least 0
        uint32 count;
      };

      inline hull_chord_planes hull_chord_planes_of(
        const vec3 &a, const vec3 &b, const vec3 *others, uint32 count, const vec3 &u
      ) {
        hull_chord_planes r;
        r.a     = a;
        r.count = count;
        for( uint32 i = 0; i < count; ++i ) {
          const vec3 n = cross( b - a, others[i] - a );
          r.n[i]       = dot( n, u ) < 0 ? -n : n;
          r.along[i]   = std::fabs( dot( n, u ) );
        }
        return r;
      }

      inline bool hull_over_chord( const vec3 &p, const hull_chord_planes &c ) {
        const vec3 d    = p - c.a;
        bool       over = false;
        for( uint32 i = 0; i < c.count; ++i ) {
          over = over || dot( c.n[i], d ) > 0;
        }
        return over;
      }

      // p lowered along -u until on or under every plane: by the largest distance along u to a
      // plane it is over, rounded to the storage away from them, then stepped one rounding at a
      // time while still over.
      inline vec3 hull_lower_point(
        const vec3 &p, const hull_chord_planes &c, const vec3 &u, bool to_fp32
      ) {
        const vec3 d = p - c.a;
        fp64       t = 0;
        for( uint32 i = 0; i < c.count; ++i ) {
          const fp64 h = dot( c.n[i], d );
          t            = std::fmax( t, h > 0 && c.along[i] > 0 ? h / c.along[i] : 0.0 );
        }
        if( t <= 0 ) {
          return p;
        }
        const bool dx = u.x > 0, dy = u.y > 0, dz = u.z > 0;
        vec3       q = p - u * t;
        q            = vec3(
          hull_round_towards( q.x, dx, to_fp32 ), hull_round_towards( q.y, dy, to_fp32 ),
          hull_round_towards( q.z, dz, to_fp32 )
        );
        for( int i = 0; i < 64 && hull_over_chord( q, c ); ++i ) {
          q = vec3(
            hull_round_step( q.x, dx, to_fp32 ), hull_round_step( q.y, dy, to_fp32 ),
            hull_round_step( q.z, dz, to_fp32 )
          );
        }
        return q;
      }

      // Lowers the split form's pieces' own corners in c (fp64's rounding), parents first, then
      // refreshes the padding.
      inline void hull_lower_pieces( const hull_split &s, hull_copied &c ) {
        const hull_form &h = s.form;
        vec3             others[hull_piece_most];
        for( uint32 q = s.piece_first; q < h.face_count; ++q ) {
          const uint32  b = h.face_first[q], n = h.face_first[q + 1] - b, par = s.parent[q];
          const uint32 *ring = h.corners + b;
          const uint32  ia = ring[0], ib = ring[n - 1];
          uint32        no = 0;
          for( uint32 k = h.face_first[par]; k < h.face_first[par + 1]; ++k ) {
            const uint32 v = h.corners[k];
            if( v != ia && v != ib ) {
              others[no++] = vec3( c.x[v], c.y[v], c.z[v] );
            }
          }
          const vec3              u  = c.normals[q];
          const hull_chord_planes cp = hull_chord_planes_of(
            vec3( c.x[ia], c.y[ia], c.z[ia] ), vec3( c.x[ib], c.y[ib], c.z[ib] ), others, no, u
          );
          for( uint32 i = 1; i + 1 < n; ++i ) {
            const uint32 v = ring[i];
            const vec3   p = hull_lower_point( vec3( c.x[v], c.y[v], c.z[v] ), cp, u, false );
            c.x[v]         = p.x;
            c.y[v]         = p.y;
            c.z[v]         = p.z;
          }
        }
        for( uint32 v = h.vertex_count; v < h.padded_count; ++v ) {
          c.x[v] = c.x[0];
          c.y[v] = c.y[0];
          c.z[v] = c.z[0];
        }
      }

      // The lean hull (hull_data) from the form: the neighbours in turn round each vertex, each
      // face's first edge, and the start table (26 scans, a few percent of the build at the
      // smallest sizes).
      //
      // Two faces that rounding left in nearly one plane can share corners that aren't next to each
      // other, and the cuts of one then fall on an edge or a cut that is there already. A vertex
      // would list a neighbour twice, so the hull is written again with its faces whole.
      inline const hull_data *hull_form_lean(
        const hull_form &form, mem::arena_ref out, mem::arena_ref scratch, bool split = true
      ) {
        const usize         mark = out.pos();
        const hull_measured mz   = hull_form_measure( form );
        STYX_HOOK_LEAN_PHASE( 0 );
        const hull_split    s    = split && STYX_HOOK_SPLIT_FACES() ?
                                     hull_split_form( form, scratch ) :
                                     hull_split{ form, nullptr, nullptr, 0 };
        STYX_HOOK_LEAN_PHASE( 1 );
        const hull_form &h = s.form;
        hull_copied      c = hull_form_copy( h, out );
        STYX_HOOK_LEAN_PHASE( 2 );
        if( s.piece_first != 0 ) {
          hull_lower_pieces( s, c );
        }
        STYX_HOOK_LEAN_PHASE( 3 );
        const uint32          nf    = h.face_count;
        const hull_neighbours nb    = hull_form_neighbours( h, true, out, scratch );
        if( !nb.rings && s.piece_first != 0 ) {
          out.pop( out.pos() - mark );
          return hull_form_lean( form, out, scratch, false );
        }
        uint32               *edges = out.push_array<uint32>( 2 * usize( nf ) );
        for( uint32 f = 0; f < nf; ++f ) {
          edges[2 * f]     = h.corners[h.face_first[f]];
          edges[2 * f + 1] = h.corners[h.face_first[f] + 1];
        }
        hull_data *r         = out.push<hull_data>();
        r->x                 = c.x;
        r->y                 = c.y;
        r->z                 = c.z;
        r->normals           = c.normals;
        r->face_edges        = edges;
        r->vertex_first      = nb.first;
        r->vertex_neighbours = nb.neighbours;
        r->face_gap = hull_form_gaps( h, nb, mz.mean_width, out, scratch );
        r->vertex_across = h.dimension == 3 ?
                             hull_form_across( nb.first, nb.neighbours, h.vertex_count, nf, out ) :
                             nullptr;
        r->vertex_count  = h.vertex_count;
        r->padded_count  = h.padded_count;
        r->face_count    = nf;
        r->dimension     = h.dimension;
        r->volume        = h.volume;
        r->area          = mz.area;
        r->mean_width    = mz.mean_width;
        r->solid         = mz.solid;
        r->surface       = mz.surface;
        r->piece_first   = s.piece_first;
        STYX_HOOK_LEAN_PHASE( 4 );
        hull_fill_starts( *r );
        STYX_HOOK_LEAN_PHASE( 5 );
        return r;
      }

      inline vec3 hull_face_normal( const hull_data &h, uint32 f ) { return h.normals[f]; }
      inline vec3 hull_face_normal( const hull_dataf &h, uint32 f ) {
        return vec3( h.nx[f], h.ny[f], h.nz[f] );
      }

      // Lowers the split pieces' own corners again after the lean hull h's vertices have been
      // rounded anew to x, y and z, in T's rounding (fp32 or fp64), parents first, as the double
      // build did (hull_split_form), then refreshes the padding. h gives the faces, whose normal
      // the pieces keep.
      //
      // A piece has 3 or 4 corners (hull_piece_most). From its first edge u -> v: the third corner
      // is the neighbour after u round v, and the last the neighbour before v round u, which is
      // the third on a triangle. Its parent lies across the chord u -> last, so its corners run u,
      // last, the neighbour after u round last, ..., the neighbour before last round u: on a
      // triangle parent the same corner twice. Each pair of scans is independent.
      template <class Hull, class T>
      inline void hull_lower_corners( const Hull &h, T *x, T *y, T *z ) {
        static_assert( hull_piece_most == 4, "a piece's corners are found directly" );
        const bool to_fp32 = sizeof( T ) == sizeof( fp32 );
        uint32     ring[4], par[4];
        vec3       others[2];
        for( uint32 q = h.piece_first; q < h.face_count; ++q ) {
          ring[0]         = h.face_edges[2 * q];
          ring[1]         = h.face_edges[2 * q + 1];
          ring[2]         = hull_after( h, ring[1], ring[0] );
          const uint32 l  = hull_before( h, ring[0], ring[1] );
          const uint32 n  = l == ring[2] ? 3 : 4;
          ring[3]         = l;
          par[0]          = ring[0];
          par[1]          = l;
          par[2]          = hull_after( h, l, ring[0] );
          par[3]          = hull_before( h, ring[0], l );
          const uint32 pn = par[3] == par[2] ? 3 : 4;
          const uint32 ia = ring[0], ib = ring[n - 1];
          const vec3   a( x[ia], y[ia], z[ia] ), b( x[ib], y[ib], z[ib] );
          const vec3   normal = hull_face_normal( h, q );
          uint32       no     = 0;
          for( uint32 i = 0; i < pn; ++i ) {
            if( par[i] != ia && par[i] != ib ) {
              others[no++] = vec3( x[par[i]], y[par[i]], z[par[i]] );
            }
          }
          const hull_chord_planes cp = hull_chord_planes_of( a, b, others, no, normal );
          for( uint32 i = 1; i + 1 < n; ++i ) {
            const uint32 v = ring[i];
            const vec3   p = hull_lower_point( vec3( x[v], y[v], z[v] ), cp, normal, to_fp32 );
            x[v]           = T( p.x );
            y[v]           = T( p.y );
            z[v]           = T( p.z );
          }
        }
        for( uint32 v = h.vertex_count; v < h.padded_count; ++v ) {
          x[v] = x[0];
          y[v] = y[0];
          z[v] = z[0];
        }
      }

      // The fp32 lean hull of an fp64 one, into out: the vertices and normals rounded, the split
      // pieces' corners lowered again in fp32, the start table and counts copied. The adjacency
      // (face edges, neighbours, corners across) is copied, or shared when it is already in out.
      inline const hull_dataf *hull_round_lean(
        const hull_data &h, mem::arena_ref out, bool copy_adjacency
      ) {
        hull_dataf *r     = out.push<hull_dataf>();
        fp32       *x     = out.push_array<fp32>( h.padded_count );
        fp32       *y     = out.push_array<fp32>( h.padded_count );
        fp32       *z     = out.push_array<fp32>( h.padded_count );
        fp32       *nx    = out.push_array<fp32>( h.face_count );
        fp32       *ny    = out.push_array<fp32>( h.face_count );
        fp32       *nz    = out.push_array<fp32>( h.face_count );
        uint32      nbs   = h.vertex_count > 0 ? h.vertex_first[h.vertex_count] : 0;
        fp32        bound = 0;
        for( uint32 v = 0; v < h.padded_count; ++v ) {
          x[v]            = fp32( h.x[v] );
          y[v]            = fp32( h.y[v] );
          z[v]            = fp32( h.z[v] );
          const fp32 c[3] = { std::fabs( x[v] ), std::fabs( y[v] ), std::fabs( z[v] ) };
          for( int k = 0; k < 3; ++k ) {
            bound = c[k] > bound ? c[k] : bound;
          }
        }
        for( uint32 f = 0; f < h.face_count; ++f ) {
          nx[f] = fp32( h.normals[f].x );
          ny[f] = fp32( h.normals[f].y );
          nz[f] = fp32( h.normals[f].z );
        }
        STYX_HOOK_LEAN_PHASE( 0 );
        if( h.piece_first != 0 ) {
          hull_lower_corners( h, x, y, z );
          bound = 0;
          for( uint32 v = 0; v < h.padded_count; ++v ) {
            const fp32 c[3] = { std::fabs( x[v] ), std::fabs( y[v] ), std::fabs( z[v] ) };
            for( int k = 0; k < 3; ++k ) {
              bound = c[k] > bound ? c[k] : bound;
            }
          }
        }
        STYX_HOOK_LEAN_PHASE( 6 );
        r->x  = x;
        r->y  = y;
        r->z  = z;
        r->nx = nx;
        r->ny = ny;
        r->nz = nz;
        if( copy_adjacency ) {
          r->face_edges   = out.push_array<uint32>( h.face_edges, 2 * usize( h.face_count ) );
          r->vertex_first = out.push_array<uint32>( h.vertex_first, h.vertex_count + 1 );
          r->vertex_neighbours = out.push_array<uint32>( h.vertex_neighbours, nbs );
          r->vertex_across =
            h.vertex_across != nullptr ? out.push_array<uint32>( h.vertex_across, nbs ) : nullptr;
          r->face_gap = hull_copy_gaps( h.face_gap, h.face_count, out );
        } else {
          r->face_edges        = h.face_edges;
          r->vertex_first      = h.vertex_first;
          r->vertex_neighbours = h.vertex_neighbours;
          r->vertex_across     = h.vertex_across;
          r->face_gap          = h.face_gap;
        }
        r->vertex_count = h.vertex_count;
        r->padded_count = h.padded_count;
        r->face_count   = h.face_count;
        r->dimension    = h.dimension;
        for( int k = 0; k < 27; ++k ) {
          r->starts[k] = h.starts[k];
        }
        r->bound       = bound;
        r->volume      = h.volume;
        r->area        = h.area;
        r->mean_width  = h.mean_width;
        r->solid       = h.solid;
        r->surface     = h.surface;
        r->piece_first = h.piece_first;
        return r;
      }

      // The fp32 lean hull (hull_dataf) from the form, into out, without the fp64 hull's
      // adjacency: the split and the fp64 lowering as hull_form_lean, on a copy of the vertices
      // and normals in scratch; the neighbours, face edges and corners across straight into out;
      // then the rounding as hull_round_lean, sharing them. The same hull as converting
      // hull_form_lean's, bit for bit. wide is the fp64 hull (in scratch, the adjacency the fp32
      // hull's), for the error measures until the caller gives the scratch back.
      struct hull_leanf_written {
        const hull_dataf *hull;
        const hull_data  *wide;
      };

      inline hull_leanf_written hull_form_leanf(
        const hull_form &form, mem::arena_ref out, mem::arena_ref scratch, bool split = true
      ) {
        const usize         mark = out.pos();
        const hull_measured mz   = hull_form_measure( form );
        const hull_split    s    = split && STYX_HOOK_SPLIT_FACES() ?
                                     hull_split_form( form, scratch ) :
                                     hull_split{ form, nullptr, nullptr, 0 };
        const hull_form    &h    = s.form;
        hull_copied         c    = hull_form_copy( h, scratch );
        if( s.piece_first != 0 ) {
          hull_lower_pieces( s, c );
        }
        const uint32          nf    = h.face_count;
        const hull_neighbours nb    = hull_form_neighbours( h, true, out, scratch );
        if( !nb.rings && s.piece_first != 0 ) {
          out.pop( out.pos() - mark );
          return hull_form_leanf( form, out, scratch, false );
        }
        uint32               *edges = out.push_array<uint32>( 2 * usize( nf ) );
        for( uint32 f = 0; f < nf; ++f ) {
          edges[2 * f]     = h.corners[h.face_first[f]];
          edges[2 * f + 1] = h.corners[h.face_first[f] + 1];
        }
        hull_data *w         = scratch.push<hull_data>();
        w->x                 = c.x;
        w->y                 = c.y;
        w->z                 = c.z;
        w->normals           = c.normals;
        w->face_edges        = edges;
        w->vertex_first      = nb.first;
        w->vertex_neighbours = nb.neighbours;
        w->face_gap = hull_form_gaps( h, nb, mz.mean_width, out, scratch );
        w->vertex_across = h.dimension == 3 ?
                             hull_form_across( nb.first, nb.neighbours, h.vertex_count, nf, out ) :
                             nullptr;
        w->vertex_count  = h.vertex_count;
        w->padded_count  = h.padded_count;
        w->face_count    = nf;
        w->dimension     = h.dimension;
        w->volume        = h.volume;
        w->area          = mz.area;
        w->mean_width    = mz.mean_width;
        w->solid         = mz.solid;
        w->surface       = mz.surface;
        w->piece_first   = s.piece_first;
        hull_fill_starts( *w );
        return { hull_round_lean( *w, out, false ), w };
      }

      // ---- The angle merge (quickhull_options::merge_angle) -------------------------------------

      // idx[0 .. n) ordered by key (> 0), largest first to within a factor of 2: a counting sort
      // on the key's binary exponent, 64 below the largest in the last bucket, equal exponents
      // in index order. `count` has room for 65.
      inline void hull_order_down( uint32 *idx, const fp64 *key, uint32 n, uint32 *count ) {
        int top = -( 1 << 30 );
        for( uint32 i = 0; i < n; ++i ) {
          int e = 0;
          std::frexp( key[i], &e );
          top = e > top ? e : top;
        }
        for( uint32 b = 0; b <= 64; ++b ) {
          count[b] = 0;
        }
        for( uint32 i = 0; i < n; ++i ) {
          int e = 0;
          std::frexp( key[i], &e );
          const int d = key[i] > 0 ? top - e : 63;
          ++count[( d < 63 ? d : 63 ) + 1];
        }
        for( uint32 b = 1; b <= 64; ++b ) {
          count[b] += count[b - 1];
        }
        for( uint32 i = 0; i < n; ++i ) {
          int e = 0;
          std::frexp( key[i], &e );
          const int d                   = key[i] > 0 ? top - e : 63;
          idx[count[d < 63 ? d : 63]++] = i;
        }
      }

      // The merge's work: the form, each corner's face and twin, and per face its group and
      // area; `loop` and `edges` have room for every corner.
      struct hull_merge_work {
        const hull_form *h;
        const uint32    *face_of;
        const uint32    *twin;
        const fp64      *area;
        uint32          *group;
        uint32          *loop;  // the outline being checked, as vertex indices
        uint32          *edges; // the outline's corners (their edges), unordered
        fp64             distance;
      };

      inline vec3 hull_form_vertex( const hull_form &h, uint32 v ) {
        return vec3( h.x[v], h.y[v], h.z[v] );
      }

      // The outline of the group g's faces (members[0 .. count), marked in w.group) and face extra
      // (qh_none for none), seen along n: the boundary edges chained into one loop
      // (counter-clockwise from outside, as the faces), then corners that make it concave by at
      // most w.distance left out, so the loop is convex. Returns the loop's length in w.loop, or 0
      // if the faces don't make one convex polygon: more than one loop, a vertex twice, or a corner
      // concave by more.
      inline uint32 hull_merge_outline(
        hull_merge_work &w, const uint32 *members, uint32 count, uint32 g, uint32 extra,
        const vec3 &n
      ) {
        const hull_form &h  = *w.h;
        uint32           ne = 0;
        for( uint32 i = 0; i <= count; ++i ) {
          const uint32 f = i < count ? members[i] : extra;
          if( f == qh_none ) {
            continue;
          }
          for( uint32 k = h.face_first[f]; k < h.face_first[f + 1]; ++k ) {
            const uint32 o = w.face_of[w.twin[k]];
            if( w.group[o] != g && o != extra ) {
              w.edges[ne++] = k;
            }
          }
        }
        if( ne < 3 ) {
          return 0;
        }
        // Chain: after the edge from corner k comes the boundary edge leaving its end vertex.
        uint32 at = w.edges[0];
        uint32 nl = 0;
        for( ;; ) {
          w.loop[nl++]     = h.corners[at];
          const uint32 f   = w.face_of[at];
          const uint32 nx  = at + 1 < h.face_first[f + 1] ? at + 1 : h.face_first[f];
          const uint32 end = h.corners[nx];
          uint32       to  = qh_none;
          for( uint32 i = 0; i < ne; ++i ) {
            if( h.corners[w.edges[i]] == end ) {
              if( to != qh_none ) {
                return 0; // a vertex the outline passes twice
              }
              to = w.edges[i];
            }
          }
          if( to == qh_none || nl > ne ) {
            return 0;
          }
          if( to == w.edges[0] ) {
            break;
          }
          at = to;
        }
        if( nl != ne ) {
          return 0; // more than one loop
        }
        // Leave out the corners that turn the outline inward, while they lie within the distance
        // of the line past them.
        bool changed = true;
        while( changed && nl > 3 ) {
          changed = false;
          for( uint32 i = 0; i < nl && nl > 3; ++i ) {
            const vec3 a    = hull_form_vertex( h, w.loop[i == 0 ? nl - 1 : i - 1] );
            const vec3 b    = hull_form_vertex( h, w.loop[i] );
            const vec3 c    = hull_form_vertex( h, w.loop[i + 1 == nl ? 0 : i + 1] );
            const fp64 turn = dot( cross( b - a, c - b ), n );
            if( turn >= 0 ) {
              continue;
            }
            const vec3 ac   = c - a;
            const vec3 side = cross( n, ac ); // inward of a -> c, in the plane
            const fp64 l    = len( side );
            if( l == 0 || dot( b - a, side ) / l > w.distance ) {
              return 0;
            }
            for( uint32 j = i; j + 1 < nl; ++j ) {
              w.loop[j] = w.loop[j + 1];
            }
            --nl;
            changed = true;
          }
        }
        for( uint32 i = 0; i < nl; ++i ) {
          const vec3 a = hull_form_vertex( h, w.loop[i == 0 ? nl - 1 : i - 1] );
          const vec3 b = hull_form_vertex( h, w.loop[i] );
          const vec3 c = hull_form_vertex( h, w.loop[i + 1 == nl ? 0 : i + 1] );
          if( dot( cross( b - a, c - b ), n ) < 0 ) {
            return 0;
          }
        }
        return nl;
      }

      // Whether the corners of the group's faces (members[0 .. count)) and face extra lie within
      // w.distance of one plane with normal n: their spread along n.
      inline bool hull_merge_flat(
        const hull_merge_work &w, const uint32 *members, uint32 count, uint32 extra, const vec3 &n
      ) {
        const hull_form &h  = *w.h;
        fp64             lo = DBL_MAX, hi = -DBL_MAX;
        for( uint32 i = 0; i <= count; ++i ) {
          const uint32 f = i < count ? members[i] : extra;
          if( f == qh_none ) {
            continue;
          }
          for( uint32 k = h.face_first[f]; k < h.face_first[f + 1]; ++k ) {
            const fp64 d = dot( n, hull_form_vertex( h, h.corners[k] ) );
            lo           = d < lo ? d : lo;
            hi           = d > hi ? d : hi;
          }
        }
        return hi - lo <= w.distance;
      }

      // The form with its faces merged by angle (quickhull_options::merge_angle): from the
      // largest face down, each face not yet taken starts a group, which grows over its edges
      // to each neighbour whose normal is within the angle of the group's (the area-weighted
      // mean of its faces'), while the group stays within `distance` of flat and its outline
      // one convex polygon (hull_merge_outline). A group of one face keeps its corners; a
      // larger one becomes its outline, with the group's normal. The vertices are the form's.
      // A solid only; the rest is returned as it is. In scratch.
      inline hull_form hull_form_merge(
        const hull_form &h, fp64 angle, fp64 distance, mem::arena_ref scratch
      ) {
        if( h.dimension != 3 || h.face_count < 2 || angle <= 0 ) {
          return h;
        }
        const uint32 nf      = h.face_count;
        const uint32 total   = h.face_first[nf];
        const fp64   cos_a   = sin_cos( angle ).cos;
        uint32      *face_of = scratch.push_array<uint32>( total );
        fp64        *area    = scratch.push_array<fp64>( nf );
        for( uint32 f = 0; f < nf; ++f ) {
          const uint32 b = h.face_first[f], e = h.face_first[f + 1];
          vec3         s( 0, 0, 0 );
          const vec3   p0 = hull_form_vertex( h, h.corners[b] );
          for( uint32 k = b; k < e; ++k ) {
            face_of[k] = f;
          }
          for( uint32 k = b + 1; k + 1 < e; ++k ) {
            s += cross(
              hull_form_vertex( h, h.corners[k] ) - p0, hull_form_vertex( h, h.corners[k + 1] ) - p0
            );
          }
          area[f] = 0.5 * dot( s, h.normals[f] );
        }
        hull_merge_work w;
        w.h        = &h;
        w.face_of  = face_of;
        w.twin     = hull_form_twins( h, scratch );
        w.area     = area;
        w.group    = scratch.push_array<uint32>( nf );
        w.loop     = scratch.push_array<uint32>( total );
        w.edges    = scratch.push_array<uint32>( total );
        w.distance = distance;
        for( uint32 k = 0; k < total; ++k ) {
          if( w.twin[k] == qh_none ) {
            return h; // not closed: left as it is
          }
        }
        uint32 *order   = scratch.push_array<uint32>( nf );
        uint32 *members = scratch.push_array<uint32>( nf );
        uint32 *tried   = scratch.push_array<uint32>( nf );
        vec3   *sum     = scratch.push_array<vec3>( nf ); // per group: its area-weighted normal
        uint32 *size    = scratch.push_array<uint32>( nf );
        for( uint32 f = 0; f < nf; ++f ) {
          w.group[f] = qh_none;
          tried[f]   = qh_none;
        }
        uint32 buckets[65];
        hull_order_down( order, area, nf, buckets );
        uint32 groups = 0;
        for( uint32 o = 0; o < nf; ++o ) {
          const uint32 seed = order[o];
          if( w.group[seed] != qh_none ) {
            continue;
          }
          const uint32 g   = groups++;
          w.group[seed]    = g;
          sum[g]           = h.normals[seed] * area[seed];
          vec3   now       = h.normals[seed]; // the group's unit normal
          uint32 count     = 0;
          members[count++] = seed;
          for( uint32 i = 0; i < count; ++i ) {
            const uint32 m = members[i];
            for( uint32 k = h.face_first[m]; k < h.face_first[m + 1]; ++k ) {
              const uint32 f = face_of[w.twin[k]];
              if( w.group[f] != qh_none || tried[f] == g ) {
                continue;
              }
              tried[f] = g;
              if( dot( h.normals[f], now ) < cos_a ) {
                continue;
              }
              const vec3 joined = norm( sum[g] + h.normals[f] * area[f] );
              if(
                hull_merge_flat( w, members, count, f, joined ) &&
                hull_merge_outline( w, members, count, g, f, joined ) > 0
              ) {
                w.group[f]       = g;
                sum[g]           = sum[g] + h.normals[f] * area[f];
                now              = joined;
                members[count++] = f;
              }
            }
          }
          size[g] = count;
        }
        // The merged faces, in the order of each group's first face.
        uint32 *first_of = scratch.push_array<uint32>( groups );
        for( uint32 g = 0; g < groups; ++g ) {
          first_of[g] = qh_none;
        }
        uint32 *out_order = scratch.push_array<uint32>( groups );
        uint32  no        = 0;
        for( uint32 f = 0; f < nf; ++f ) {
          if( first_of[w.group[f]] == qh_none ) {
            first_of[w.group[f]] = f;
            out_order[no++]      = w.group[f];
          }
        }
        uint32 *ffirst  = scratch.push_array<uint32>( usize( groups ) + 1 );
        uint32 *corners = scratch.push_array<uint32>( total );
        vec3   *normals = scratch.push_array<vec3>( groups );
        uint32  at      = 0;
        for( uint32 i = 0; i < groups; ++i ) {
          const uint32 g = out_order[i];
          ffirst[i]      = at;
          if( size[g] == 1 ) {
            const uint32 f = first_of[g];
            for( uint32 k = h.face_first[f]; k < h.face_first[f + 1]; ++k ) {
              corners[at++] = h.corners[k];
            }
            normals[i] = h.normals[f];
          } else {
            const vec3 n = norm( sum[g] );
            uint32     c = 0;
            for( uint32 f = first_of[g]; f < nf; ++f ) {
              if( w.group[f] == g ) {
                members[c++] = f;
              }
            }
            const uint32 nl = hull_merge_outline( w, members, c, g, qh_none, n );
            for( uint32 k = 0; k < nl; ++k ) {
              corners[at++] = w.loop[k];
            }
            normals[i] = n;
          }
        }
        ffirst[groups] = at;
        hull_form r    = h;
        r.normals      = normals;
        r.face_first   = ffirst;
        r.corners      = corners;
        r.face_count   = groups;
        return r;
      }

      // half the bounding box diagonal of the form's vertices, the merge distance's unit
      inline fp64 hull_form_half_diagonal( const hull_form &h ) {
        if( h.vertex_count == 0 ) {
          return 0;
        }
        vec3 lo = hull_form_vertex( h, 0 ), hi = lo;
        for( uint32 v = 1; v < h.vertex_count; ++v ) {
          const vec3 p = hull_form_vertex( h, v );
          lo = vec3( p.x < lo.x ? p.x : lo.x, p.y < lo.y ? p.y : lo.y, p.z < lo.z ? p.z : lo.z );
          hi = vec3( p.x > hi.x ? p.x : hi.x, p.y > hi.y ? p.y : hi.y, p.z > hi.z ? p.z : hi.z );
        }
        return 0.5 * len( hi - lo );
      }

      // The polygon hull's parts in out: the vertices, the face lists and
      // the planes' offsets (each the corners' largest distance along the normal).
      struct hull_polygon_parts {
        fp64   *x;
        fp64   *y;
        fp64   *z;
        uint32 *face_first;
        uint32 *face_vertices;
        fp64   *offsets;
      };

      // The faces' plane offsets, each the corners' largest distance along the normal.
      inline fp64 *hull_form_offsets( const hull_form &h, mem::arena_ref out ) {
        const uint32 nf      = h.face_count;
        fp64        *offsets = out.push_array<fp64>( nf );
        for( uint32 f = 0; f < nf; ++f ) {
          fp64 o = -DBL_MAX;
          for( uint32 k = h.face_first[f]; k < h.face_first[f + 1]; ++k ) {
            const uint32 v = h.corners[k];
            const fp64   d = dot( h.normals[f], vec3( h.x[v], h.y[v], h.z[v] ) );
            o              = d > o ? d : o;
          }
          offsets[f] = o;
        }
        return offsets;
      }

      // The normals in separate x, y and z arrays, padded to a multiple of 4 with face 0.
      struct hull_normal_arrays {
        fp64  *nx;
        fp64  *ny;
        fp64  *nz;
        uint32 padded_count;
      };

      inline hull_normal_arrays hull_form_normal_arrays( const hull_form &h, mem::arena_ref out ) {
        const uint32       nf = h.face_count;
        hull_normal_arrays r;
        r.padded_count = ( nf + 3 ) & ~3u;
        r.nx           = out.push_array<fp64>( r.padded_count );
        r.ny           = out.push_array<fp64>( r.padded_count );
        r.nz           = out.push_array<fp64>( r.padded_count );
        for( uint32 f = 0; f < r.padded_count; ++f ) {
          const vec3 n = h.normals[f < nf ? f : 0];
          r.nx[f]      = n.x;
          r.ny[f]      = n.y;
          r.nz[f]      = n.z;
        }
        return r;
      }

      inline hull_polygon_parts hull_form_polygon_parts( const hull_form &h, mem::arena_ref out ) {
        hull_polygon_parts r;
        const uint32       nf = h.face_count;
        r.x                   = out.push_array<fp64>( h.padded_count );
        r.y                   = out.push_array<fp64>( h.padded_count );
        r.z                   = out.push_array<fp64>( h.padded_count );
        mem::copy( r.x, h.x, sizeof( fp64 ) * h.padded_count );
        mem::copy( r.y, h.y, sizeof( fp64 ) * h.padded_count );
        mem::copy( r.z, h.z, sizeof( fp64 ) * h.padded_count );
        r.face_first    = out.push_array<uint32>( nf + 1 );
        r.face_vertices = out.push_array<uint32>( h.face_first[nf] );
        mem::copy( r.face_first, h.face_first, sizeof( uint32 ) * ( nf + 1 ) );
        mem::copy( r.face_vertices, h.corners, sizeof( uint32 ) * h.face_first[nf] );
        r.offsets = hull_form_offsets( h, out );
        return r;
      }

      // The polygon hull (polygon_hull) from the form: its face lists and the planes through the
      // vertices (the corners' largest distance along the normal), the normals in separate x, y
      // and z arrays padded with face 0, no adjacency.
      inline const polygon_hull *hull_form_polygons(
        const hull_form &h, mem::arena_ref out, mem::arena_ref scratch
      ) {
        const hull_measured      mz  = hull_form_measure( h );
        const hull_polygon_parts c   = hull_form_polygon_parts( h, out );
        const uint32             nf  = h.face_count;
        const hull_normal_arrays n   = hull_form_normal_arrays( h, out );
        const uint32             nfp = n.padded_count;
        const fp32              *gap = hull_form_gaps(
          h, hull_form_neighbours( h, false, scratch, scratch ), mz.mean_width, out, scratch
        );
        polygon_hull            *r   = out.push<polygon_hull>();
        r->x                         = c.x;
        r->y                         = c.y;
        r->z                         = c.z;
        r->nx                        = n.nx;
        r->ny                        = n.ny;
        r->nz                        = n.nz;
        r->offsets                   = c.offsets;
        r->face_first                = c.face_first;
        r->face_vertices             = c.face_vertices;
        r->face_gap                  = gap;
        r->vertex_count              = h.vertex_count;
        r->padded_count              = h.padded_count;
        r->face_count                = nf;
        r->face_padded_count         = nfp;
        r->dimension                 = h.dimension;
        r->volume                    = h.volume;
        r->area                      = mz.area;
        r->mean_width                = mz.mean_width;
        r->solid                     = mz.solid;
        r->surface                   = mz.surface;
        return r;
      }

      // The plane offsets of an fp32 polygon hull whose vertices, normals and face lists are set:
      // each through the face's furthest rounded corner along the rounded normal, as the double
      // hulls' are, so that no corner is above it by more than the offset's own rounding.
      inline const fp32 *hull_rounded_offsets( const polygon_hullf &h, mem::arena_ref out ) {
        fp32 *offsets = out.push_array<fp32>( h.face_count );
        for( uint32 f = 0; f < h.face_count; ++f ) {
          fp64 most = -DBL_MAX;
          for( uint32 k = h.face_first[f]; k < h.face_first[f + 1]; ++k ) {
            const uint32 v = h.face_vertices[k];
            const fp64   d = fp64( h.nx[f] ) * fp64( h.x[v] ) + fp64( h.ny[f] ) * fp64( h.y[v] ) +
                             fp64( h.nz[f] ) * fp64( h.z[v] );
            most           = d > most ? d : most;
          }
          offsets[f] = fp32( most );
        }
        return offsets;
      }

      // The fp32 polygon hull of an fp64 one, into out: the vertices and normals rounded, each
      // plane through its furthest rounded corner, the face lists copied.
      inline const polygon_hullf *hull_round_polygons( const polygon_hull &h, mem::arena_ref out ) {
        polygon_hullf *r       = out.push<polygon_hullf>();
        fp32          *x       = out.push_array<fp32>( h.padded_count );
        fp32          *y       = out.push_array<fp32>( h.padded_count );
        fp32          *z       = out.push_array<fp32>( h.padded_count );
        fp32          *nx      = out.push_array<fp32>( h.face_padded_count );
        fp32          *ny      = out.push_array<fp32>( h.face_padded_count );
        fp32          *nz      = out.push_array<fp32>( h.face_padded_count );
        fp32           bound   = 0;
        for( uint32 v = 0; v < h.padded_count; ++v ) {
          x[v]            = fp32( h.x[v] );
          y[v]            = fp32( h.y[v] );
          z[v]            = fp32( h.z[v] );
          const fp32 c[3] = { std::fabs( x[v] ), std::fabs( y[v] ), std::fabs( z[v] ) };
          for( int k = 0; k < 3; ++k ) {
            bound = c[k] > bound ? c[k] : bound;
          }
        }
        for( uint32 f = 0; f < h.face_padded_count; ++f ) {
          nx[f] = fp32( h.nx[f] );
          ny[f] = fp32( h.ny[f] );
          nz[f] = fp32( h.nz[f] );
        }
        uint32 corners       = h.face_first[h.face_count];
        r->x                 = x;
        r->y                 = y;
        r->z                 = z;
        r->nx                = nx;
        r->ny                = ny;
        r->nz                = nz;
        r->face_first        = out.push_array<uint32>( h.face_first, h.face_count + 1 );
        r->face_vertices     = out.push_array<uint32>( h.face_vertices, corners );
        r->face_gap          = hull_copy_gaps( h.face_gap, h.face_count, out );
        r->vertex_count      = h.vertex_count;
        r->padded_count      = h.padded_count;
        r->face_count        = h.face_count;
        r->offsets           = hull_rounded_offsets( *r, out );
        r->face_padded_count = h.face_padded_count;
        r->dimension         = h.dimension;
        r->bound             = bound;
        r->volume            = h.volume;
        r->area              = h.area;
        r->mean_width        = h.mean_width;
        r->solid             = h.solid;
        r->surface           = h.surface;
        return r;
      }

      // The fp32 polygon hull (polygon_hullf) from the form, into out: hull_round_polygons on an
      // fp64 view of the form (its vertices and face lists, the normal arrays and plane offsets
      // in scratch), so no fp64 polygon hull is written. The same hull as converting
      // hull_form_polygons', bit for bit. wide is that view, for the error measures until the
      // caller gives the scratch back.
      struct hull_polygonsf_written {
        const polygon_hullf *hull;
        const polygon_hull  *wide;
      };

      inline hull_polygonsf_written hull_form_polygonsf(
        const hull_form &h, mem::arena_ref out, mem::arena_ref scratch
      ) {
        const hull_measured      mz = hull_form_measure( h );
        const hull_normal_arrays n  = hull_form_normal_arrays( h, scratch );
        polygon_hull            *w  = scratch.push<polygon_hull>();
        w->x                        = h.x;
        w->y                        = h.y;
        w->z                        = h.z;
        w->nx                       = n.nx;
        w->ny                       = n.ny;
        w->nz                       = n.nz;
        w->offsets                  = hull_form_offsets( h, scratch );
        w->face_first               = h.face_first;
        w->face_vertices            = h.corners;
        w->face_gap                 = hull_form_gaps(
          h, hull_form_neighbours( h, false, scratch, scratch ), mz.mean_width, scratch, scratch
        );
        w->vertex_count             = h.vertex_count;
        w->padded_count             = h.padded_count;
        w->face_count               = h.face_count;
        w->face_padded_count        = n.padded_count;
        w->dimension                = h.dimension;
        w->volume                   = h.volume;
        w->area                     = mz.area;
        w->mean_width               = mz.mean_width;
        w->solid                    = mz.solid;
        w->surface                  = mz.surface;
        return { hull_round_polygons( *w, out ), w };
      }

      // Writes the hull asked for: the shared form, then its layout.
      // The thin-face check (hull_thin_faces): a solid's faces narrower than `width`, and the
      // narrowest face's width, both relative to half the bounding box diagonal of its vertices.
      // A face's width is, over its edges, the furthest corner from the edge's line, at the edge
      // where that is least (a triangle's: its least height). Over corner lists.
      struct hull_face_lists {
        const fp64   *x;
        const fp64   *y;
        const fp64   *z;
        const uint32 *face_first;
        const uint32 *corners;
        uint32        vertex_count;
        uint32        face_count;
        uint32        dimension;
      };

      inline hull_thin_report hull_thin( const hull_face_lists &h, fp64 width ) {
        hull_thin_report r = { 0, -1 };
        if( h.dimension != 3 || h.vertex_count == 0 ) {
          return r;
        }
        vec3 lo( h.x[0], h.y[0], h.z[0] ), hi = lo;
        for( uint32 v = 1; v < h.vertex_count; ++v ) {
          const vec3 p( h.x[v], h.y[v], h.z[v] );
          lo = vec3( p.x < lo.x ? p.x : lo.x, p.y < lo.y ? p.y : lo.y, p.z < lo.z ? p.z : lo.z );
          hi = vec3( p.x > hi.x ? p.x : hi.x, p.y > hi.y ? p.y : hi.y, p.z > hi.z ? p.z : hi.z );
        }
        const fp64 unit = 0.5 * len( hi - lo );
        if( unit == 0 ) {
          return r;
        }
        // In squares, one root at the end: a triangle's least height is twice its area over its
        // longest side; a polygon's width per edge is its furthest corner's cross product with
        // the edge over the edge's length.
        const fp64 limit    = width * unit;
        const fp64 limit2   = limit * limit;
        fp64       thinnest = DBL_MAX;
        for( uint32 f = 0; f < h.face_count; ++f ) {
          const uint32 b = h.face_first[f], e = h.face_first[f + 1];
          fp64         w2;
          if( e - b == 3 ) {
            const uint32 i = h.corners[b], j = h.corners[b + 1], k = h.corners[b + 2];
            const vec3   p( h.x[i], h.y[i], h.z[i] );
            const vec3   q( h.x[j], h.y[j], h.z[j] );
            const vec3   c( h.x[k], h.y[k], h.z[k] );
            const fp64   a2 = dot( cross( q - p, c - p ), cross( q - p, c - p ) );
            fp64         l2 = dot( q - p, q - p );
            l2              = dot( c - q, c - q ) > l2 ? dot( c - q, c - q ) : l2;
            l2              = dot( p - c, p - c ) > l2 ? dot( p - c, p - c ) : l2;
            w2              = l2 > 0 ? a2 / l2 : 0;
          } else {
            w2 = DBL_MAX;
            for( uint32 k = b; k < e; ++k ) {
              const uint32 i = h.corners[k], j = h.corners[k + 1 == e ? b : k + 1];
              const vec3   p( h.x[i], h.y[i], h.z[i] );
              const vec3   d  = vec3( h.x[j], h.y[j], h.z[j] ) - p;
              const fp64   l2 = dot( d, d );
              fp64         m2 = 0;
              for( uint32 c = b; c < e; ++c ) {
                const uint32 v = h.corners[c];
                const vec3   x = cross( vec3( h.x[v], h.y[v], h.z[v] ) - p, d );
                m2             = dot( x, x ) > m2 ? dot( x, x ) : m2;
              }
              const fp64 t2 = l2 > 0 ? m2 / l2 : 0;
              w2            = t2 < w2 ? t2 : w2;
            }
          }
          r.thin_faces += w2 < limit2 ? 1 : 0;
          thinnest = w2 < thinnest ? w2 : thinnest;
        }
        thinnest        = sqrt( thinnest ) / unit;
        r.thinnest_face = h.face_count > 0 ? thinnest : -1;
        return r;
      }

      inline qh_result qh_write(
        const vec3 *points, usize n, const qh_polys &polys, const uint32 *extra,
        usize extra_count, uint32 dimension, fp64 volume, const vec3 &centroid,
        qh_target target, mem::arena_ref scratch
      ) {
        const hull_form h =
          qh_form( points, n, polys, extra, extra_count, dimension, volume, centroid, scratch );
        qh_result r = { nullptr, nullptr };
        r.form      = h;
        if( target.form_only ) {
          return r;
        }
        if( target.full ) {
          r.full = hull_form_full( h, target.arena, scratch );
        } else {
          r.lean = hull_form_lean( h, target.arena, scratch );
        }
        return r;
      }

      // ---- Flat input -------------------------------------------------------------------------

      // The convex polygon of points that lie in one plane (normal nrm, through points[a]): a
      // monotone chain in the plane's coordinates, dropping points on an edge.
      inline qh_result qh_flat(
        const vec3 *points, usize n, uint32 a, uint32 b, const vec3 &nrm, fp64 eps,
        qh_target out, mem::arena_ref scratch
      ) {
        vec3    u   = norm( points[b] - points[a] );
        vec3    w   = cross( nrm, u );
        fp64   *pu  = scratch.push_array<fp64>( n );
        fp64   *pw  = scratch.push_array<fp64>( n );
        uint32 *idx = scratch.push_array<uint32>( n );
        for( usize i = 0; i < n; ++i ) {
          vec3 d = points[i] - points[a];
          pu[i]  = dot( d, u );
          pw[i]  = dot( d, w );
          idx[i] = uint32( i );
        }
        algo::quick_sort( idx, n, qh_by_uv{ pu, pw } );

        // Lower then upper chain, counter-clockwise seen from +nrm. A point that doesn't turn
        // left by more than eps (from the line through the last two) is dropped.
        uint32     *chain = scratch.push_array<uint32>( 2 * n + 1 );
        usize k     = 0;
        for( int pass = 0; pass < 2; ++pass ) {
          usize base = k;
          for( usize j = 0; j < n; ++j ) {
            uint32 i = pass == 0 ? idx[j] : idx[n - 1 - j];
            while( k >= base + 2 ) {
              uint32 p = chain[k - 2], q = chain[k - 1];
              fp64   ex = pu[q] - pu[p], ey = pw[q] - pw[p];
              fp64   fx = pu[i] - pu[p], fy = pw[i] - pw[p];
              fp64   l = sqrt( ex * ex + ey * ey );
              if( l > 0 && ( ex * fy - ey * fx ) / l > eps ) {
                break;
              }
              --k;
            }
            chain[k++] = i;
          }
          --k; // the last point starts the other chain
        }

        qh_polys polys( scratch, 2, 2 * k );
        for( usize i = 0; i < k; ++i ) {
          polys.verts.push( chain[i] );
        }
        polys.close( nrm );
        for( usize i = k; i-- > 0; ) {
          polys.verts.push( chain[i] );
        }
        polys.close( -nrm );

        // The area centroid: a fan of triangles from the first vertex.
        vec3 c( 0, 0, 0 );
        fp64 area = 0;
        for( usize i = 1; i + 1 < k; ++i ) {
          vec3 p0 = points[chain[0]], p1 = points[chain[i]], p2 = points[chain[i + 1]];
          fp64 t = dot( cross( p1 - p0, p2 - p0 ), nrm ) / 2;
          c += ( p0 + p1 + p2 ) * ( t / 3 );
          area += t;
        }
        c = area > 0 ? c / area : points[chain[0]];
        return qh_write( points, n, polys, nullptr, 0, 2, 0, c, out, scratch );
      }

      // ---- Quickhull --------------------------------------------------------------------------


      // Quickhull's work lists that are rebuilt every step. Each grows by doubling in the scratch
      // arena, leaving the old block behind, so a build makes a few of them, not one per step.
      struct qh_work {
        uint32 *faces  = nullptr; // the faces to hand points to
        fp64   *planes = nullptr; // their normal x, y, z and offset, as 4 arrays of `room`
        uint32 *counts = nullptr; // per face: its points
        uint32 *fill   = nullptr; // per face: where its next point goes
        fp64   *best   = nullptr; // per face: its furthest point's distance
        uint32 *eyes   = nullptr; // per face: that point (the 4 lists above have room + 1:
                                  // the last row takes the points no face takes)
        uint32 *chosen = nullptr; // per point: which face takes it, nf for none
        fp64   *dist   = nullptr; // per point: how far above that face it lies
        uint32  room   = 0;       // faces the lists have room for
        uint32  points = 0;       // points `chosen` has room for
        // The coplanar list (quickhull_options::coplanar_list): while `defer`, a point at most
        // m.outside above its face but not within it of the hull goes here instead of to the
        // face. Room for every point, since each waits at most once.
        bool      defer          = false;
        qh_point *deferred       = nullptr;
        uint32    deferred_count = 0;
      };

      inline void qh_make_room( qh_work &w, uint32 faces, uint32 points, mem::arena_ref scratch ) {
        if( faces > w.room ) {
          uint32 room = w.room < 16 ? 16 : w.room;
          while( room < faces ) {
            room *= 2;
          }
          w.faces  = scratch.push_array<uint32>( room );
          w.planes = scratch.push_array<fp64>( 4 * usize( room ) );
          w.counts = scratch.push_array<uint32>( room + 1 );
          w.fill   = scratch.push_array<uint32>( room + 1 );
          w.best   = scratch.push_array<fp64>( room + 1 );
          w.eyes   = scratch.push_array<uint32>( room + 1 );
          w.room   = room;
        }
        if( points > w.points ) {
          uint32 room = w.points < 256 ? 256 : w.points;
          while( room < points ) {
            room *= 2;
          }
          w.chosen = scratch.push_array<uint32>( room );
          w.dist   = scratch.push_array<fp64>( room );
          w.points = room;
        }
      }

      // The expansion's point blocks, in a ring reused through the expansion instead of a new
      // block from the arena each step. The faces are handled in creation order and a face's
      // points only move to newer faces, so a block is dead once the expansion has passed every
      // face it was made for: blocks die first in, first out. The queue keeps each block's start
      // and the creation position (in the expansion's order) below which its faces lie; a block
      // that doesn't fit goes to the scratch arena instead.
      struct qh_block {
        usize start; // its position in the ring
        uint32      until; // its faces lie below this position in the expansion's order
      };
      struct qh_ring {
        col::block_ring<qh_point> points;
        col::fifo_queue<qh_block> blocks;
      };

      // From how many points the expansion keeps its blocks in a ring. Below it a block per step
      // from the arena is cheaper: the ring's queue costs a few nanoseconds a step, and a small
      // build's blocks are few kilobytes anyway (measured on Zen 5, 2026-12-14: the ring slows
      // 200-point builds 1-3% and speeds 1,000- to 5,000-point builds up to 1.1x in fresh
      // memory).
#if !defined( QH_RING_POINTS )
#define QH_RING_POINTS 500
#endif

      // A ring for n points: room for twice them (blocks hold dead points until the expansion
      // passes them) and a queue entry per step (each step takes one point as its eye) and the
      // first hand-out. Below QH_RING_POINTS an empty ring, which hands every block to the
      // arena.
      inline qh_ring qh_make_ring( usize n, mem::arena_ref scratch ) {
        const bool on = n >= QH_RING_POINTS;
        return qh_ring{
          col::block_ring<qh_point>( scratch, on ? 2 * n + 64 : 0 ),
          col::fifo_queue<qh_block>( scratch, on ? n + 2 : 0 )
        };
      }

      // A block of size points for faces below position until, the expansion having passed
      // every face below done.
      inline qh_point *qh_ring_block(
        qh_ring &r, uint32 size, usize done, uint32 until, mem::arena_ref scratch
      ) {
        if( r.points.cap == 0 ) {
          return scratch.push_array<qh_point>( size );
        }
        while( !r.blocks.empty() && r.blocks.front()->until <= done ) {
          r.blocks.pop();
        }
        r.points.release( r.blocks.empty() ? r.points.next : r.blocks.front()->start );
        qh_point *b = r.points.try_push( size );
        if( b == nullptr ) {
          return scratch.push_array<qh_point>( size );
        }
        r.blocks.push( qh_block{ r.points.next - size, until } );
        return b;
      }

      // Copies point q into its face's part of the block (or the slot after it, for none) and
      // keeps each face's furthest as its eye.
      inline void qh_place(
        const qh_point &q, uint32 c, fp64 d, uint32 nf, qh_point *block, qh_work &w
      ) {
        block[w.fill[c]] = q;
        w.fill[c] += c < nf ? 1 : 0;
        const bool better = d > w.best[c];
        w.eyes[c]         = better ? q.index : w.eyes[c];
        w.best[c]         = better ? d : w.best[c];
      }

      // Whether q lies over face f's triangle and at most m.outside off its plane, so within
      // m.outside of the hull.
      template <typename Mesh> bool qh_over_face( const Mesh &m, uint32 f, const vec3 &q ) {
        const fm_face &F = m.faces[f];
        const vec3    &a = m.points[F.v[0]], &b = m.points[F.v[1]], &c = m.points[F.v[2]];
        return fabs( dot( F.normal, q ) - F.offset ) <= m.outside &&
               dot( cross( b - a, q - a ), F.normal ) >= 0 &&
               dot( cross( c - b, q - b ), F.normal ) >= 0 &&
               dot( cross( a - c, q - c ), F.normal ) >= 0;
      }

      // Whether q lies within m.outside of an edge of face f.
      template <typename Mesh> bool qh_near_edge( const Mesh &m, uint32 f, const vec3 &q ) {
        const fm_face &F = m.faces[f];
        const vec3    &a = m.points[F.v[0]], &b = m.points[F.v[1]], &c = m.points[F.v[2]];
        const fp64     reach = m.outside * m.outside;
        return segment_distance_sqr( q, a, b ) <= reach ||
               segment_distance_sqr( q, b, c ) <= reach ||
               segment_distance_sqr( q, c, a ) <= reach;
      }

      // Hands `count` points to the faces w.faces[0 .. nf): each to the face it lies furthest
      // above, if more than m.outside, or to none. The faces that get any share one new block from
      // the ring (for faces below position until, the expansion having passed those below
      // done), each its points in order, and each gets its furthest point as its eye. The
      // points are `from`, or with `from` null the input itself, skipping the `skips` indices in
      // `skip`.
      //
      // The furthest face, kept without branches, rather than the first one above: the first
      // stops early but at an unpredictable face, and leaves points on faces that die sooner.
      template <typename Mesh>
      void qh_distribute(
        Mesh &m, uint32 nf, const qh_point *from, const vec3 *input, const uint32 *skip,
        uint32 skips, uint32 count, bool inside_mostly, qh_work &w, qh_ring &ring, usize done,
        uint32 until, mem::arena_ref scratch
      ) {
        qh_make_room( w, nf, count, scratch );
        const uint32 room = w.room;
        fp64        *nx = w.planes, *ny = nx + room, *nz = ny + room, *no = nz + room;
        for( uint32 c = 0; c < nf; ++c ) {
          const fm_face &f = m.faces[w.faces[c]];
          nx[c]            = f.normal.x;
          ny[c]            = f.normal.y;
          nz[c]            = f.normal.z;
          no[c]            = f.offset;
          w.counts[c]      = 0;
          w.best[c]        = -DBL_MAX;
          w.eyes[c]        = qh_none;
        }
        // Which face each point goes to, as w.chosen (nf for none), and its distance above it, as
        // w.dist. The input against the broad phase's polytope lies mostly below every face, so
        // that pass takes the few-above hint.
        {
          // Points and vec3s both start with x, y and z, 4 doubles apart.
          static_assert(
            sizeof( qh_point ) == 4 * sizeof( fp64 ) && sizeof( vec3 ) == 4 * sizeof( fp64 ),
            "points 4 doubles apart"
          );
          const fp64 *xyz = from != nullptr ? &from[0].x : &input[0].x;
          batch::furthest_planes(
            xyz, 4, count, nx, ny, nz, no, nf, m.eps, w.chosen, w.dist, inside_mostly
          );
          if( from == nullptr ) {
            for( uint32 k = 0; k < skips; ++k ) { // the points already in the hull go to no face
              if( skip[k] < count ) {
                w.chosen[skip[k]] = nf;
              }
            }
          }
          if( m.outside > m.eps ) {
            // The lean build: a point at most the tolerance above its furthest face counts as
            // inside only when it lies within the tolerance of the hull, which only grows: over
            // a face's triangle that it stands at most the tolerance above, or that near an
            // edge. Beyond a sharp edge (a sliver's) a point can lie far further from the hull
            // than above any plane. The furthest face is the first on a tie, so a point over the
            // other triangle of a flat side stands as far above it: the neighbours are tried too.
            for( uint32 i = 0; i < count; ++i ) {
              if( w.chosen[i] >= nf || w.dist[i] > m.outside ) {
                continue;
              }
              const uint32   f0 = w.faces[w.chosen[i]];
              const fm_face &F  = m.faces[f0];
              const vec3     q( xyz[4 * i], xyz[4 * i + 1], xyz[4 * i + 2] );
              const bool within = qh_over_face( m, f0, q ) || qh_over_face( m, F.n[0], q ) ||
                                  qh_over_face( m, F.n[1], q ) || qh_over_face( m, F.n[2], q ) ||
                                  qh_near_edge( m, f0, q );
              if( within ) {
                w.chosen[i] = nf;
              } else if( w.defer ) {
                w.deferred[w.deferred_count++] =
                  from != nullptr ? from[i] : qh_point{ q.x, q.y, q.z, i, 0 };
                w.chosen[i] = nf;
              }
            }
          }
          for( uint32 i = 0; i < count; ++i ) {
            w.counts[w.chosen[i]] += w.chosen[i] < nf ? 1 : 0;
          }
        }

        // One block for all the faces' points, each face's part in order, and one slot after it
        // that the points no face takes are written to, so the copy has no branch on them.
        uint32 total = 0;
        for( uint32 c = 0; c < nf; ++c ) {
          w.fill[c] = total;
          total += w.counts[c];
        }
        w.fill[nf]      = total;
        w.best[nf]      = -DBL_MAX;
        qh_point *block = qh_ring_block( ring, total + 1, done, until, scratch );
        if( from != nullptr ) {
          for( uint32 i = 0; i < count; ++i ) {
            qh_place( from[i], w.chosen[i], w.dist[i], nf, block, w );
          }
        } else {
          for( uint32 i = 0; i < count; ++i ) {
            qh_place(
              qh_point{ input[i].x, input[i].y, input[i].z, i, 0 }, w.chosen[i], w.dist[i], nf,
              block, w
            );
          }
        }
        for( uint32 c = 0; c < nf; ++c ) {
          fm_face &f     = m.faces[w.faces[c]];
          f.bucket_count = w.counts[c];
          f.bucket       = w.counts[c] > 0 ? block + ( w.fill[c] - w.counts[c] ) : nullptr;
          f.eye          = w.eyes[c];
        }
      }

      // How many opposite pairs of directions the broad phase uses: 7 (the 6 axes and the 8
      // corner diagonals) or 13 (all 26 directions with components in { -1, 0, 1 }). 7 was as
      // fast or faster on every input measured: half the sums, and a polytope with about half
      // the faces for the first pass to test.
#if !defined( QH_DIRECTION_PAIRS )
#define QH_DIRECTION_PAIRS 7
#endif
      constexpr int qh_pairs = QH_DIRECTION_PAIRS;

      // The points furthest in the 2 * qh_pairs directions (batch::direction_of_pair's first
      // qh_pairs, the first on a tie): extreme[k] along direction k, extreme[qh_pairs + k]
      // against it.
      inline void qh_extremes( const vec3 *points, usize n, uint32 *extreme ) {
        const batch::direction_extremes_res r = batch::direction_extremes( points, n, qh_pairs );
        for( int k = 0; k < qh_pairs; ++k ) {
          extreme[k]            = r.along[k];
          extreme[qh_pairs + k] = r.against[k];
        }
      }

      // Quickhull with the face mesh's lists, the processing queue and the polygons in blocks of
      // Large bytes and the search's lists in blocks of Small bytes.
      template <usize Large, usize Small, class Storage>
      qh_result quickhull_solid(
        const vec3 *points, usize n, uint32 i0, uint32 i1, uint32 i2, uint32 i3,
        const vec3 &nrm, fp64 eps, fp64 size, const uint32 *extreme, uint32 extremes, qh_target out,
        mem::arena_ref scratch
      );

      // A first tetrahedron for the lean build, its first three corners spanning a plane with
      // normal nrm. `ok` false if none was found that stands thick enough.
      struct qh_start {
        uint32 i[4];
        vec3   nrm;
        bool   ok;
      };

      // The points' bounding box: the first point smallest and the first largest along x, y and z
      // (at: smallest x, largest x, smallest y ...), its corners, and the largest | x |, | y |
      // and | z |.
      struct qh_box {
        uint32 at[6];
        vec3   low, high, most;
      };

      inline qh_box qh_box_of( const vec3 *p, usize n ) {
        // Pairs 0, 1 and 2 are z, y and x.
        const batch::direction_extremes_res e = batch::direction_extremes( p, n, 3 );
        qh_box                              r;
        for( int a = 0; a < 3; ++a ) {
          r.at[2 * a]     = e.against[2 - a];
          r.at[2 * a + 1] = e.along[2 - a];
        }
        r.low  = vec3( p[r.at[0]].x, p[r.at[2]].y, p[r.at[4]].z );
        r.high = vec3( p[r.at[1]].x, p[r.at[3]].y, p[r.at[5]].z );
        r.most = emax( r.high, -r.low );
        return r;
      }

      // The full scan's first triangle, and each point's distance from its first two corners'
      // line and from its plane, for the lean build's start to reuse, with the largest of each
      // (the plane's without the triangle's corners).
      struct qh_scan {
        uint32 i[3];
        fp64  *line;
        fp64  *plane;
        fp64   line_top;
        fp64   plane_top;
      };

      // The point furthest from the plane of the points i0, i1 and i2, which are left out:
      // rounding, or three corners almost in line, can put one of them furthest off. The distances
      // go to `distances` where given, the three corners' as -1.
      inline batch::furthest_point qh_fourth_corner(
        const vec3 *points, usize n, uint32 i0, uint32 i1, uint32 i2, const vec3 &nrm,
        fp64 *distances
      ) {
        batch::furthest_point r =
          batch::furthest_from_plane( points, n, points[i0], nrm, distances );
        if( r.index == i0 || r.index == i1 || r.index == i2 ) {
          r = { i0, -1 };
          for( usize i = 0; i < n; ++i ) {
            const fp64 d = fabs( dot( points[i] - points[i0], nrm ) );
            if( d > r.distance && i != i0 && i != i1 && i != i2 ) {
              r = { uint32( i ), d };
            }
          }
        }
        if( distances != nullptr ) {
          distances[i0] = distances[i1] = distances[i2] = -1;
        }
        return r;
      }

      // The lean build's start, for a solid input below the broad phase's size. A corner of the
      // first tetrahedron stays a vertex, and on a noisy flat side the extreme along an axis is
      // the noisiest point of the side, which the pruning would have left out: a box with noise
      // of 1e-4 kept two or more such points. So a point within `snap` (the tolerance) of the
      // best counts as a tie, and of the ties the one furthest from the bounding box's middle
      // is taken: on a side, its corner. For the third and fourth corners, only points at least
      // half as far out as the best tie, so that a thin input still gets a sound tetrahedron.
      // `axis`: the six axis extremes, smallest and largest x, y, z. The scan's distances are
      // reused while the corners they were measured from stay, and overwritten otherwise.
      inline qh_start qh_lean_start(
        const vec3 *points, usize n, const uint32 *axis, const vec3 &range, fp64 snap,
        fp64 eps, fp64 size, const qh_scan &scan
      ) {
        qh_start   r = { { 0, 0, 0, 0 }, vec3( 0, 0, 0 ), false };
        const vec3 mid =
          vec3(
            points[axis[0]].x + points[axis[1]].x, points[axis[2]].y + points[axis[3]].y,
            points[axis[4]].z + points[axis[5]].z
          ) *
          0.5;
        const fp64 sx = fmin( snap, 0.25 * range.x ), sy = fmin( snap, 0.25 * range.y );
        const fp64 sz       = fmin( snap, 0.25 * range.z );
        const fp64 bound[6] = { points[axis[0]].x + sx, points[axis[1]].x - sx,
                                points[axis[2]].y + sy, points[axis[3]].y - sy,
                                points[axis[4]].z + sz, points[axis[5]].z - sz };
        const batch::side_points at = batch::furthest_at_sides( points, n, mid, bound, axis );
        const uint32 *const      ext = at.index;
        uint32 i0 = ext[0], i1 = ext[0];
        fp64   best = -1;
        for( uint32 a = 0; a < 6; ++a ) {
          for( uint32 b = a + 1; b < 6; ++b ) {
            const vec3 e = points[ext[b]] - points[ext[a]];
            if( dot( e, e ) > best ) {
              best = dot( e, e );
              i0   = ext[a];
              i1   = ext[b];
            }
          }
        }
        if( best <= eps * eps ) {
          return r;
        }
        const bool same_line = i0 == scan.i[0] && i1 == scan.i[1];
        const vec3 u         = norm( points[i1] - points[i0] );
        best =
          same_line ? scan.line_top :
                      batch::furthest_from_line( points, n, points[i0], u, scan.line ).distance;
        const batch::furthest_point third = batch::furthest_from_point(
          points, n, mid, scan.line, fmax( best - snap, 0.5 * best )
        );
        const uint32 i2   = third.distance < 0 ? i0 : third.index;
        const fp64   high = third.distance < 0 ? 0 : scan.line[i2];
        if( high <= eps ) {
          return r;
        }
        const bool same_plane = same_line && i2 == scan.i[2];
        const vec3 nrm        = qh_plane_normal( points[i0], points[i1], points[i2] );
        best = same_plane ? scan.plane_top :
                            qh_fourth_corner( points, n, i0, i1, i2, nrm, scan.plane ).distance;
        // The corners' distances are -1, below the floor.
        const batch::furthest_point fourth = batch::furthest_from_point(
          points, n, mid, scan.plane, fmax( best - snap, 0.5 * best )
        );
        const uint32 i3  = fourth.distance < 0 ? i0 : fourth.index;
        const fp64   off = fourth.distance < 0 ? 0 : scan.plane[i3];
        if( off <= eps * ( 1 + 2 * size / high ) ) {
          return r;
        }
        r = qh_start{ { i0, i1, i2, i3 }, nrm, true };
        return r;
      }

      template <usize Large, usize Small, class Storage = fm_blocks<Large, Small>>
      qh_result quickhull_sized(
        const vec3 *points, usize n, qh_target out, mem::arena_ref scratch, bool prune,
        usize broad_points
      ) {
        STYX_HOOK_QUICKHULL_PHASE( 0 );
        // From broad_points points up (quickhull_options, hull.h), the broad phase: the points
        // furthest in the 2 * qh_pairs directions of qh_extremes (hull vertices) give the tolerance
        // and the first simplex, and are added to it before the first pass drops the points inside.
        // Below, the extremes cost more than they save.
        uint32 extreme[26];
        uint32 unique = 0;
        // The extremes would go in ahead of a count budget, so it builds without them.
        bool   broad  = prune && n >= broad_points && out.vertex_limit == 0 && out.face_limit == 0;
        qh_box box; // of all the points, below broad_points
        fp64   mx = 0, my = 0, mz = 0;
        vec3   range( 0, 0, 0 ); // the bounding box's sides
        if( broad ) {
          qh_extremes( points, n, extreme );
          // z, y and x are directions 0, 1 and 2, their largest at k, smallest at qh_pairs + k.
          mx    = fmax( fabs( points[extreme[2]].x ), fabs( points[extreme[qh_pairs + 2]].x ) );
          my    = fmax( fabs( points[extreme[1]].y ), fabs( points[extreme[qh_pairs + 1]].y ) );
          mz    = fmax( fabs( points[extreme[0]].z ), fabs( points[extreme[qh_pairs]].z ) );
          range = vec3(
            points[extreme[2]].x - points[extreme[qh_pairs + 2]].x,
            points[extreme[1]].y - points[extreme[qh_pairs + 1]].y,
            points[extreme[0]].z - points[extreme[qh_pairs]].z
          );
          for( int a = 0; a < 2 * qh_pairs; ++a ) {
            bool seen = false;
            for( uint32 b = 0; b < unique; ++b ) {
              seen = seen || extreme[b] == extreme[a];
            }
            if( !seen ) {
              extreme[unique++] = extreme[a];
            }
          }
        } else {
          box   = qh_box_of( points, n );
          mx    = box.most.x;
          my    = box.most.y;
          mz    = box.most.z;
          range = box.high - box.low;
        }
        fp64       eps  = 3 * ( mx + my + mz ) * DBL_EPSILON * out.margin;
        const fp64 size = 0.5 * len( range ); // half the bounding box's diagonal

        // The first simplex: the two furthest apart of the candidates (the distinct extremes, or
        // the six axis extremes), the point furthest from their line, the point furthest from
        // their plane, among the extremes first. Each smaller than eps among all the points
        // means they are a point, a segment or flat.
        const uint32 *cand  = broad ? extreme : box.at;
        const uint32  ncand = broad ? unique : 6;
        uint32        i0 = cand[0], i1 = cand[0];
        fp64          best = -1;
        for( uint32 a = 0; a < ncand; ++a ) {
          for( uint32 b = a + 1; b < ncand; ++b ) {
            const vec3 e = points[cand[b]] - points[cand[a]];
            const fp64 d = dot( e, e );
            if( d > best ) {
              best = d;
              i0   = cand[a];
              i1   = cand[b];
            }
          }
        }
        if( best <= eps * eps ) {
          uint32 one = 0;
          return qh_write(
            points, n, qh_polys( scratch, 0, 0 ), &one, 1, 0, 0, points[0], out, scratch
          );
        }
        if( broad ) {
          const vec3 eu   = norm( points[i1] - points[i0] );
          uint32     e2   = i0;
          fp64       far2 = -1;
          for( uint32 a = 0; a < unique; ++a ) {
            const fp64 d = qh_line_distance( points[extreme[a]], points[i0], eu );
            if( d > far2 ) {
              far2 = d;
              e2   = extreme[a];
            }
          }
          // The lean build's corners stand more than its tolerance off: a corner of the first
          // tetrahedron stays a vertex, and one the pruning would have left out (a copy of
          // another corner a little off it, when no extreme falls in the true corner's
          // direction) makes a needle of the hull there. The scan over all the points below
          // finds the true corner.
          const fp64 off = out.full ? 0 : out.tolerance * size;
          if( far2 > eps && far2 > off ) {
            const vec3 en   = qh_plane_normal( points[i0], points[i1], points[e2] );
            uint32     e3   = i0;
            fp64       far3 = -1;
            for( uint32 a = 0; a < unique; ++a ) {
              const fp64 d = fabs( dot( points[extreme[a]] - points[i0], en ) );
              if( d > far3 ) {
                far3 = d;
                e3   = extreme[a];
              }
            }
            if(
              far3 > eps * ( 1 + 2 * size / far2 ) && far3 > off && e3 != i0 && e3 != i1 && e3 != e2
            ) {
              return quickhull_solid<Large, Small, Storage>(
                points, n, i0, i1, e2, e3, en, eps, size, extreme, unique, out, scratch
              );
            }
          }
        }
        // The lean build's start reuses these passes' distances (qh_lean_start).
        const bool        lean_start = !broad && !out.full && out.tolerance > 0;
        const usize mark       = scratch.pos();
        qh_scan           scan       = { { 0, 0, 0 }, nullptr, nullptr, 0, 0 };
        if( lean_start ) {
          scan.line  = scratch.push_array<fp64>( n );
          scan.plane = scratch.push_array<fp64>( n );
        }
        vec3   u  = norm( points[i1] - points[i0] );
        const batch::furthest_point third =
          batch::furthest_from_line( points, n, points[i0], u, scan.line );
        const uint32 i2 = third.index;
        best            = third.distance;
        if( best <= eps ) {
          scratch.pop( scratch.pos() - mark );
          // A segment: its ends are the extremes along the line.
          uint32 lo = i0, hi = i0;
          for( usize i = 0; i < n; ++i ) {
            fp64 t = dot( points[i] - points[i0], u );
            lo     = t < dot( points[lo] - points[i0], u ) ? uint32( i ) : lo;
            hi     = t > dot( points[hi] - points[i0], u ) ? uint32( i ) : hi;
          }
          uint32 ends[2] = { lo, hi };
          vec3   mid     = ( points[lo] + points[hi] ) * 0.5;
          return qh_write( points, n, qh_polys( scratch, 0, 0 ), ends, 2, 1, 0, mid, out, scratch );
        }
        // The plane's normal is good to about eps over i2's distance from the line, so a point
        // must stand further off than that error over the points' extent; one of the three can
        // measure furthest off (a needle's: two pairs of points each almost one), and is never
        // the fourth corner.
        const vec3 nrm  = qh_plane_normal( points[i0], points[i1], points[i2] );
        const fp64 high = best;
        const batch::furthest_point fourth =
          qh_fourth_corner( points, n, i0, i1, i2, nrm, scan.plane );
        const uint32 i3 = fourth.index;
        best            = fourth.distance;
        if( best <= eps * ( 1 + 2 * size / high ) ) {
          scratch.pop( scratch.pos() - mark );
          return qh_flat( points, n, i0, i1, nrm, eps, out, scratch );
        }
        if( lean_start ) {
          scan.i[0] = i0;
          scan.i[1] = i1;
          scan.i[2] = i2;
          scan.line_top  = high;
          scan.plane_top = best;
          const qh_start st =
            qh_lean_start( points, n, box.at, range, out.tolerance * size, eps, size, scan );
          scratch.pop( scratch.pos() - mark );
          if( st.ok ) {
            return quickhull_solid<Large, Small, Storage>(
              points, n, st.i[0], st.i[1], st.i[2], st.i[3], st.nrm, eps, size, extreme, 0, out,
              scratch
            );
          }
        }
        return quickhull_solid<Large, Small, Storage>(
          points, n, i0, i1, i2, i3, nrm, eps, size, extreme, broad ? unique : 0, out, scratch
        );
      }

      // ---- Quickhull's phases, each a helper (all inline) ---------------------------------------

      // The tetrahedron i0, i1, i2, i3 (the first three span a plane with normal nrm, the fourth
      // off it), wound so that each face looks away from the fourth corner, its faces linked
      // and listed in `order`. Its four face slots.
      struct qh_tet {
        uint32 face[4];
      };

      template <class Mesh, class Order>
      STYX_FORCE_INLINE qh_tet qh_tetrahedron(
        Mesh &m, uint32 i0, uint32 i1, uint32 i2, uint32 i3, const vec3 &nrm, Order &order
      ) {
        if( dot( m.points[i3] - m.points[i0], nrm ) > 0 ) {
          util::swap( i1, i2 );
        }
        qh_tet t = {
          { m.add_face( i0, i1, i2 ), m.add_face( i0, i3, i1 ), m.add_face( i1, i3, i2 ),
            m.add_face( i2, i3, i0 ) }
        };
        const uint32 *tet = t.face;
        for( int a = 0; a < 4; ++a ) {
          order.push( fm_born{ tet[a], m.faces[tet[a]].born } );
        }
        // Each face's edge e borders the face that shares its two corners.
        for( int a = 0; a < 4; ++a ) {
          for( int e = 0; e < 3; ++e ) {
            uint32 p = m.faces[tet[a]].v[e], q = m.faces[tet[a]].v[( e + 1 ) % 3];
            for( int b = 0; b < 4; ++b ) {
              for( int k = 0; k < 3 && b != a; ++k ) {
                if( m.faces[tet[b]].v[k] == q && m.faces[tet[b]].v[( k + 1 ) % 3] == p ) {
                  m.faces[tet[a]].n[e] = tet[b];
                }
              }
            }
          }
        }
        return t;
      }

      // The points already in the hull before the first hand-out: the tetrahedron's corners and
      // the extremes added to it. The hand-out skips them: a vertex lies on its faces, but
      // rounding can put it a little above a coplanar neighbour, which would add it again.
      struct qh_added {
        uint32 point[4 + 26];
        uint32 count;
      };

      // The broad phase's insertion: the extremes (hull vertices) are added to the tetrahedron
      // furthest first, as Quickhull picks its points; each keeps the face it lies furthest
      // above, rechecked against the new faces after each addition (or all of them when its
      // face died). One a face doesn't see by more than eps is inside for good.
      template <class Mesh, class Order>
      STYX_FORCE_INLINE qh_added qh_insert_extremes(
        Mesh &m, const vec3 *points, uint32 i0, uint32 i1, uint32 i2, uint32 i3,
        const qh_tet &tetra, const uint32 *extreme, uint32 extremes, fp64 eps, Order &order
      ) {
        const uint32 *tet   = tetra.face;
        qh_added      added = { { i0, i1, i2, i3 }, 4 };
        uint32        cand[26];
        fm_born       cand_face[26];
        fp64          cand_dist[26];
        uint32        candidates = 0;
        for( uint32 a = 0; a < extremes; ++a ) {
          const uint32 p    = extreme[a];
          bool         seen = p == i0 || p == i1 || p == i2 || p == i3;
          for( uint32 b = 0; b < candidates; ++b ) {
            seen = seen || cand[b] == p;
          }
          if( !seen ) {
            cand[candidates++] = p;
          }
        }
        for( uint32 a = 0; a < candidates; ++a ) {
          cand_dist[a] = -DBL_MAX;
          cand_face[a] = fm_born{ qh_none, 0 };
          for( int t = 0; t < 4; ++t ) {
            const fp64 d = m.distance( tet[t], points[cand[a]] );
            if( d > cand_dist[a] ) {
              cand_dist[a] = d;
              cand_face[a] = fm_born{ tet[t], m.faces[tet[t]].born };
            }
          }
        }
        for( ;; ) {
          uint32 pick = qh_none;
          fp64   most = eps;
          for( uint32 a = 0; a < candidates; ++a ) {
            if( cand_dist[a] > most ) {
              most = cand_dist[a];
              pick = a;
            }
          }
          if( pick == qh_none ) {
            break;
          }
          const uint32 p = cand[pick];
          if( !m.find_horizon( cand_face[pick].face, points[p] ) ) {
            break;
          }
          m.add_cone( p );
          added.point[added.count++] = p;
          cand[pick]                 = cand[--candidates];
          cand_face[pick]            = cand_face[candidates];
          cand_dist[pick]            = cand_dist[candidates];
          for( usize c = 0; c < m.cone.count; ++c ) {
            order.push( fm_born{ m.cone[c], m.faces[m.cone[c]].born } );
          }
          for( uint32 a = 0; a < candidates; ++a ) {
            // Only the new faces are looked at. One whose face died and that no new face sees
            // is left out here; if it lies outside, the steps below add it like any point.
            const fm_face &cf = m.faces[cand_face[a].face];
            if( cf.born != cand_face[a].born || !cf.alive ) {
              cand_dist[a] = -DBL_MAX;
            }
            {
              for( usize c = 0; c < m.cone.count; ++c ) {
                const fp64 d = m.distance( m.cone[c], points[cand[a]] );
                if( d > cand_dist[a] ) {
                  cand_dist[a] = d;
                  cand_face[a] = fm_born{ m.cone[c], m.faces[m.cone[c]].born };
                }
              }
            }
          }
        }
        return added;
      }

      // The first hand-out: each point to the polytope's face it lies furthest above, if any
      // (the points already in it skipped).
      template <class Mesh, class Order>
      STYX_FORCE_INLINE void qh_first_handout(
        Mesh &m, const vec3 *points, usize n, const qh_added &added, bool inside_mostly,
        const Order &order, qh_work &work, qh_ring &ring, mem::arena_ref scratch
      ) {
        uint32 nf0 = 0;
        qh_make_room( work, uint32( order.count ), uint32( n ), scratch );
        for( usize k = 0; k < order.count; ++k ) {
          const fm_born fb = order[k];
          if( m.faces[fb.face].born == fb.born && m.faces[fb.face].alive ) {
            work.faces[nf0++] = fb.face;
          }
        }
        qh_distribute(
          m, nf0, nullptr, points, added.point, added.count, uint32( n ), inside_mostly, work, ring,
          0, uint32( order.count ), scratch
        );
      }

      // The expansion: each face with points, in creation order, gives a step: its furthest
      // point (the eye), the faces the eye sees and their horizon, the fan from the horizon to
      // the eye in their place, and their points handed to the fan.
      template <class Mesh, class Order>
      STYX_FORCE_INLINE void qh_expand(
        Mesh &m, const vec3 *points, usize n, Order &order, qh_work &work, qh_ring &ring,
        mem::arena_ref scratch
      ) {
        qh_point *taken = scratch.push_array<qh_point>( n ); // a step's points to hand on
        // Faces in creation order: a face's points only ever move to newer faces, so one pass
        // over the growing list finishes the hull.
        for( usize k = 0; k < order.count; ++k ) {
          const fm_born  fb = order[k];
          const fm_face &ff = m.faces[fb.face];
          if( ff.born != fb.born || !ff.alive || ff.bucket_count == 0 ) {
            continue;
          }
          const uint32 eye = ff.eye;
          if( !m.find_horizon( fb.face, points[eye] ) ) {
            return;
          }

          // The seen faces' points, apart from the eye, need new faces.
          uint32 nt = 0;
          for( usize v = 0; v < m.visible.count; ++v ) {
            fm_face &vf = m.faces[m.visible[v]];
            for( uint32 j = 0; j < vf.bucket_count; ++j ) {
              taken[nt] = vf.bucket[j];
              nt += vf.bucket[j].index != eye ? 1 : 0;
            }
            vf.bucket       = nullptr;
            vf.bucket_count = 0;
          }

          m.add_cone( eye );
          const uint32 nc = uint32( m.cone.count );
          qh_make_room( work, nc, nt, scratch );
          for( uint32 c = 0; c < nc; ++c ) {
            work.faces[c] = m.cone[c];
            order.push( fm_born{ m.cone[c], m.faces[m.cone[c]].born } );
          }
          // Face k's points are in taken, so the expansion has passed every face up to k.
          qh_distribute(
            m, nc, taken, points, nullptr, 0, nt, false, work, ring, k + 1, uint32( order.count ),
            scratch
          );
        }
      }

      // A face waiting in the budgeted expansion, keyed by its eye's distance above it.
      struct qh_waiting {
        fp64   dist;
        uint32 face;
        uint32 born;
      };

      struct qh_furthest {
        bool before( const qh_waiting &a, const qh_waiting &b ) const { return a.dist > b.dist; }
      };

      template <class Mesh, class Heap> void qh_wait( const Mesh &m, uint32 f, Heap &heap ) {
        const fm_face &ff = m.faces[f];
        if( ff.bucket_count > 0 ) {
          const fp64 d = dot( ff.normal, m.points[ff.eye] ) - ff.offset;
          heap.push( qh_waiting{ d, f, ff.born } );
        }
      }

      // The expansion with a count budget: the furthest point of all is added each step, as
      // Jolt and Box3D do, so that stopping early leaves the closest hull of that size this
      // greedy order gives. A step that would take the triangulated hull over vertex_limit
      // vertices (V = F / 2 + 2 on a closed triangle mesh) or face_limit triangles is not taken,
      // and the build ends there; returns whether it did. The faces are not handled in creation
      // order, so the ring's blocks are never given back (until 0): a block that doesn't fit goes
      // to the arena.
      template <class Mesh, class Order>
      bool qh_expand_budget(
        Mesh &m, const vec3 *points, usize n, Order &order, qh_work &work, qh_ring &ring,
        const qh_target &out, mem::arena_ref scratch
      ) {
        typedef col::block_array<qh_waiting, 1024> waiting;
        qh_point *taken = scratch.push_array<qh_point>( n );
        uint32    faces = 0;
        col::heap<qh_waiting, qh_furthest, waiting> heap{ waiting( scratch ) };
        for( usize k = 0; k < order.count; ++k ) {
          const fm_born fb = order[k];
          if( m.faces[fb.face].born == fb.born && m.faces[fb.face].alive ) {
            ++faces;
            qh_wait( m, fb.face, heap );
          }
        }
        const uint32 vertex_limit =
          out.vertex_limit == 0 ? 0 : ( out.vertex_limit < 4 ? 4 : out.vertex_limit );
        const uint32 face_limit =
          out.face_limit == 0 ? 0 : ( out.face_limit < 4 ? 4 : out.face_limit );
        while( heap.count() > 0 ) {
          const qh_waiting w  = heap.pop();
          const fm_face   &ff = m.faces[w.face];
          if( ff.born != w.born || !ff.alive || ff.bucket_count == 0 ) {
            continue;
          }
          const uint32 eye = ff.eye;
          if( !m.find_horizon( w.face, points[eye] ) ) {
            return false;
          }
          const uint32 next = faces - uint32( m.visible.count ) + uint32( m.horizon.count );
          if(
            ( vertex_limit > 0 && next / 2 + 2 > vertex_limit ) ||
            ( face_limit > 0 && next > face_limit )
          ) {
            return true;
          }
          faces     = next;
          uint32 nt = 0;
          for( usize v = 0; v < m.visible.count; ++v ) {
            fm_face &vf = m.faces[m.visible[v]];
            for( uint32 j = 0; j < vf.bucket_count; ++j ) {
              taken[nt] = vf.bucket[j];
              nt += vf.bucket[j].index != eye ? 1 : 0;
            }
            vf.bucket       = nullptr;
            vf.bucket_count = 0;
          }
          m.add_cone( eye );
          const uint32 nc = uint32( m.cone.count );
          qh_make_room( work, nc, nt, scratch );
          for( uint32 c = 0; c < nc; ++c ) {
            work.faces[c] = m.cone[c];
            order.push( fm_born{ m.cone[c], m.faces[m.cone[c]].born } );
          }
          qh_distribute( m, nc, taken, points, nullptr, 0, nt, false, work, ring, 0, 0, scratch );
          for( uint32 c = 0; c < nc; ++c ) {
            qh_wait( m, m.cone[c], heap );
          }
        }
        return false;
      }

      // The live faces in creation order, numbered from 0: `live` maps a number to its slot,
      // `number` a slot to its number.
      struct qh_live {
        uint32 *live;
        uint32 *number;
        uint32  count;
      };

      // live and number have room for every face slot.
      template <class Mesh, class Order>
      STYX_FORCE_INLINE qh_live
        qh_live_faces( const Mesh &m, const Order &order, uint32 *live, uint32 *number ) {
        qh_live r = { live, number, 0 };
        for( usize k = 0; k < order.count; ++k ) {
          const fm_born fb = order[k];
          if( m.faces[fb.face].born == fb.born && m.faces[fb.face].alive ) {
            r.number[fb.face] = r.count;
            r.live[r.count++] = fb.face;
          }
        }
        return r;
      }

      // The coplanar merge: neighbouring triangles that lie in one plane, across an edge where
      // the far corner of one is no more than eps below the plane of the other, the
      // better-shaped one. Union-find, each group named by its oldest face (group[f], by
      // number). merged[f]: whether any merge touched the face; one that none did is a group
      // of its own (groups are joined across edges), and its polygon is its triangle. `any`:
      // whether any merge happened at all; without one every polygon is a triangle.
      struct qh_groups {
        uint32 *group;
        uint8  *merged;
        bool    any;
      };

      // Whether a triangle keeps its corners: none within eps of the segment between the other
      // two. Its nearest corner is the one across its longest edge, at the height onto that
      // edge, whose foot lies inside it (the angles at a longest edge's ends are acute); so the
      // polygon check's three distances, each with a division, are one comparison of the area
      // against the longest edge, the same answer. A triangle that loses a corner is dropped.
      STYX_FORCE_INLINE bool qh_triangle_keeps(
        const vec3 &a, const vec3 &b, const vec3 &c, fp64 eps2
      ) {
        const vec3 ab = b - a, bc = c - b, ca = a - c;
        const fp64 l0 = len_sqr( ab ), l1 = len_sqr( bc ), l2 = len_sqr( ca );
        const fp64 longest = l0 > l1 ? ( l0 > l2 ? l0 : l2 ) : ( l1 > l2 ? l1 : l2 );
        // height^2 = |ab x ac|^2 / longest, against eps^2.
        return len_sqr( cross( ab, ca ) ) > eps2 * longest;
      }

      // Whether face f (slot s) is a sliver for the exact merge: under 1024 eps high over its
      // longest edge, so that its plane is good to only about 1e-3. Worked out once per face,
      // when an edge of it merges, and kept in `slim`.
      template <class Mesh>
      STYX_FORCE_INLINE bool qh_slim(
        const Mesh &m, const vec3 *points, uint32 s, uint8 *slim, uint32 f, fp64 eps
      ) {
        if( slim[f] == 0 ) {
          const fm_face &x = m.faces[s];
          const fp64     h = 1024 * eps;
          slim[f] =
            qh_triangle_keeps( points[x.v[0]], points[x.v[1]], points[x.v[2]], h * h ) ? 1 : 2;
        }
        return slim[f] == 2;
      }

      template <class Mesh>
      STYX_FORCE_INLINE qh_groups qh_merge_coplanar(
        const Mesh &m, const vec3 *points, const qh_live &lf, fp64 eps, mem::arena_ref scratch
      ) {
        const uint32  nf         = lf.count;
        const uint32 *live       = lf.live;
        const uint32 *number     = lf.number;
        uint32       *group      = scratch.push_array<uint32>( nf );
        uint8        *merged     = scratch.push_array<uint8>( nf );
        bool          any        = false;
        uint8        *slim       = scratch.push_array_zeroed<uint8>( nf ); // 0 unknown, 1 no, 2 yes
        uint32       *host       = scratch.push_array<uint32>( nf ); // a sliver's group to join
        fp64         *host_shape = scratch.push_array<fp64>( nf );
        for( usize f = 0; f < nf; ++f ) {
          group[f]  = uint32( f );
          merged[f] = 0;
          host[f]   = qh_none;
        }
        // Each edge once, from its lower-numbered face: written every time, kept by advancing
        // the count only then (no branch on the order of the faces' numbers).
        struct qh_merge_edge {
          uint32 f, g, sf, sg, far_f, far_g;
        };
        qh_merge_edge *edges = scratch.push_array<qh_merge_edge>( 3 * usize( nf ) / 2 + 2 );
        usize    ne    = 0;
        for( uint32 f = 0; f < nf; ++f ) {
          const uint32   sf = live[f];
          const fm_face &x  = m.faces[sf];
          for( uint32 e = 0; e < 3; ++e ) {
            const uint32   sg = x.n[e];
            const fm_face &y  = m.faces[sg];
            qh_merge_edge &q  = edges[ne];
            q.f               = f;
            q.g               = number[sg];
            q.sf              = sf;
            q.sg              = sg;
            q.far_f           = x.v[( e + 2 ) % 3];
            const uint32 ge   = m.edge_to( sg, sf );
            q.far_g           = y.v[( ge + 2 ) % 3];
            ne += q.g > f ? 1 : 0;
          }
        }
        // Each edge's far corners against the other face's plane, in a pass of their own: the
        // loads of every edge's records overlap, with no branch between them.
        fp64 *by_f_dist = scratch.push_array<fp64>( ne + 1 );
        fp64 *by_g_dist = scratch.push_array<fp64>( ne + 1 );
        for( usize k = 0; k < ne; ++k ) {
          by_f_dist[k] = m.distance( edges[k].sf, points[edges[k].far_g] );
          by_g_dist[k] = m.distance( edges[k].sg, points[edges[k].far_f] );
        }
        for( usize k = 0; k < ne; ++k ) {
          const qh_merge_edge &q = edges[k];
          const uint32         f = q.f, g = q.g, sf = q.sf, sg = q.sg;
          // Both planes first: within eps of each other's (every edge of a sphere's hull, far
          // apart) the shapes, each a square root and a division, aren't needed. A triangle's
          // plane is only good to about eps over its shape (the sine of its smallest angle), so
          // near that, judged by the better-shaped triangle's plane, within eps over its shape (at
          // most 64 eps): a thin triangle's plane can reject a coplanar neighbour (a prism's cap,
          // split by Quickhull into slivers between consecutive rim points), and a face left out
          // of the group round it would leave a vertex of the group's outline with only two
          // neighbours, where a climb stops.
          const fp64 df = by_f_dist[k], dg = by_g_dist[k];
          bool       merge = df > -eps && dg > -eps;
          if( !merge && ( df > -64 * eps || dg > -64 * eps ) ) {
            const fp64 shape_f = qh_shape( m, points, sf ), shape_g = qh_shape( m, points, sg );
            const fp64 shape = fmax( fmax( shape_f, shape_g ), 1.0 / 64 );
            merge            = ( shape_f >= shape_g ? df : dg ) > -eps / shape;
          }
          // A sliver (a face under 1024 eps high, its plane good to only about 1e-3) can lie
          // within eps of the planes of neighbours that are not coplanar, and join them all
          // into one bent group: it joins no group here, only its best-shaped mergeable
          // neighbour's below.
          if( merge ) {
            const bool slim_f = qh_slim( m, points, sf, slim, f, eps );
            const bool slim_g = qh_slim( m, points, sg, slim, g, eps );
            if( slim_f || slim_g ) {
              if(
                slim_f && !slim_g &&
                ( host[f] == qh_none || qh_shape( m, points, sg ) > host_shape[f] )
              ) {
                host[f]       = g;
                host_shape[f] = qh_shape( m, points, sg );
              }
              if(
                slim_g && !slim_f &&
                ( host[g] == qh_none || qh_shape( m, points, sf ) > host_shape[g] )
              ) {
                host[g]       = f;
                host_shape[g] = qh_shape( m, points, sf );
              }
              continue;
            }
            any       = true;
            merged[f] = 1;
            merged[g] = 1;
            uint32 a = f, b = g;
            while( group[a] != a ) {
              a = group[a];
            }
            while( group[b] != b ) {
              b = group[b];
            }
            if( a < b ) {
              group[b] = a;
            } else {
              group[a] = b;
            }
          }
        }
        for( uint32 f = 0; f < nf; ++f ) {
          const uint32 g = host[f];
          if( g == qh_none ) {
            continue;
          }
          any       = true;
          merged[f] = 1;
          merged[g] = 1;
          uint32 b  = g;
          while( group[b] != b ) {
            b = group[b];
          }
          group[f] = b; // f was alone: nothing else hangs on it
        }
        for( usize f = 0; f < nf && any; ++f ) {
          uint32 r = uint32( f );
          while( group[r] != r ) {
            r = group[r];
          }
          group[f] = r;
        }
        return qh_groups{ group, merged, any };
      }

      // A lone triangle's polygon: its corners from v[0], where the polygon walk would start,
      // and its face's normal (the area sum normalised); nothing if it loses a corner.
      STYX_FORCE_INLINE void qh_push_triangle(
        qh_polys &polys, const fm_face &x, const vec3 *points, fp64 eps2
      ) {
        if( qh_triangle_keeps( points[x.v[0]], points[x.v[1]], points[x.v[2]], eps2 ) ) {
          polys.verts.push( x.v[0] );
          polys.verts.push( x.v[1] );
          polys.verts.push( x.v[2] );
          polys.close( x.normal );
        }
      }

      // Each group's polygon: its boundary edges, chained end to start, from the first one
      // found; collinear corners dropped. The normal sums the triangles' area vectors. From a
      // boundary edge the next one starts at its end: turn around that corner through the
      // group's faces until an edge leaves the group.
      template <class Mesh>
      STYX_FORCE_INLINE qh_polys qh_polygons(
        const Mesh &m, const vec3 *points, usize n, const qh_live &lf,
        const qh_groups &groups, fp64 eps, mem::arena_ref scratch
      ) {
        const uint32  nf     = lf.count;
        const uint32 *live   = lf.live;
        const uint32 *number = lf.number;
        const uint32 *group  = groups.group;
        const uint8  *merged = groups.merged;
        const fp64    eps2   = eps * eps;
        qh_polys      polys( scratch, nf, 3 * nf );
        if( !groups.any ) {
          // Nothing merged: every polygon is its triangle, and the groups' areas, boundaries
          // and walks are not needed.
          for( uint32 r = 0; r < nf; ++r ) {
            qh_push_triangle( polys, m.faces[live[r]], points, eps2 );
          }
          return polys;
        }
        vec3   *area       = scratch.push_array<vec3>( nf );
        uint32 *start_face = scratch.push_array<uint32>( nf ); // the first boundary edge's face
        uint32 *start_edge = scratch.push_array<uint32>( nf ); // and its edge
        uint32 *boundary   = scratch.push_array<uint32>( nf ); // its boundary edges
        for( usize f = 0; f < nf; ++f ) {
          area[f]       = vec3( 0, 0, 0 );
          start_face[f] = qh_none;
          boundary[f]   = 0;
        }
        for( uint32 f = 0; f < nf; ++f ) {
          if( merged[f] == 0 ) {
            continue; // its own triangle, below
          }
          const fm_face &x = m.faces[live[f]];
          uint32         r = group[f];
          area[r] += cross( points[x.v[1]] - points[x.v[0]], points[x.v[2]] - points[x.v[0]] );
          for( uint32 e = 0; e < 3; ++e ) {
            if( group[number[x.n[e]]] != r ) {
              boundary[r] += 1;
              if( start_face[r] == qh_none ) {
                start_face[r] = f;
                start_edge[r] = e;
              }
            }
          }
        }
        uint32 *loop = scratch.push_array<uint32>( n + 1 );
        uint8  *loop_poly =
          scratch.push_array_zeroed<uint8>( nf ); // a group's outline, not a triangle
        for( uint32 r = 0; r < nf; ++r ) {
          if( merged[r] == 0 ) {
            qh_push_triangle( polys, m.faces[live[r]], points, eps2 );
            continue;
          }
          if( start_face[r] == qh_none ) {
            continue; // not a group's oldest face
          }
          usize k = 0;
          uint32      f = start_face[r], e = start_edge[r];
          do {
            loop[k++] = m.faces[live[f]].v[e];
            uint32 ee = ( e + 1 ) % 3; // the next edge, from this one's end
            for( ;; ) {
              const uint32 g = number[m.faces[live[f]].n[ee]];
              if( group[g] != r ) {
                break;
              }
              ee = ( m.edge_to( live[g], live[f] ) + 1 ) % 3;
              f  = g;
            }
            e = ee;
          } while( ( f != start_face[r] || e != start_edge[r] ) && k <= n );
          if( k != boundary[r] ) {
            // More than one boundary loop (a group round a face it left out, or one meeting
            // itself at a corner): no polygon, so its triangles each give their own.
            for( uint32 t = 0; t < nf; ++t ) {
              if( group[t] == r ) {
                qh_push_triangle( polys, m.faces[live[t]], points, eps2 );
              }
            }
            continue;
          }
          for( usize i = 0; i < k; ++i ) {
            polys.verts.push( loop[i] );
          }
          loop_poly[polys.count()] = 1;
          polys.close( norm( area[r] ) );
        }

        // The group outlines' corners where they run straight on, dropped. A vertex where more
        // than two polygons meet is a corner of the others and stays (dropped from this outline
        // alone it would leave a T-junction). One on exactly two outlines lies on the line where
        // their planes meet and goes whatever rounding says: kept, its two neighbours both
        // along that line, a climb would stop there. One on a lone triangle too is dropped only
        // within eps of the line through its neighbours (squared, against eps squared: no square
        // root per corner). The neighbours are carried along rather than found by two divisions
        // (% k) per corner, and the polygons compacted in place. Each vertex counts its outline
        // corners in the low half and its triangle corners in the high half.
        uint32 *corners = scratch.push_array_zeroed<uint32>( n );
        for( usize q = 0; q < polys.count(); ++q ) {
          const uint32 add = loop_poly[q] != 0 ? 1u : 0x10000u;
          for( uint32 i = polys.first[q]; i < polys.first[q + 1]; ++i ) {
            corners[polys.verts[i]] += add;
          }
        }
        usize to = 0, kept_polys = 0;
        for( usize q = 0; q < polys.count(); ++q ) {
          const uint32      b = polys.first[q], e = polys.first[q + 1];
          const usize start = to;
          if( loop_poly[q] == 0 ) {
            for( uint32 i = b; i < e; ++i ) {
              polys.verts[to++] = polys.verts[i];
            }
          } else {
            const usize k    = e - b;
            uint32            prev = polys.verts[e - 1], cur = polys.verts[b];
            uint32            first = cur; // read before the compaction can write over it
            for( usize i = 0; i < k; ++i ) {
              const uint32 nxt   = i + 1 < k ? polys.verts[b + i + 1] : first;
              const uint32 c     = corners[cur];
              const uint32 total = ( c & 0xffffu ) + ( c >> 16 );
              const fp64   off =
                total > 2 ? 0 : segment_distance_sqr( points[cur], points[prev], points[nxt] );
              if( total > 2 || ( c > 2 && off > eps2 ) ) {
                polys.verts[to++] = cur;
              }
              prev = cur;
              cur  = nxt;
            }
            if( to - start < 3 ) {
              to = start;
              continue;
            }
          }
          polys.first[kept_polys]   = uint32( start );
          polys.normals[kept_polys] = polys.normals[q];
          ++kept_polys;
        }
        polys.first[kept_polys] = uint32( to );
        polys.first.count       = kept_polys + 1;
        polys.normals.count     = kept_polys;
        polys.verts.count       = to;
        return polys;
      }

      // Whether the polygons close: round every vertex the faces follow one another across its
      // edges and make one ring, so that each edge has two faces, once each way. Rounding can leave
      // them otherwise where points are in one plane but for it: a face too thin to keep is dropped
      // while its neighbours count on it, or two faces meet along an edge that two others have too.
      // A walk round a vertex of such a hull may never end. A vertex of two faces alone counts too:
      // one lies against the other, and where that is split (hull_split_form) the cut can fall on
      // an edge that is there already. The scratch is given back.
      inline bool qh_closed( const qh_polys &polys, usize n, mem::arena_ref scratch ) {
        const uint32  total = uint32( polys.verts.count );
        const uint32 *verts = polys.verts.data;
        if( n <= 64 ) {
          // By vertex the ones it has edges to, and those with edges to it, as bits: no edge twice
          // the same way, and each both ways. Then only a vertex that two rings meet in is left,
          // and V + F = E + 2 tells.
          uint64 to[64], from[64];
          bool   wrong = false;
          for( usize v = 0; v < n; ++v ) {
            to[v]   = 0;
            from[v] = 0;
          }
          for( usize f = 0; f < polys.count(); ++f ) {
            const uint32 e    = polys.first[f + 1];
            uint32       last = verts[e - 1];
            for( uint32 k = polys.first[f]; k < e; ++k ) {
              const uint32 v   = verts[k];
              const uint64 bit = uint64( 1 ) << v;
              wrong |= ( to[last] & bit ) != 0;
              to[last] |= bit;
              from[v] |= uint64( 1 ) << last;
              last = v;
            }
          }
          uint32 used = 0;
          for( usize v = 0; v < n; ++v ) {
            const uint64 all  = to[v];
            const uint64 less = all & ( all - 1 ); // but one; none left without two is too few
            used += all != 0 ? 1 : 0;
            wrong |= all != from[v] || ( all != 0 && ( less & ( less - 1 ) ) == 0 );
          }
          return !wrong && 2 * ( used + polys.count() ) == total + 4;
        }
        const usize   mark  = scratch.pos();
        uint32       *first = scratch.push_array_zeroed<uint32>( n + 2 ); // by vertex: its corners
        for( uint32 k = 0; k < total; ++k ) {
          first[verts[k] + 2] += 1;
        }
        uint32 used = 0;
        for( usize v = 0; v < n; ++v ) {
          used += first[v + 2] != 0 ? 1 : 0;
          first[v + 2] += first[v + 1];
        }
        uint32 *before = scratch.push_array<uint32>( total ); // by corner: the ones beside it in
        uint32 *after  = scratch.push_array<uint32>( total ); // its face
        for( usize f = 0; f < polys.count(); ++f ) {
          const uint32 b = polys.first[f], e = polys.first[f + 1];
          uint32       last = verts[e - 1];
          for( uint32 k = b; k < e; ++k ) {
            const uint32 v  = verts[k];
            const uint32 at = first[v + 1]++;
            before[at]      = last;
            after[at]       = verts[k + 1 < e ? k + 1 : b];
            last            = v;
          }
        }
        uint32 *next   = scratch.push_array<uint32>( n );        // from one neighbour to the next
        uint32 *of     = scratch.push_array_zeroed<uint32>( n ); // round the vertex of[] - 1
        bool    closed = 2 * ( used + polys.count() ) == total + 4; // V + F = E + 2
        for( uint32 v = 0; v < n && closed; ++v ) {
          const uint32 b = first[v], e = first[v + 1];
          for( uint32 k = b; k < e; ++k ) {
            next[before[k]] = after[k];
            of[before[k]]   = v + 1;
          }
          uint32 at = b < e ? before[b] : 0;
          for( uint32 k = b; k < e && closed; ++k ) {
            closed = of[at] == v + 1 && ( k == b || at != before[b] );
            at     = next[at];
          }
          closed = closed && ( b == e || ( at == before[b] && e - b >= 3 ) );
        }
        scratch.pop( scratch.pos() - mark );
        return closed;
      }

      // Volume and centroid: tetrahedra from a reference corner to each face's fan.
      struct qh_mass {
        fp64 volume;
        vec3 centroid;
      };

      STYX_FORCE_INLINE qh_mass qh_mass_of( const vec3 *points, const qh_polys &polys ) {
        vec3 o = points[polys.verts[0]];
        vec3 c( 0, 0, 0 );
        fp64 vol = 0;
        for( usize f = 0; f < polys.count(); ++f ) {
          uint32 b = polys.first[f], e = polys.first[f + 1];
          vec3   p0 = points[polys.verts[b]];
          for( uint32 k = b + 1; k + 1 < e; ++k ) {
            vec3 p1 = points[polys.verts[k]], p2 = points[polys.verts[k + 1]];
            fp64 t = dot( p0 - o, cross( p1 - o, p2 - o ) ) / 6;
            c += ( o + p0 + p1 + p2 ) * ( t / 4 );
            vol += t;
          }
        }
        c = vol > 0 ? c / vol : o;
        return qh_mass{ vol, c };
      }

      // Quickhull from a tetrahedron i0, i1, i2, i3 whose first three corners span a plane with
      // normal nrm, the fourth off it by more than eps.
      template <usize Large, usize Small, class Storage>
      qh_result quickhull_solid(
        const vec3 *points, usize n, uint32 i0, uint32 i1, uint32 i2, uint32 i3,
        const vec3 &nrm, fp64 eps, fp64 size, const uint32 *extreme, uint32 extremes, qh_target out,
        mem::arena_ref scratch
      ) {
        fm_mesh_of<Storage> m( scratch, n );
        // The lean hull's tolerance: a point less than it above the hull so far is inside, so
        // most points of a noisy flat side are never added (the hull only grows, so such a point
        // stays within the tolerance of the final hull). What is left is an exact hull of the
        // points kept, merged like the full one: its faces are flat, its edges meet in turn
        // round every vertex.
        const bool lean = !out.full && out.tolerance > 0;
        const fp64 tol  = lean ? out.tolerance * size : 0;
        m.eps           = eps;
        m.outside       = tol > eps ? tol : eps;
        for( usize i = 0; i < n; ++i ) {
          m.add_point( points[i] );
        }
        // Every face in creation order; an entry whose slot was reused is stale.
        col::block_array<fm_born, Large> order( scratch );
        const qh_tet                     t = qh_tetrahedron( m, i0, i1, i2, i3, nrm, order );
        STYX_HOOK_QUICKHULL_PHASE( 1 );
        qh_result again;
        again.unclosed = true;
        const qh_added added =
          qh_insert_extremes( m, points, i0, i1, i2, i3, t, extreme, extremes, m.outside, order );
        if( m.broken ) {
          return again;
        }
        STYX_HOOK_QUICKHULL_PHASE( 2 );
        // The memory the expansion uses is dead once the live faces are listed: everything pushed
        // after the mark (the ring, the work lists, the order's later blocks) is given back
        // then, and the stages after reuse it while it is still in the caches. The live faces'
        // lists come first, below the mark, sized for every face slot the flat mesh has.
        static_assert( Storage::flat, "nothing of the mesh is pushed after the mark" );
        uint32           *live   = scratch.push_array<uint32>( fm_face_room( n ) );
        uint32           *number = scratch.push_array<uint32>( fm_face_room( n ) );
        const usize mark   = scratch.pos();
        qh_work           work;
        qh_ring           ring = qh_make_ring( n, scratch );
        if( lean && out.coplanar_list && out.vertex_limit == 0 && out.face_limit == 0 ) {
          work.defer    = true;
          work.deferred = scratch.push_array<qh_point>( n );
        }
        qh_first_handout( m, points, n, added, extremes > 0, order, work, ring, scratch );
        STYX_HOOK_QUICKHULL_PHASE( 3 );
        bool budget_reached = false;
        if( out.vertex_limit > 0 || out.face_limit > 0 ) {
          budget_reached = qh_expand_budget( m, points, n, order, work, ring, out, scratch );
        } else {
          qh_expand( m, points, n, order, work, ring, scratch );
          if( work.defer && work.deferred_count > 0 && !m.broken ) {
            // The coplanar list, handed to every live face of the hull as it is now, without
            // the list, and a second pass over the faces that took any. Its blocks come from the
            // arena (an empty ring): these faces are old, below where the ring frees blocks.
            work.defer         = false;
            const uint32 count = work.deferred_count;
            qh_make_room( work, uint32( order.count ), count, scratch );
            uint32 nf = 0;
            for( usize k = 0; k < order.count; ++k ) {
              const fm_born fb = order[k];
              if( m.faces[fb.face].born == fb.born && m.faces[fb.face].alive ) {
                work.faces[nf++] = fb.face;
              }
            }
            qh_ring arena_blocks = qh_make_ring( 0, scratch );
            qh_distribute(
              m, nf, work.deferred, points, nullptr, 0, count, false, work, arena_blocks,
              order.count, uint32( order.count ), scratch
            );
            qh_expand( m, points, n, order, work, arena_blocks, scratch );
          }
        }
        if( m.broken ) {
          return again;
        }
        STYX_HOOK_QUICKHULL_PHASE( 4 );
        const qh_live lf = qh_live_faces( m, order, live, number );
        scratch.pop( scratch.pos() - mark );
        const qh_groups g     = qh_merge_coplanar( m, points, lf, eps, scratch );
        const qh_polys  polys = qh_polygons( m, points, n, lf, g, eps, scratch );
        if( polys.count() < lf.count && !qh_closed( polys, n, scratch ) ) {
          return again;
        }
        const qh_mass mass = qh_mass_of( points, polys );
        STYX_HOOK_QUICKHULL_PHASE( 5 );
        qh_result r =
          qh_write( points, n, polys, nullptr, 0, 3, mass.volume, mass.centroid, out, scratch );
        r.budget_reached = budget_reached;
        STYX_HOOK_QUICKHULL_PHASE( 6 );
        return r;
      }

      // ---- Pruning filter ----------------------------------------------------------------------

      // From quickhull_options::filter_points points up (hull.h), before the build, a pass drops
      // points that are surely inside the hull: a tetrahedron from the extremes, then for each face
      // the region of points above it is split by its cap, the tetrahedron of the face and the
      // region's furthest point. A point below the cap's three new planes is inside the hull
      // (inside a tetrahedron of input points) and dropped; the rest go to the new face they are
      // furthest above, the next level's regions. A region ends after filter_levels levels, under
      // filter_region_points points, or when a level drops under 1 / filter_stop of its points
      // (input whose points all lie on the hull stops paying at once). The survivors keep their
      // input order, and hull_data keeps no input indices, so building on them gives the same
      // hull. The default threshold and its timing: hull_filter_points (hull.h).

      struct qh_filter_plane {
        vec3 normal; // unit, outward
        fp64 offset; // dot( normal, p ) - offset is p's distance above the plane
      };

      // The plane through a, b and c whose outside is away from `inner`.
      // With `exact` the normal is left as the cross product: on integer points below 2^17
      // apart its components, and every height the filter takes with it, are exact in fp64.
      inline qh_filter_plane qh_filter_plane_of(
        const vec3 &a, const vec3 &b, const vec3 &c, const vec3 &inner, bool exact
      ) {
        vec3 m = cross( b - a, c - a );
        m      = exact ? m : norm( m );
        if( dot( m, inner - a ) > 0 ) {
          m = -m;
        }
        return qh_filter_plane{ m, dot( m, a ) };
      }

      // What a pass over a region found: per plane the points it sent there and the furthest of
      // them, and how many it dropped.
      struct qh_filter_split {
        uint32 count[4];
        uint32 furthest[4];
        uint32 dropped;
      };

      // The pass, the filter's one loop: each of the points idx[0 .. count) (with idx null,
      // the points 0 .. count) goes to the plane of f it is furthest above (the first on a tie),
      // its index appended to out[k], or is dropped (state |= 1) when it is above none by more
      // than eps. The out arrays have room for count + 8 entries.
#if defined( VECMATH_HAS_AVX512 )
      // 8 points at a time: coordinates gathered (a vec3 is 4 doubles), the distances, each
      // index written to its plane by a register compress and a whole store (into the slack),
      // the furthest kept per lane.
      template <int Planes>
      qh_filter_split qh_filter_pass(
        const vec3 *p, const uint32 *idx, uint32 count, const qh_filter_plane *f, fp64 eps,
        uint32 *const *out, uint8 *state
      ) {
        static_assert( sizeof( vec3 ) == 32, "the gather reads 4 doubles per point" );
        qh_filter_split r    = {};
        const double   *base = &p[0].x;
        const __m256i   lane = _mm256_setr_epi32( 0, 1, 2, 3, 4, 5, 6, 7 );
        const __m512d   ex   = _mm512_set1_pd( eps );
        __m512d         fx[Planes], fy[Planes], fz[Planes], fo[Planes], best[Planes];
        __m256i         best_at[Planes];
        for( int k = 0; k < Planes; ++k ) {
          fx[k]      = _mm512_set1_pd( f[k].normal.x );
          fy[k]      = _mm512_set1_pd( f[k].normal.y );
          fz[k]      = _mm512_set1_pd( f[k].normal.z );
          fo[k]      = _mm512_set1_pd( f[k].offset );
          best[k]    = ex;
          best_at[k] = _mm256_setzero_si256();
        }
        for( uint32 i = 0; i < count; i += 8 ) {
          const __mmask8 live =
            count - i >= 8 ? __mmask8( 0xff ) : __mmask8( ( 1u << ( count - i ) ) - 1 );
          const __m256i ids  = idx != nullptr ?
                                 _mm256_maskz_loadu_epi32( live, idx + i ) :
                                 _mm256_add_epi32( _mm256_set1_epi32( int( i ) ), lane );
          const __m256i at   = _mm256_slli_epi32( ids, 2 );
          const __m512d zero = _mm512_setzero_pd();
          const __m512d x    = _mm512_mask_i32gather_pd( zero, live, at, base, 8 );
          const __m512d y    = _mm512_mask_i32gather_pd( zero, live, at, base + 1, 8 );
          const __m512d z    = _mm512_mask_i32gather_pd( zero, live, at, base + 2, 8 );
          __m512d       d[Planes];
          __m512d       most = _mm512_set1_pd( -DBL_MAX );
          for( int k = 0; k < Planes; ++k ) {
            d[k] = _mm512_fmadd_pd(
              fx[k], x, _mm512_fmadd_pd( fy[k], y, _mm512_fmsub_pd( fz[k], z, fo[k] ) )
            );
            most = _mm512_max_pd( most, d[k] );
          }
          __mmask8 taken = 0;
          for( int k = 0; k < Planes; ++k ) {
            const __mmask8 is = __mmask8( ~taken & _mm512_cmp_pd_mask( d[k], most, _CMP_EQ_OQ ) );
            taken             = __mmask8( taken | is );
            const __mmask8 up =
              __mmask8( is & _mm512_mask_cmp_pd_mask( live, d[k], ex, _CMP_GT_OQ ) );
            _mm256_storeu_si256(
              reinterpret_cast<__m256i *>( out[k] + r.count[k] ),
              _mm256_maskz_compress_epi32( up, ids )
            );
            r.count[k] += uint32( _mm_popcnt_u32( up ) );
            const __mmask8 better = _mm512_mask_cmp_pd_mask( up, d[k], best[k], _CMP_GT_OQ );
            best[k]               = _mm512_mask_mov_pd( best[k], better, d[k] );
            best_at[k]            = _mm256_mask_mov_epi32( best_at[k], better, ids );
          }
          // Every lane without branches (a loop over the set bits mispredicts its exit); dead
          // lanes have bit 0, so they change nothing.
          const uint32 gone = _mm512_mask_cmp_pd_mask( live, most, ex, _CMP_LE_OQ );
          r.dropped += uint32( _mm_popcnt_u32( gone ) );
          if( idx == nullptr ) {
            // 8 state bytes at once (the slack takes the dead lanes).
            uint64 bytes;
            mem::copy<8>( &bytes, state + i );
            bytes |= _pdep_u64( gone, 0x0101010101010101ull );
            mem::copy<8>( state + i, &bytes );
          } else {
            alignas( 32 ) uint32 id[8];
            _mm256_store_si256( reinterpret_cast<__m256i *>( id ), ids );
            for( uint32 u = 0; u < 8; ++u ) {
              state[id[u]] |= uint8( ( gone >> u ) & 1 );
            }
          }
        }
        for( int k = 0; k < Planes; ++k ) {
          alignas( 64 ) fp64   value[8];
          alignas( 32 ) uint32 index[8];
          _mm512_store_pd( value, best[k] );
          _mm256_store_si256( reinterpret_cast<__m256i *>( index ), best_at[k] );
          fp64 top      = eps;
          r.furthest[k] = r.count[k] > 0 ? out[k][0] : 0;
          for( int u = 0; u < 8; ++u ) {
            r.furthest[k] = value[u] > top ? index[u] : r.furthest[k];
            top           = value[u] > top ? value[u] : top;
          }
        }
        return r;
      }
#elif defined( VECMATH_HAS_AVX2 )
      // 8 points at a time as two halves of 4: coordinates gathered, the distances, each index
      // written to its plane by a compress (no compress instruction before AVX-512: pext picks
      // the kept lanes' numbers out of 0..7, a permute moves those lanes to the front, and a
      // whole store writes them into the slack), the furthest kept per lane.
      template <int Planes>
      qh_filter_split qh_filter_pass(
        const vec3 *p, const uint32 *idx, uint32 count, const qh_filter_plane *f, fp64 eps,
        uint32 *const *out, uint8 *state
      ) {
        static_assert( sizeof( vec3 ) == 32, "the gather reads 4 doubles per point" );
        qh_filter_split r    = {};
        const double   *base = &p[0].x;
        const __m256i   lane = _mm256_setr_epi32( 0, 1, 2, 3, 4, 5, 6, 7 );
        const __m256d   ex   = _mm256_set1_pd( eps );
        __m256d         fx[Planes], fy[Planes], fz[Planes], fo[Planes];
        __m256d         best[Planes][2], best_at[Planes][2]; // indices as doubles (exact)
        for( int k = 0; k < Planes; ++k ) {
          fx[k] = _mm256_set1_pd( f[k].normal.x );
          fy[k] = _mm256_set1_pd( f[k].normal.y );
          fz[k] = _mm256_set1_pd( f[k].normal.z );
          fo[k] = _mm256_set1_pd( f[k].offset );
          for( int h = 0; h < 2; ++h ) {
            best[k][h]    = ex;
            best_at[k][h] = _mm256_setzero_pd();
          }
        }
        for( uint32 i = 0; i < count; i += 8 ) {
          const uint32  live_n = count - i >= 8 ? 8 : count - i;
          const __m256i live   = _mm256_cmpgt_epi32( _mm256_set1_epi32( int( live_n ) ), lane );
          const __m256i ids =
            idx != nullptr ?
              _mm256_maskload_epi32( reinterpret_cast<const int *>( idx + i ), live ) :
              _mm256_add_epi32( _mm256_set1_epi32( int( i ) ), lane );
          const __m256i at       = _mm256_and_si256( _mm256_slli_epi32( ids, 2 ), live );
          const uint32  live_bit = ( 1u << live_n ) - 1;
          __m256d       d[Planes][2], most[2], idd[2];
          for( int h = 0; h < 2; ++h ) {
            const __m128i ah =
              h == 0 ? _mm256_castsi256_si128( at ) : _mm256_extracti128_si256( at, 1 );
            const __m256d x = _mm256_i32gather_pd( base, ah, 8 );
            const __m256d y = _mm256_i32gather_pd( base + 1, ah, 8 );
            const __m256d z = _mm256_i32gather_pd( base + 2, ah, 8 );
            idd[h]          = _mm256_cvtepi32_pd(
              h == 0 ? _mm256_castsi256_si128( ids ) : _mm256_extracti128_si256( ids, 1 )
            );
            most[h] = _mm256_set1_pd( -DBL_MAX );
            for( int k = 0; k < Planes; ++k ) {
              d[k][h] = _mm256_fmadd_pd(
                fx[k], x, _mm256_fmadd_pd( fy[k], y, _mm256_fmsub_pd( fz[k], z, fo[k] ) )
              );
              most[h] = _mm256_max_pd( most[h], d[k][h] );
            }
          }
          uint32 taken = 0;
          for( int k = 0; k < Planes; ++k ) {
            uint32 is = 0, above = 0;
            for( int h = 0; h < 2; ++h ) {
              is |= uint32( _mm256_movemask_pd( _mm256_cmp_pd( d[k][h], most[h], _CMP_EQ_OQ ) ) )
                    << ( 4 * h );
              above |= uint32( _mm256_movemask_pd( _mm256_cmp_pd( d[k][h], ex, _CMP_GT_OQ ) ) )
                       << ( 4 * h );
            }
            is &= ~taken;
            taken |= is;
            const uint32 up = is & above & live_bit;
            // The kept lanes' numbers, 3 bits each, then spread to one per 32-bit lane.
            const uint64  lanes = _pext_u64( 0x76543210ull, _pdep_u64( up, 0x11111111ull ) * 0xF );
            const __m256i pick =
              _mm256_srlv_epi32( _mm256_set1_epi32( int( lanes ) ), _mm256_slli_epi32( lane, 2 ) );
            _mm256_storeu_si256(
              reinterpret_cast<__m256i *>( out[k] + r.count[k] ),
              _mm256_permutevar8x32_epi32( ids, pick )
            );
            r.count[k] += uint32( _mm_popcnt_u32( up ) );
            for( int h = 0; h < 2; ++h ) {
              const __m256d mine = _mm256_castsi256_pd( _mm256_cmpgt_epi64(
                _mm256_and_si256(
                  _mm256_set1_epi64x( int64( up >> ( 4 * h ) ) ), _mm256_setr_epi64x( 1, 2, 4, 8 )
                ),
                _mm256_setzero_si256()
              ) );
              const __m256d better =
                _mm256_and_pd( mine, _mm256_cmp_pd( d[k][h], best[k][h], _CMP_GT_OQ ) );
              best[k][h]    = _mm256_blendv_pd( best[k][h], d[k][h], better );
              best_at[k][h] = _mm256_blendv_pd( best_at[k][h], idd[h], better );
            }
          }
          uint32 gone = 0;
          for( int h = 0; h < 2; ++h ) {
            gone |= uint32( _mm256_movemask_pd( _mm256_cmp_pd( most[h], ex, _CMP_LE_OQ ) ) )
                    << ( 4 * h );
          }
          gone &= live_bit;
          r.dropped += uint32( _mm_popcnt_u32( gone ) );
          if( idx == nullptr ) {
            uint64 bytes;
            mem::copy<8>( &bytes, state + i );
            bytes |= _pdep_u64( gone, 0x0101010101010101ull );
            mem::copy<8>( state + i, &bytes );
          } else {
            alignas( 32 ) uint32 id[8];
            _mm256_store_si256( reinterpret_cast<__m256i *>( id ), ids );
            for( uint32 u = 0; u < 8; ++u ) {
              state[id[u]] |= uint8( ( gone >> u ) & 1 );
            }
          }
        }
        for( int k = 0; k < Planes; ++k ) {
          alignas( 32 ) fp64 value[8], index[8];
          _mm256_store_pd( value, best[k][0] );
          _mm256_store_pd( value + 4, best[k][1] );
          _mm256_store_pd( index, best_at[k][0] );
          _mm256_store_pd( index + 4, best_at[k][1] );
          fp64 top      = eps;
          r.furthest[k] = r.count[k] > 0 ? out[k][0] : 0;
          for( int u = 0; u < 8; ++u ) {
            r.furthest[k] = value[u] > top ? uint32( index[u] ) : r.furthest[k];
            top           = value[u] > top ? value[u] : top;
          }
        }
        return r;
      }
#elif defined( VECMATH_HAS_NEON )
      // 4 points at a time as two halves of 2 doubles: coordinates unpacked from vec3's float64x2_t
      // halves, distances via FMA, each kept index packed with a single vqtbl1q_u8 lookup and
      // written into the +8 slack, and the furthest tracked per lane.
      template <int Planes>
      qh_filter_split qh_filter_pass(
        const vec3 *p, const uint32 *idx, uint32 count, const qh_filter_plane *f, fp64 eps,
        uint32 *const *out, uint8 *state
      ) {
        // 4-bit mask -> 16-byte vqtbl1q_u8 shuffle packing selected uint32 lanes to the front.
        alignas( 16 ) static constexpr uint8_t compress_tbl[16][16] = {
          { 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3 },
          { 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3 },
          { 4, 5, 6, 7, 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3 },
          { 0, 1, 2, 3, 4, 5, 6, 7, 0, 1, 2, 3, 0, 1, 2, 3 },
          { 8, 9, 10, 11, 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3 },
          { 0, 1, 2, 3, 8, 9, 10, 11, 0, 1, 2, 3, 0, 1, 2, 3 },
          { 4, 5, 6, 7, 8, 9, 10, 11, 0, 1, 2, 3, 0, 1, 2, 3 },
          { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 0, 1, 2, 3 },
          { 12, 13, 14, 15, 0, 1, 2, 3, 0, 1, 2, 3, 0, 1, 2, 3 },
          { 0, 1, 2, 3, 12, 13, 14, 15, 0, 1, 2, 3, 0, 1, 2, 3 },
          { 4, 5, 6, 7, 12, 13, 14, 15, 0, 1, 2, 3, 0, 1, 2, 3 },
          { 0, 1, 2, 3, 4, 5, 6, 7, 12, 13, 14, 15, 0, 1, 2, 3 },
          { 8, 9, 10, 11, 12, 13, 14, 15, 0, 1, 2, 3, 0, 1, 2, 3 },
          { 0, 1, 2, 3, 8, 9, 10, 11, 12, 13, 14, 15, 0, 1, 2, 3 },
          { 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 0, 1, 2, 3 },
          { 0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15 },
        };
        alignas( 16 ) static constexpr uint64_t mask2_tbl[4][2] = {
          { 0ull, 0ull },
          { ~0ull, 0ull },
          { 0ull, ~0ull },
          { ~0ull, ~0ull },
        };
        static constexpr uint32 byte_mask4[16] = {
          0x00000000u, 0x00000001u, 0x00000100u, 0x00000101u,
          0x00010000u, 0x00010001u, 0x00010100u, 0x00010101u,
          0x01000000u, 0x01000001u, 0x01000100u, 0x01000101u,
          0x01010000u, 0x01010001u, 0x01010100u, 0x01010101u,
        };
        static constexpr uint8 popcount4[16] = {
          0, 1, 1, 2, 1, 2, 2, 3, 1, 2, 2, 3, 2, 3, 3, 4
        };

        qh_filter_split   r  = {};
        const float64x2_t ex = vdupq_n_f64( eps );
        float64x2_t       fx[Planes], fy[Planes], fz[Planes], nfo[Planes];
        float64x2_t       best[Planes][2], best_at[Planes][2]; // indices as doubles (exact)
        for( int k = 0; k < Planes; ++k ) {
          fx[k]  = vdupq_n_f64( f[k].normal.x );
          fy[k]  = vdupq_n_f64( f[k].normal.y );
          fz[k]  = vdupq_n_f64( f[k].normal.z );
          nfo[k] = vdupq_n_f64( -f[k].offset );
          for( int h = 0; h < 2; ++h ) {
            best[k][h]    = ex;
            best_at[k][h] = vdupq_n_f64( 0.0 );
          }
        }
        for( uint32 i = 0; i < count; i += 4 ) {
          const uint32 live_n   = count - i >= 4 ? 4 : count - i;
          const uint32 live_bit = ( 1u << live_n ) - 1u;
          uint32       id[4];
          if( idx != nullptr ) {
            if( live_n == 4 ) {
              id[0] = idx[i];
              id[1] = idx[i + 1];
              id[2] = idx[i + 2];
              id[3] = idx[i + 3];
            } else {
              id[0] = idx[i];
              id[1] = live_n > 1 ? idx[i + 1] : idx[i];
              id[2] = live_n > 2 ? idx[i + 2] : idx[i];
              id[3] = idx[i];
            }
          } else {
            id[0] = i;
            id[1] = live_n > 1 ? i + 1 : i;
            id[2] = live_n > 2 ? i + 2 : i;
            id[3] = live_n > 3 ? i + 3 : i;
          }
          const uint32x4_t ids = vld1q_u32( id );
          float64x2_t      d[Planes][2], most[2], idd[2];
          for( int h = 0; h < 2; ++h ) {
            const vec3       &p0 = p[id[2 * h]];
            const vec3       &p1 = p[id[2 * h + 1]];
            const float64x2_t x  = vzip1q_f64( p0.h[0], p1.h[0] );
            const float64x2_t y  = vzip2q_f64( p0.h[0], p1.h[0] );
            const float64x2_t z  = vzip1q_f64( p0.h[1], p1.h[1] );
            const fp64        idv[2] = { fp64( id[2 * h] ), fp64( id[2 * h + 1] ) };
            idd[h]                   = vld1q_f64( idv );
            most[h]                  = vdupq_n_f64( -DBL_MAX );
            for( int k = 0; k < Planes; ++k ) {
              d[k][h] = vfmaq_f64(
                vfmaq_f64( vfmaq_f64( nfo[k], fz[k], z ), fy[k], y ), fx[k], x
              );
              most[h] = vmaxnmq_f64( most[h], d[k][h] );
            }
          }
          uint32 taken = 0;
          for( int k = 0; k < Planes; ++k ) {
            uint32 is = 0, above = 0;
            for( int h = 0; h < 2; ++h ) {
              const uint64x2_t eq = vceqq_f64( d[k][h], most[h] );
              const uint64x2_t gt = vcgtq_f64( d[k][h], ex );
              is |= uint32( ( vgetq_lane_u64( eq, 0 ) & 1u ) | ( vgetq_lane_u64( eq, 1 ) & 2u ) )
                    << ( 2 * h );
              above |= uint32( ( vgetq_lane_u64( gt, 0 ) & 1u ) | ( vgetq_lane_u64( gt, 1 ) & 2u ) )
                       << ( 2 * h );
            }
            is &= ~taken;
            taken |= is;
            const uint32     up     = is & above & live_bit;
            const uint8x16_t packed =
              vqtbl1q_u8( vreinterpretq_u8_u32( ids ), vld1q_u8( compress_tbl[up] ) );
            vst1q_u32( out[k] + r.count[k], vreinterpretq_u32_u8( packed ) );
            r.count[k] += popcount4[up];
            for( int h = 0; h < 2; ++h ) {
              const uint64x2_t mine   = vld1q_u64( mask2_tbl[( up >> ( 2 * h ) ) & 3u] );
              const uint64x2_t better = vandq_u64( mine, vcgtq_f64( d[k][h], best[k][h] ) );
              best[k][h]              = vbslq_f64( better, d[k][h], best[k][h] );
              best_at[k][h]           = vbslq_f64( better, idd[h], best_at[k][h] );
            }
          }
          uint32 gone = 0;
          for( int h = 0; h < 2; ++h ) {
            const uint64x2_t le = vcleq_f64( most[h], ex );
            gone |= uint32( ( vgetq_lane_u64( le, 0 ) & 1u ) | ( vgetq_lane_u64( le, 1 ) & 2u ) )
                    << ( 2 * h );
          }
          gone &= live_bit;
          r.dropped += popcount4[gone];
          if( idx == nullptr ) {
            uint32 bytes;
            mem::copy<4>( &bytes, state + i );
            bytes |= byte_mask4[gone];
            mem::copy<4>( state + i, &bytes );
          } else {
            for( uint32 u = 0; u < 4; ++u ) {
              state[id[u]] |= uint8( ( gone >> u ) & 1u );
            }
          }
        }
        for( int k = 0; k < Planes; ++k ) {
          alignas( 16 ) fp64 value[4], index[4];
          vst1q_f64( value, best[k][0] );
          vst1q_f64( value + 2, best[k][1] );
          vst1q_f64( index, best_at[k][0] );
          vst1q_f64( index + 2, best_at[k][1] );
          fp64 top      = eps;
          r.furthest[k] = r.count[k] > 0 ? out[k][0] : 0;
          for( int u = 0; u < 4; ++u ) {
            r.furthest[k] = value[u] > top ? uint32( index[u] ) : r.furthest[k];
            top           = value[u] > top ? value[u] : top;
          }
        }
        return r;
      }
#else
      // One point at a time, without branches on the data (whether a point is kept is close
      // to a coin toss on a ball, and mispredicting it cost more than the work). The planes are
      // copied to locals first: state is bytes, which may alias anything, so without the
      // copies every point reloads them. (Keeping the counts in registers, by writing every
      // plane's slot, was slower: the selects it needs cost more than the stores they save.)
      template <int Planes>
      qh_filter_split qh_filter_pass(
        const vec3 *p, const uint32 *idx, uint32 count, const qh_filter_plane *f, fp64 eps,
        uint32 *const *out, uint8 *state
      ) {
        qh_filter_split r = {};
        fp64            fx[Planes], fy[Planes], fz[Planes], fo[Planes], best[Planes];
        for( int k = 0; k < Planes; ++k ) {
          fx[k]   = f[k].normal.x;
          fy[k]   = f[k].normal.y;
          fz[k]   = f[k].normal.z;
          fo[k]   = f[k].offset;
          best[k] = eps;
        }
        for( uint32 i = 0; i < count; ++i ) {
          const uint32 id = idx != nullptr ? idx[i] : i;
          const fp64   x = p[id].x, y = p[id].y, z = p[id].z;
          fp64         most = fx[0] * x + fy[0] * y + fz[0] * z - fo[0];
          int          at   = 0;
          for( int k = 1; k < Planes; ++k ) {
            const fp64 d = fx[k] * x + fy[k] * y + fz[k] * z - fo[k];
            at           = d > most ? k : at;
            most         = d > most ? d : most;
          }
          // The index goes to its plane's slot whether it stays or not; the count moves only
          // if it does.
          const uint32 up      = most > eps ? 1u : 0u;
          out[at][r.count[at]] = id;
          r.count[at] += up;
          r.dropped += 1 - up;
          state[id] |= uint8( 1 - up );
          const bool better = most > best[at]; // best >= eps: kept too
          r.furthest[at]    = better ? id : r.furthest[at];
          best[at]          = better ? most : best[at];
        }
        return r;
      }
#endif

      // When a region of the filter stops splitting (quickhull_options' filter fields).
      struct qh_filter_limits {
        uint32 region_points; // a region with fewer points stops
        uint32 stop;          // a level that drops under 1 / stop of its points stops
        bool   exact;         // integer points under 2^17 (the grid hull's cells): exact tests
      };

      // One region: the points idx[0 .. count) above the face (a, b, c), whose furthest is
      // apex. state[i] gets 1 when point i is dropped, 2 when a region keeps it.
      inline void qh_filter_region(
        const vec3 *p, const uint32 *idx, uint32 count, uint32 a, uint32 b, uint32 c, uint32 apex,
        uint32 levels, const qh_filter_limits &limits, fp64 eps, uint8 *state,
        mem::arena_ref scratch
      ) {
        if( levels == 0 || count < limits.region_points ) {
          for( uint32 i = 0; i < count; ++i ) {
            state[idx[i]] |= 2;
          }
          state[apex] = 2;
          return;
        }
        // The cap's three new planes; the apex lies on all three, so it goes nowhere.
        const uint32    tri[3][3] = { { a, b, c }, { b, c, a }, { c, a, b } };
        qh_filter_plane f[3];
        // The children's lists, given back when this region's subtree is done (the recursion
        // is depth first, so they are the last pushes then).
        const usize mark  = scratch.pos();
        uint32           *child = scratch.push_array<uint32>( 3 * usize( count + 8 ) );
        uint32           *out[3];
        for( int j = 0; j < 3; ++j ) {
          f[j] =
            qh_filter_plane_of( p[tri[j][0]], p[tri[j][1]], p[apex], p[tri[j][2]], limits.exact );
          out[j] = child + j * usize( count + 8 );
        }
        const qh_filter_split s = qh_filter_pass<3>( p, idx, count, f, eps, out, state );
        state[apex]             = 2;
        if( uint64( limits.stop ) * s.dropped < count ) {
          for( int j = 0; j < 3; ++j ) {
            for( uint32 i = 0; i < s.count[j]; ++i ) {
              state[out[j][i]] |= 2;
            }
          }
          scratch.pop( scratch.pos() - mark );
          return;
        }
        for( int j = 0; j < 3; ++j ) {
          if( s.count[j] > 0 ) {
            qh_filter_region(
              p, out[j], s.count[j], tri[j][0], tri[j][1], apex, s.furthest[j], levels - 1, limits,
              eps, state, scratch
            );
          }
        }
        scratch.pop( scratch.pos() - mark );
      }

      // The filter: the survivors, in input order, into `kept`, and their count; or n (and
      // nothing written) when the extremes are flat, which the build handles.
      inline uint32 qh_filter(
        const vec3 *p, uint32 n, vec3 *kept, uint32 levels, const qh_filter_limits &limits,
        mem::arena_ref scratch
      ) {
        uint32 extreme[26];
        qh_extremes( p, n, extreme );
        const fp64 mx     = fmax( fabs( p[extreme[2]].x ), fabs( p[extreme[qh_pairs + 2]].x ) );
        const fp64 my     = fmax( fabs( p[extreme[1]].y ), fabs( p[extreme[qh_pairs + 1]].y ) );
        const fp64 mz     = fmax( fabs( p[extreme[0]].z ), fabs( p[extreme[qh_pairs]].z ) );
        const fp64 eps    = 3 * ( mx + my + mz ) * DBL_EPSILON;
        uint32     unique = 0;
        for( int a = 0; a < 2 * qh_pairs; ++a ) {
          bool seen = false;
          for( uint32 b = 0; b < unique; ++b ) {
            seen = seen || extreme[b] == extreme[a];
          }
          if( !seen ) {
            extreme[unique++] = extreme[a];
          }
        }
        // The tetrahedron: the extremes furthest apart, the furthest from their line, the
        // furthest from their plane.
        uint32 corner[4] = { 0, 0, 0, 0 };
        fp64   most      = -1;
        for( uint32 a = 0; a < unique; ++a ) {
          for( uint32 b = a + 1; b < unique; ++b ) {
            const fp64 d = len_sqr( p[extreme[a]] - p[extreme[b]] );
            if( d > most ) {
              most      = d;
              corner[0] = extreme[a];
              corner[1] = extreme[b];
            }
          }
        }
        const vec3 o = p[corner[0]], u = norm( p[corner[1]] - o );
        most = -1;
        for( uint32 k = 0; k < unique; ++k ) {
          const vec3 d = p[extreme[k]] - o;
          const fp64 l = len_sqr( d - u * dot( d, u ) );
          if( l > most ) {
            most      = l;
            corner[2] = extreme[k];
          }
        }
        const vec3 nrm = norm( cross( p[corner[1]] - o, p[corner[2]] - o ) );
        most           = -1;
        for( uint32 k = 0; k < unique; ++k ) {
          const fp64 h = fabs( dot( p[extreme[k]] - o, nrm ) );
          if( h > most ) {
            most      = h;
            corner[3] = extreme[k];
          }
        }
        if( !( most > eps ) ) {
          return n;
        }
        // Exact tests drop only the points on or under the planes: those are never vertices.
        const fp64      drop = limits.exact ? 0 : eps;
        qh_filter_plane f[4];
        for( int k = 0; k < 4; ++k ) {
          f[k] = qh_filter_plane_of(
            p[corner[( k + 1 ) & 3]], p[corner[( k + 2 ) & 3]], p[corner[( k + 3 ) & 3]],
            p[corner[k]], limits.exact
          );
        }
        // The top pass: each point to the face it is furthest above, the points inside the
        // tetrahedron dropped. Its lists are given back at the end, so the build reuses them.
        const usize mark  = scratch.pos();
        uint8            *state = scratch.push_array<uint8>( usize( n ) + 8 );
        mem::set( state, 0, usize( n ) + 8 );
        uint32 *reg[4];
        for( int k = 0; k < 4; ++k ) {
          reg[k] = scratch.push_array<uint32>( usize( n ) + 8 );
        }
        const qh_filter_split s = qh_filter_pass<4>( p, nullptr, n, f, drop, reg, state );
        for( int k = 0; k < 4; ++k ) {
          state[corner[k]] = 2; // on the planes, so in no region
        }
        for( int k = 0; k < 4; ++k ) {
          if( s.count[k] > 0 ) {
            qh_filter_region(
              p, reg[k], s.count[k], corner[( k + 1 ) & 3], corner[( k + 2 ) & 3],
              corner[( k + 3 ) & 3], s.furthest[k], levels, limits, drop, state, scratch
            );
          }
        }
        uint32 left = 0;
        for( uint32 i = 0; i < n; ++i ) {
          kept[left] = p[i];
          left += state[i] == 2 ? 1 : 0;
        }
        scratch.pop( scratch.pos() - mark );
        return left;
      }

      // ---- The build's error -------------------------------------------------------------------

      // A hull's faces as corner lists, for hull_error: corners[first[f] .. first[f + 1]) are face
      // f's, counter-clockwise round normals[f], indices into x, y and z (the hull's vertices,
      // moved onto `centroid`).
      struct hull_error_view {
        const fp64   *x;
        const fp64   *y;
        const fp64   *z;
        const vec3   *normals;
        const uint32 *first;
        const uint32 *corners;
        uint32        vertex_count;
        uint32        face_count;
        uint32        dimension;
        vec3          centroid;
      };

      inline vec3 hull_error_vertex( const hull_error_view &h, uint32 v ) {
        return vec3( h.x[v], h.y[v], h.z[v] );
      }

      // The distance from q to face f, a convex polygon: to its plane where q lies over it, else to
      // its nearest edge.
      inline fp64 hull_error_face( const hull_error_view &h, uint32 f, const vec3 &q ) {
        const uint32 b      = h.first[f];
        const uint32 e      = h.first[f + 1];
        const vec3  &nf     = h.normals[f];
        bool         inside = true;
        fp64         edge   = DBL_MAX;
        for( uint32 k = b; k < e; ++k ) {
          const vec3 p0 = hull_error_vertex( h, h.corners[k] );
          const vec3 p1 = hull_error_vertex( h, h.corners[k + 1 < e ? k + 1 : b] );
          if( dot( cross( p1 - p0, q - p0 ), nf ) < 0 ) {
            inside = false;
          }
          const fp64 d = segment_distance( q, p0, p1 );
          edge         = d < edge ? d : edge;
        }
        if( inside ) {
          return fabs( dot( nf, q - hull_error_vertex( h, h.corners[b] ) ) );
        }
        return edge;
      }

      // The cell of a cube map round the centre that direction q falls in: 6 sides of
      // hull_error_cells by hull_error_cells.
      constexpr uint32 hull_error_cells = 8;

      inline uint32 hull_error_cell( const vec3 &q ) {
        const fp64 ax = fabs( q.x ), ay = fabs( q.y ), az = fabs( q.z );
        uint32     side;
        fp64       s, t, m;
        if( ax >= ay && ax >= az ) {
          side = q.x < 0 ? 1 : 0, m = ax, s = q.y, t = q.z;
        } else if( ay >= az ) {
          side = q.y < 0 ? 3 : 2, m = ay, s = q.z, t = q.x;
        } else {
          side = q.z < 0 ? 5 : 4, m = az, s = q.x, t = q.y;
        }
        if( !( m > 0 ) ) {
          return 0;
        }
        const fp64 c  = fp64( hull_error_cells );
        fp64       cs = ( s / m + 1 ) * 0.5 * c, ct = ( t / m + 1 ) * 0.5 * c;
        cs = cs < 0 ? 0 : ( cs > c - 1 ? c - 1 : cs );
        ct = ct < 0 ? 0 : ( ct > c - 1 ? c - 1 : ct );
        return ( side * hull_error_cells + uint32( cs ) ) * hull_error_cells + uint32( ct );
      }

      // The direction through the middle of a cube map cell.
      inline vec3 hull_error_cell_middle( uint32 cell ) {
        const uint32 side = cell / ( hull_error_cells * hull_error_cells );
        const fp64   c    = fp64( hull_error_cells );
        const fp64 s = ( fp64( ( cell / hull_error_cells ) % hull_error_cells ) + 0.5 ) / c * 2 - 1;
        const fp64 t = ( fp64( cell % hull_error_cells ) + 0.5 ) / c * 2 - 1;
        const fp64 m = side & 1 ? -1 : 1;
        switch( side >> 1 ) {
          case 0: {
            return vec3( m, s, t );
          } break;
          case 1: {
            return vec3( t, m, s );
          } break;
          default: {
            return vec3( s, t, m );
          } break;
        }
      }

      // From face `at`, climb over neighbouring faces to the largest dot( normal, q ) / offset;
      // returns that face, its ratio in *ratio.
      struct hull_error_exit {
        uint32 face;
        fp64   ratio;
      };

      inline hull_error_exit hull_error_climb(
        const hull_error_view &h, const uint32 *across, const fp64 *offset, uint32 at, const vec3 &q
      ) {
        fp64 best = dot( h.normals[at], q ) / offset[at];
        for( ;; ) {
          uint32       next = at;
          const uint32 e    = h.first[at + 1];
          for( uint32 k = h.first[at]; k < e; ++k ) {
            const uint32 g = across[k];
            const fp64   r = dot( h.normals[g], q ) / offset[g];
            if( r > best ) {
              best = r;
              next = g;
            }
          }
          if( next == at ) {
            break;
          }
          at = next;
        }
        return hull_error_exit{ at, best };
      }

      // The largest distance of the n points outside the hull, in their units.
      //
      // On a solid, the ray from the centre (inside, so every face's offset is positive) to a point
      // q leaves through the face with the largest dot( normal, q ) / offset, and q is outside if
      // and only if it lies above that face's plane. That face is the support in q's direction of
      // the polar hull (vertices normal / offset, neighbours across the hull's edges), so a climb
      // over neighbouring faces finds it. It starts from the face found for the middle of q's cell
      // in a cube map of directions, and points within the smallest offset of the centre skip it.
      // A point outside is nearest to a face whose plane it lies above, and those faces are
      // connected and hold the exit face, so a search from it over faces above gives the distance.
      // A flat hull, a segment and a point are measured to themselves.
      inline fp64 hull_error(
        const hull_error_view &h, const vec3 *points, usize n, mem::arena_ref scratch
      ) {
        fp64 most = 0;
        if( h.dimension != 3 ) {
          for( usize i = 0; i < n; ++i ) {
            const vec3 q = points[i] - h.centroid;
            fp64       d = 0;
            if( h.dimension == 2 ) {
              d = hull_error_face( h, 0, q );
            } else if( h.dimension == 1 ) {
              d = segment_distance( q, hull_error_vertex( h, 0 ), hull_error_vertex( h, 1 ) );
            } else {
              d = len( q - hull_error_vertex( h, 0 ) );
            }
            most = d > most ? d : most;
          }
          return most;
        }
        const usize mark    = scratch.pos();
        const uint32      faces   = h.face_count;
        const uint32      corners = h.first[faces];
        const uint32      cells   = 6 * hull_error_cells * hull_error_cells;
        uint32           *face_of = scratch.push_array<uint32>( corners ); // each corner's face
        fp64             *offset  = scratch.push_array<fp64>( faces );
        uint32           *seen    = scratch.push_array<uint32>( faces ); // the point that saw it
        uint32           *stack   = scratch.push_array<uint32>( faces );
        uint32           *start   = scratch.push_array<uint32>( cells );
        fp64              inner   = DBL_MAX;
        for( uint32 f = 0; f < faces; ++f ) {
          const uint32 b = h.first[f], e = h.first[f + 1];
          for( uint32 k = b; k < e; ++k ) {
            face_of[k] = f;
          }
          offset[f] = dot( h.normals[f], hull_error_vertex( h, h.corners[b] ) );
          inner     = offset[f] < inner ? offset[f] : inner;
          seen[f]   = 0;
        }
        // the face across each corner's edge: its twin's
        uint32 *across = hull_corner_twins( h.first, h.corners, faces, h.vertex_count, scratch );
        for( uint32 k = 0; k < corners; ++k ) {
          across[k] = across[k] == qh_none ? face_of[k] : face_of[across[k]];
        }
        uint32 at = 0;
        for( uint32 c = 0; c < cells; ++c ) {
          at       = hull_error_climb( h, across, offset, at, hull_error_cell_middle( c ) ).face;
          start[c] = at;
        }
        const fp64 inner_sqr = inner * inner;
        for( usize i = 0; i < n; ++i ) {
          const vec3 q = points[i] - h.centroid;
          if( dot( q, q ) < inner_sqr ) {
            continue; // within every face's plane
          }
          const hull_error_exit x =
            hull_error_climb( h, across, offset, start[hull_error_cell( q )], q );
          if( x.ratio <= 1 ) {
            continue; // inside: not beyond the exit face's plane
          }
          // outside: the nearest of the faces q lies above, searched from the exit face
          const uint32 stamp = uint32( i ) + 1;
          fp64         d     = DBL_MAX;
          uint32       top   = 0;
          stack[top++]       = x.face;
          seen[x.face]       = stamp;
          while( top > 0 ) {
            const uint32 f  = stack[--top];
            const fp64   df = hull_error_face( h, f, q );
            d               = df < d ? df : d;
            const uint32 e  = h.first[f + 1];
            for( uint32 k = h.first[f]; k < e; ++k ) {
              const uint32 g = across[k];
              if( seen[g] != stamp && dot( h.normals[g], q ) > offset[g] ) {
                seen[g]      = stamp;
                stack[top++] = g;
              }
            }
          }
          most = d > most ? d : most;
        }
        scratch.pop( scratch.pos() - mark );
        return most;
      }

      inline fp64 hull_error_full(
        const convex_hull &h, const vec3 &centroid, const vec3 *points, usize n,
        mem::arena_ref scratch
      ) {
        const hull_error_view v = { h.x,
                                    h.y,
                                    h.z,
                                    h.normals,
                                    h.face_first,
                                    h.face_vertices,
                                    h.vertex_count,
                                    h.face_count,
                                    h.dimension,
                                    centroid };
        return hull_error( v, points, n, scratch );
      }

      // The error of a hull converted from the form, measured on the form: its faces are the
      // layout's.
      inline fp64 hull_error_form(
        const hull_form &h, const vec3 *points, usize n, mem::arena_ref scratch
      ) {
        const hull_error_view v = {
          h.x,          h.y,         h.z,       h.normals, h.face_first, h.corners, h.vertex_count,
          h.face_count, h.dimension, h.centroid
        };
        return hull_error( v, points, n, scratch );
      }

      inline fp64 hull_error_polygons(
        const polygon_hull &h, const vec3 &centroid, const vec3 *points, usize n,
        mem::arena_ref scratch
      ) {
        // The error view reads vec3 normals: gathered in scratch, given back after.
        const usize mark    = scratch.pos();
        vec3             *normals = scratch.push_array<vec3>( h.face_count );
        for( uint32 f = 0; f < h.face_count; ++f ) {
          normals[f] = vec3( h.nx[f], h.ny[f], h.nz[f] );
        }
        const hull_error_view v = { h.x,
                                    h.y,
                                    h.z,
                                    normals,
                                    h.face_first,
                                    h.face_vertices,
                                    h.vertex_count,
                                    h.face_count,
                                    h.dimension,
                                    centroid };
        const fp64            e = hull_error( v, points, n, scratch );
        scratch.pop( scratch.pos() - mark );
        return e;
      }

      // The lean hull's faces are walked into corner lists in scratch first, given back after.
      inline fp64 hull_error_lean(
        const hull_data &h, const vec3 &centroid, const vec3 *points, usize n,
        mem::arena_ref scratch
      ) {
        const usize mark    = scratch.pos();
        uint32           *first   = scratch.push_array<uint32>( usize( h.face_count ) + 1 );
        uint32           *corners = scratch.push_array<uint32>(
          usize( hull_face_corners( h ) ) + usize( h.vertex_count )
        );
        first[0] = 0;
        for( uint32 f = 0; f < h.face_count; ++f ) {
          first[f + 1] = first[f] + hull_face( h, f, corners + first[f] );
        }
        const hull_error_view v =
          { h.x,          h.y,         h.z,     h.normals, first, corners, h.vertex_count,
            h.face_count, h.dimension, centroid };
        const fp64 r = hull_error( v, points, n, scratch );
        scratch.pop( scratch.pos() - mark );
        return r;
      }

      // ---- The plain build (quickhull_options::plain_points, hull.h) ---------------------------

      // Below some hundreds of points the lean build's machinery (the bucketed face mesh, the
      // point blocks, the work arrays, the triangle merge) costs most of a build: on an 8-corner
      // box about 21,000 instructions, with no hotspot. The plain build is the same algorithm on
      // plain arrays: triangles with their neighbours across each edge, each face's outside
      // points as a list, and the faces in one plane joined into polygons as it writes out. It
      // takes 0.41 to 0.61 of the lean build's time on simple shapes of 6 to 64 points and on
      // noisy ones, and the same hull (explorations/hull_plain).

      // A triangle: corners counter-clockwise seen from outside, the face across each edge (edge
      // e runs from v[e] to v[( e + 1 ) % 3]), its unit normal and offset, and the points above
      // it as a list through the build's next.
      struct qh_plain_face {
        vec3   n;
        fp64   d; // dot( n, p ) == d on the plane
        uint32 v[3];
        uint32 adj[3];
        uint32 head;
        uint32 mark; // the search that last visited it: 2s seen, 2s + 1 tested and not seen
        bool   alive;
        bool   queued; // in the work stack (once at most, so the stack fits)
      };

      // A horizon edge a -> b, and the face g beyond it with its edge ge.
      struct qh_plain_rim {
        uint32 a, b, g, ge;
      };

      // The build's state, in scratch.
      struct qh_plain_state {
        const vec3    *p;
        fp64           eps; // the rounding: an eye this far above a face sees it
        fp64           tol; // a point this far above every face is inside
        qh_plain_face *faces;
        qh_plain_rim  *rim;
        uint32        *spare, *next, *work, *stack, *seen, *opened, *loose, *fresh;
        uint32         spares, used, works, search;
      };

      STYX_FORCE_INLINE fp64 qh_plain_height( const qh_plain_face &f, const vec3 &p ) {
        return dot( f.n, p ) - f.d;
      }

      STYX_FORCE_INLINE void qh_plain_plane( qh_plain_face &f, const vec3 *p ) {
        const vec3 a = p[f.v[0]];
        const vec3 c = cross( p[f.v[1]] - a, p[f.v[2]] - a );
        f.n          = c / len( c );
        f.d          = dot( f.n, a );
      }

      // Puts point q on the list of the first of faces[ list[0 .. count) ] it stands more than
      // the tolerance above, queueing that face; inside otherwise.
      inline void qh_plain_assign( qh_plain_state &b, uint32 q, const uint32 *list, uint32 count ) {
        for( uint32 j = 0; j < count; ++j ) {
          qh_plain_face &f = b.faces[list[j]];
          if( qh_plain_height( f, b.p[q] ) > b.tol ) {
            if( !f.queued ) {
              f.queued          = true;
              b.work[b.works++] = list[j];
            }
            b.next[q] = f.head;
            f.head    = q;
            return;
          }
        }
      }

      // Whether the new face over a horizon edge, to the eye, would fold over the face beyond the
      // edge, or has no plane of its own: fm_mesh::folds, for the plain build. Only where the eye
      // is within rounding of that face's plane.
      inline bool qh_plain_folds( const qh_plain_state &b, const qh_plain_rim &r, uint32 eye ) {
        const qh_plain_face &g = b.faces[r.g];
        if( qh_plain_height( g, b.p[eye] ) <= -64 * b.eps ) {
          return false;
        }
        const vec3 a = b.p[r.a];
        const vec3 n = cross( b.p[r.b] - a, b.p[eye] - a );
        return !( dot( n, g.n ) >= 0 ) ||
               !( dot( n, b.p[g.v[( r.ge + 2 ) % 3]] - a ) <= 64 * b.eps * len( n ) );
      }

      // Adds each queued face's highest point until no face has points above it. False when the
      // rounding leaves a horizon that new faces can't be put on: with points in one plane, the eye
      // may see one of two faces there and not the other. The new face then folds over, or the
      // horizon passes a vertex twice or is more than one loop, and what is built on it is broken.
      // The lean build mends the first two (find_horizon), and is tried again after the last.
      inline bool qh_plain_expand( qh_plain_state &b ) {
        while( b.works > 0 ) {
          const uint32 f0    = b.work[--b.works];
          b.faces[f0].queued = false;
          if( !b.faces[f0].alive || b.faces[f0].head == qh_none ) {
            continue;
          }
          uint32 eye = b.faces[f0].head;
          fp64   top = qh_plain_height( b.faces[f0], b.p[eye] );
          for( uint32 q = b.next[eye]; q != qh_none; q = b.next[q] ) {
            const fp64 h = qh_plain_height( b.faces[f0], b.p[q] );
            if( h > top ) {
              top = h;
              eye = q;
            }
          }
          // The faces the eye sees, from f0 across edges; the horizon where it doesn't. It sees
          // a face it stands more than the rounding above, so a neighbour in one plane stays.
          const uint32 s    = ++b.search;
          uint32       tops = 0, seens = 0, rims = 0;
          bool         level = false; // whether the eye is within 64 eps of a face's plane
          b.faces[f0].mark = 2 * s;
          b.stack[tops++]  = f0;
          while( tops > 0 ) {
            const uint32 f  = b.stack[--tops];
            b.seen[seens++] = f;
            for( uint32 x = 0; x < 3; ++x ) {
              const uint32 g = b.faces[f].adj[x];
              if( b.faces[g].mark == 2 * s ) {
                continue;
              }
              if( b.faces[g].mark != 2 * s + 1 ) {
                const fp64 h = qh_plain_height( b.faces[g], b.p[eye] );
                level |= fabs( h ) < 64 * b.eps;
                if( h > b.eps ) {
                  b.faces[g].mark = 2 * s;
                  b.stack[tops++] = g;
                  continue;
                }
                b.faces[g].mark = 2 * s + 1;
              }
              const uint32 u = b.faces[f].v[x], w = b.faces[f].v[( x + 1 ) % 3];
              uint32       ge = 0;
              while( !( b.faces[g].v[ge] == w && b.faces[g].v[( ge + 1 ) % 3] == u ) ) {
                ++ge;
              }
              b.rim[rims++] = qh_plain_rim{ u, w, g, ge };
            }
          }
          if( rims < 3 ) {
            return false;
          }
          for( uint32 k = 0; k < rims && level; ++k ) {
            if( qh_plain_folds( b, b.rim[k], eye ) ) {
              return false;
            }
          }
          // The seen faces' points, but the eye, wait to be placed again; the faces die.
          uint32 looses = 0;
          for( uint32 k = 0; k < seens; ++k ) {
            qh_plain_face &f = b.faces[b.seen[k]];
            for( uint32 q = f.head; q != qh_none; q = b.next[q] ) {
              if( q != eye ) {
                b.loose[looses++] = q;
              }
            }
            f.alive             = false;
            f.head              = qh_none;
            b.spare[b.spares++] = b.seen[k];
          }
          // A cone of new faces from the horizon to the eye.
          for( uint32 k = 0; k < rims; ++k ) {
            const bool     brand = b.spares == 0;
            const uint32   slot  = brand ? b.used++ : b.spare[--b.spares];
            qh_plain_face &f     = b.faces[slot];
            if( brand ) {
              f.queued = false; // a reused slot keeps its place in the work stack, if it has one
            }
            f.v[0]   = b.rim[k].a;
            f.v[1]   = b.rim[k].b;
            f.v[2]   = eye;
            f.adj[0] = b.rim[k].g;
            f.adj[2] = qh_none;
            f.head   = qh_none;
            f.mark   = 0;
            f.alive  = true;
            qh_plain_plane( f, b.p );
            b.faces[b.rim[k].g].adj[b.rim[k].ge] = slot;
            b.opened[b.rim[k].a]                 = slot;
            b.fresh[k]                           = slot;
          }
          for( uint32 k = 0; k < rims; ++k ) {
            const uint32 f    = b.fresh[k];
            const uint32 g    = b.opened[b.rim[k].b];
            if( b.faces[g].adj[2] != qh_none ) {
              return false; // two edges of the horizon end in one vertex
            }
            b.faces[f].adj[1] = g; // b -> eye, against g's eye -> b
            b.faces[g].adj[2] = f;
          }
          uint32 round = b.fresh[0], rounded = 0;
          do {
            round = b.faces[round].adj[1];
            ++rounded;
          } while( round != b.fresh[0] );
          if( rounded != rims ) {
            return false; // the horizon was more than one loop
          }
          for( uint32 k = 0; k < looses; ++k ) {
            qh_plain_assign( b, b.loose[k], b.fresh, rims );
          }
        }
        return true;
      }

      // The first tetrahedron's corners, and whether the third stands more than 32 tolerances off
      // the first two's line and the fourth off the three's plane. Nearer, the plane can be
      // rounding (points on a line give any plane through it). Thinner input goes to the lean
      // build: there a point at most the tolerance above every face can lie far further from the
      // hull beyond a sharp edge, which only the lean build's check against the face's triangle
      // catches (a cloud 500 times longer than thick, whose tolerance is a quarter of its
      // thickness, kept points outside).
      struct qh_plain_start {
        uint32 v[4];
        bool   ok;
      };

      // As the lean build's start (qh_lean_start): on a noisy side the axis extreme is the
      // noisiest point, which would stay a vertex, so a point within the tolerance of an extreme
      // ties, and of the ties the one furthest from the bounding box's middle (the side's corner)
      // is taken. The first two corners are the two of the six furthest apart, then the point
      // furthest from their line and the one furthest from their plane.
      inline qh_plain_start qh_plain_first(
        const vec3 *p, uint32 n, const qh_box &box, fp64 tol
      ) {
        qh_plain_start r        = { { 0, 0, 0, 0 }, false };
        const vec3     mid      = ( box.low + box.high ) * 0.5;
        const fp64     bound[6] = { box.low.x + tol, box.high.x - tol, box.low.y + tol,
                                    box.high.y - tol, box.low.z + tol, box.high.z - tol };
        const batch::side_points at   = batch::furthest_at_sides( p, n, mid, bound, box.at );
        const uint32 *const      axis = at.index;
        uint32 a = axis[0], b = axis[0];
        fp64   best = 0;
        for( int x = 0; x < 6; ++x ) {
          for( int y = x + 1; y < 6; ++y ) {
            const fp64 d = len_sqr( p[axis[y]] - p[axis[x]] );
            if( d > best ) {
              best = d;
              a    = axis[x];
              b    = axis[y];
            }
          }
        }
        if( best <= 0 ) {
          return r;
        }
        const batch::furthest_point third = batch::largest_triangle( p, n, p[a], p[b] );
        const uint32                c     = third.index;
        best                              = third.distance;
        // |ab x ac|^2: the third corner's distance from the line ab, squared, times |ab|^2
        if( best <= 32 * tol * 32 * tol * len_sqr( p[b] - p[a] ) ) {
          return r;
        }
        qh_plain_face base;
        base.v[0] = a;
        base.v[1] = b;
        base.v[2] = c;
        qh_plain_plane( base, p );
        const batch::furthest_point fourth =
          batch::furthest_from_plane( p, n, base.n, base.d );
        r.v[0] = a;
        r.v[1] = b;
        r.v[2] = c;
        r.v[3] = fourth.index;
        r.ok   = fourth.distance > 32 * tol;
        return r;
      }

      // The plain build's result: `built` false when the points are thin for the tolerance
      // (qh_plain_first) or the rounding got in the way (qh_plain_expand). The lean build then
      // runs, the scratch given back.
      struct qh_plain_result {
        qh_result hull;
        bool      built;
      };

      // The lean hull of n points (4 or more) at the target's tolerance, written as the lean
      // build writes it.
      inline qh_plain_result qh_plain(
        const vec3 *p, uint32 n, qh_target out, mem::arena_ref scratch
      ) {
        qh_plain_result r;
        r.built = false;
        // The rounding and the tolerance as the lean build's.
        const qh_box box = qh_box_of( p, n );
        qh_plain_state b;
        b.p                    = p;
        b.eps                  = 3 * ( box.most.x + box.most.y + box.most.z ) * DBL_EPSILON;
        b.tol = fmax( out.tolerance * 0.5 * len( box.high - box.low ), b.eps );
        const qh_plain_start t = qh_plain_first( p, n, box, b.tol );
        if( !t.ok ) {
          return r;
        }
        const fp64        flat = 64 * b.eps; // faces this close to one plane are one polygon
        const usize mark = scratch.pos();
        const uint32      room = 2 * n + 8;
        b.faces                = scratch.push_array<qh_plain_face>( room );
        b.rim                  = scratch.push_array<qh_plain_rim>( room );
        b.spare                = scratch.push_array<uint32>( room );
        b.work                 = scratch.push_array<uint32>( room );
        b.stack                = scratch.push_array<uint32>( room );
        b.seen                 = scratch.push_array<uint32>( room );
        b.fresh                = scratch.push_array<uint32>( room );
        b.next                 = scratch.push_array<uint32>( n );
        b.opened               = scratch.push_array<uint32>( n );
        b.loose                = scratch.push_array<uint32>( n );
        b.spares               = 0;
        b.used                 = 0;
        b.works                = 0;
        b.search               = 1;

        // The tetrahedron, its faces turned outward against the fourth corner.
        const uint32 tv[4][3] =
          { { t.v[0], t.v[1], t.v[2] },
            { t.v[0], t.v[3], t.v[1] },
            { t.v[1], t.v[3], t.v[2] },
            { t.v[2], t.v[3], t.v[0] } };
        qh_plain_face base;
        base.v[0] = t.v[0];
        base.v[1] = t.v[1];
        base.v[2] = t.v[2];
        qh_plain_plane( base, p );
        const bool flip = qh_plain_height( base, p[t.v[3]] ) > 0;
        for( uint32 k = 0; k < 4; ++k ) {
          qh_plain_face &f = b.faces[b.used++];
          f.v[0]           = tv[k][0];
          f.v[1]           = flip ? tv[k][2] : tv[k][1];
          f.v[2]           = flip ? tv[k][1] : tv[k][2];
          f.head           = qh_none;
          f.mark           = 0;
          f.alive          = true;
          f.queued         = false;
          qh_plain_plane( f, p );
        }
        for( uint32 k = 0; k < 4; ++k ) {
          for( uint32 x = 0; x < 3; ++x ) {
            const uint32 u = b.faces[k].v[x], w = b.faces[k].v[( x + 1 ) % 3];
            for( uint32 j = 0; j < 4; ++j ) {
              for( uint32 g = 0; g < 3; ++g ) {
                if( b.faces[j].v[g] == w && b.faces[j].v[( g + 1 ) % 3] == u ) {
                  b.faces[k].adj[x] = j;
                }
              }
            }
          }
        }
        const uint32 tet[4] = { 0, 1, 2, 3 };
        for( uint32 i = 0; i < n; ++i ) {
          if( i != t.v[0] && i != t.v[1] && i != t.v[2] && i != t.v[3] ) {
            qh_plain_assign( b, i, tet, 4 );
          }
        }
        if( !qh_plain_expand( b ) ) {
          scratch.pop( scratch.pos() - mark );
          return r;
        }

        // The polygons: faces within `flat` of one plane joined by a search across edges, each
        // group's outline walked from the edges whose neighbour isn't in it, corners on a
        // straight edge dropped. A group's normal is its triangles' area-weighted sum. What is near
        // one plane by rounding can make an outline that isn't one loop, and a corner that is
        // straight in one group and not in the next, which would leave edges with one face: then
        // the lean build runs instead.
        uint32 alive = 0;
        for( uint32 f = 0; f < b.used; ++f ) {
          alive += b.faces[f].alive ? 1 : 0;
        }
        uint32  *group = scratch.push_array<uint32>( b.used );
        uint32  *after = scratch.push_array<uint32>( n ); // outline: the corner after a
        uint32  *loop  = scratch.push_array<uint32>( n + 1 );
        qh_polys polys( scratch, alive, 3 * alive );
        for( uint32 f = 0; f < b.used; ++f ) {
          group[f] = qh_none;
        }
        for( uint32 f0 = 0; f0 < b.used; ++f0 ) {
          if( !b.faces[f0].alive || group[f0] != qh_none ) {
            continue;
          }
          const qh_plain_face &p0      = b.faces[f0];
          uint32               tops    = 0;
          uint32               members = 0;
          vec3                 sum( 0, 0, 0 );
          group[f0]       = f0;
          b.stack[tops++] = f0;
          while( tops > 0 ) {
            const uint32         f = b.stack[--tops];
            const qh_plain_face &x = b.faces[f];
            b.seen[members++]      = f;
            sum += cross( p[x.v[1]] - p[x.v[0]], p[x.v[2]] - p[x.v[0]] );
            for( uint32 e = 0; e < 3; ++e ) {
              const uint32 g = x.adj[e];
              if( group[g] != qh_none ) {
                continue;
              }
              bool same = true;
              for( uint32 k = 0; k < 3 && same; ++k ) {
                same = fabs( qh_plain_height( p0, p[b.faces[g].v[k]] ) ) <= flat;
              }
              if( same ) {
                group[g]        = f0;
                b.stack[tops++] = g;
              }
            }
          }
          uint32 start = qh_none;
          uint32 edges = 0;
          for( uint32 k = 0; k < members; ++k ) {
            const qh_plain_face &f = b.faces[b.seen[k]];
            for( uint32 e = 0; e < 3; ++e ) {
              if( group[f.adj[e]] != f0 ) {
                after[f.v[e]] = f.v[( e + 1 ) % 3];
                start         = f.v[e];
                ++edges;
              }
            }
          }
          if( edges < 3 || edges > n ) {
            scratch.pop( scratch.pos() - mark );
            return r;
          }
          uint32 corners = 0;
          uint32 c       = start;
          do {
            loop[corners++] = c;
            c               = after[c];
          } while( c != start && corners < edges );
          if( c != start || corners != edges ) {
            scratch.pop( scratch.pos() - mark );
            return r;
          }
          for( uint32 k = 0; k < corners; ++k ) {
            const vec3 u = p[loop[k]] - p[loop[k == 0 ? corners - 1 : k - 1]];
            const vec3 w = p[loop[k + 1 == corners ? 0 : k + 1]] - p[loop[k]];
            if( len_sqr( cross( u, w ) ) > flat * flat * len_sqr( u ) ) {
              polys.verts.push( loop[k] );
            }
          }
          if( polys.verts.count - polys.first[polys.count()] < 3 ) {
            scratch.pop( scratch.pos() - mark );
            return r;
          }
          polys.close( sum / len( sum ) );
        }
        if( polys.count() < alive && !qh_closed( polys, n, scratch ) ) {
          scratch.pop( scratch.pos() - mark );
          return r;
        }
        const qh_mass mass = qh_mass_of( p, polys );
        r.hull  = qh_write( p, n, polys, nullptr, 0, 3, mass.volume, mass.centroid, out, scratch );
        r.built = true;
        if( !out.form_only && !out.arena.same_arena( scratch ) ) {
          scratch.pop( scratch.pos() - mark );
        }
        return r;
      }

      // quickhull_sized, and again with a margin 16 times larger while the faces don't close
      // (qh_closed): what was near one plane is then well within the margin of it, and where the
      // rounding fell no longer decides. Points off by rounding close with the first few. Those off
      // by more, such as 1e-10, have noise about as large as one of these margins, and close with a
      // larger one. It ends, as with a margin of the points' own size they count as flat, a segment
      // or a point, which are always closed.
      inline qh_result quickhull_closed(
        const vec3 *points, usize n, qh_target out, mem::arena_ref scratch, bool prune,
        usize broad_points
      ) {
        for( ;; ) {
          const usize     mark = scratch.pos();
          const qh_result r =
            quickhull_sized<4096, 1024, fm_flat>( points, n, out, scratch, prune, broad_points );
          if( !r.unclosed ) {
            return r;
          }
          scratch.pop( scratch.pos() - mark );
          out.margin *= 16;
        }
      }

      // A build's result and what it did, for make_convex_hull's and make_hull_data's reports.
      struct qh_build {
        qh_result   hull;
        usize build_points; // the points the build ran on, after the filter
      };

      // The build with the given options. `full`: the full hull (convex_hull), else the lean one.
      // `form_only`: stop at the shared form (qh_result::form, in scratch) and write nothing to
      // out. Its vertices' input indices are the caller's: after the filter, whose survivors keep
      // their input order, one pass over both maps them back.
      inline qh_build quickhull(
        const vec3 *points, usize n, mem::arena_ref out, bool full,
        const quickhull_options &options, mem::arena_ref scratch, bool form_only = false
      ) {
        const qh_target target =
          { out,
            full,
            full ? 0 : options.tolerance,
            options.vertex_limit,
            options.face_limit,
            form_only,
            options.coplanar_list };
        // Below plain_points, the lean build on plain arrays (qh_plain), unless a budget or the
        // coplanar list asks for the lean build's own machinery.
        if(
          !full && options.tolerance > 0 && n >= 4 && n < options.plain_points &&
          options.vertex_limit == 0 && options.face_limit == 0 && !options.coplanar_list
        ) {
          const qh_plain_result plain = qh_plain( points, uint32( n ), target, scratch );
          if( plain.built ) {
            return qh_build{ plain.hull, n };
          }
        }
        const bool       prune  = options.interior != hull_interior_none;
        qh_filter_limits limits = { options.filter_region_points, options.filter_stop, false };
        if( prune && n >= options.filter_points && n < 0x7fffffff ) {
          const usize mark = scratch.pos();
          vec3             *kept = scratch.push_array<vec3>( n );
          const uint32      left =
            qh_filter( points, uint32( n ), kept, options.filter_levels, limits, scratch );
          if( left < n ) {
            qh_result r =
              quickhull_closed( kept, left, target, scratch, true, options.broad_points );
            if( form_only ) {
              uint32     *input = const_cast<uint32 *>( r.form.input ); // the form's, in scratch
              usize i     = 0;                                    // in points
              uint32      j     = 0;                                    // in kept
              for( uint32 v = 0; v < r.form.vertex_count; ++v ) {
                // the vertices are in kept's order; kept[j] is the next survivor at or after i
                for( ;; ) {
                  const bool same = mem::equal( &points[i], &kept[j], sizeof( vec3 ) );
                  if( same && j == input[v] ) {
                    break;
                  }
                  j += same ? 1 : 0;
                  ++i;
                }
                input[v] = uint32( i );
                ++i;
                ++j;
              }
            }
            return qh_build{ r, left };
          }
          scratch.pop( scratch.pos() - mark ); // nothing dropped: the copy isn't needed
        }
        const qh_result r =
          quickhull_closed( points, n, target, scratch, prune, options.broad_points );
        return qh_build{ r, n };
      }

      // ---- The exact grid hull (grid_hull_options, hull.h) ------------------------------------

      // The largest grid resolution whose predicates stay exact in fp64. A snapped point's
      // coordinates are integers in [0, R]; a face normal, the cross product of two edge
      // differences, has integer parts below 2 R^2, and a point's height above a face, the
      // normal dotted with the point less the normal dotted with a corner, is an integer below
      // 6 R^3 (its products below 2 R^3). For R = 2^16 that is below 2^51, inside fp64's 2^53.
      constexpr fp64 gh_resolution_limit = 65536;

      // The input snapped to a uniform grid, as a set: points that snap to the same cell are one
      // point. A point's cell is its offset from the bounding box's low corner over the step,
      // rounded to the nearest integer; the key packs the three cells, 20 bits each, into one
      // 64-bit integer for an open-addressing table in scratch. The distinct points are kept in
      // the order they were first met: their cells as fp64 (exact integers) for the predicates
      // and their snapped positions in the input's space for the hull.
      struct gh_points {
        fp64   *gx; // count each: the cells
        fp64   *gy;
        fp64   *gz;
        vec3   *at;    // the snapped positions, low + cell * step
        uint64 *keys;  // the table: a key, or ~0 for an empty slot
        uint32 *index; // the table: the point a key stands for
        uint32  mask;
        uint32  count;
        vec3    low;
        fp64    step;
        fp64    inv; // 1 / step
      };

      inline gh_points gh_make_points(
        const vec3 *points, usize n, fp64 resolution, mem::arena_ref scratch
      ) {
        gh_points s;
        vec3      lo = points[0], hi = points[0];
        for( usize i = 1; i < n; ++i ) {
          const vec3 &p = points[i];
          lo = vec3( p.x < lo.x ? p.x : lo.x, p.y < lo.y ? p.y : lo.y, p.z < lo.z ? p.z : lo.z );
          hi = vec3( p.x > hi.x ? p.x : hi.x, p.y > hi.y ? p.y : hi.y, p.z > hi.z ? p.z : hi.z );
        }
        const vec3 ext  = hi - lo;
        fp64       wide = ext.x > ext.y ? ext.x : ext.y;
        wide            = ext.z > wide ? ext.z : wide;
        const fp64 r    = std::floor( resolution );
        s.low           = lo;
        s.step          = wide > 0 ? wide / r : 1;
        s.inv           = 1 / s.step;
        s.count         = 0;
        uint32 size     = 64;
        while( size < 2 * n ) {
          size *= 2;
        }
        s.mask  = size - 1;
        s.keys  = scratch.push_array<uint64>( size );
        s.index = scratch.push_array<uint32>( size );
        for( uint32 i = 0; i < size; ++i ) {
          s.keys[i] = ~uint64( 0 );
        }
        s.gx = scratch.push_array<fp64>( n );
        s.gy = scratch.push_array<fp64>( n );
        s.gz = scratch.push_array<fp64>( n );
        s.at = scratch.push_array<vec3>( n );
        return s;
      }

      // Adds p's cell to the set; returns its point, new or the one already there. Cells are
      // clamped to [0, R], as rounding the far side's offset over the step may give R + 1 ulp.
      inline uint32 gh_add( gh_points &s, const vec3 &p, fp64 r ) {
        fp64 cx          = std::floor( ( p.x - s.low.x ) * s.inv + 0.5 );
        fp64 cy          = std::floor( ( p.y - s.low.y ) * s.inv + 0.5 );
        fp64 cz          = std::floor( ( p.z - s.low.z ) * s.inv + 0.5 );
        cx               = cx < 0 ? 0 : ( cx > r ? r : cx );
        cy               = cy < 0 ? 0 : ( cy > r ? r : cy );
        cz               = cz < 0 ? 0 : ( cz > r ? r : cz );
        const uint64 key = uint64( cx ) | ( uint64( cy ) << 20 ) | ( uint64( cz ) << 40 );
        uint32       i   = uint32( ( key * 0x9E3779B97F4A7C15ull ) >> 32 ) & s.mask;
        while( s.keys[i] != ~uint64( 0 ) ) {
          if( s.keys[i] == key ) {
            return s.index[i];
          }
          i = ( i + 1 ) & s.mask;
        }
        const uint32 k = s.count++;
        s.keys[i]      = key;
        s.index[i]     = k;
        s.gx[k]        = cx;
        s.gy[k]        = cy;
        s.gz[k]        = cz;
        s.at[k]        = s.low + vec3( cx, cy, cz ) * s.step;
        return k;
      }

      // A triangle of the exact hull: its corners counter-clockwise seen from outside, the face
      // across each edge (edge e runs from v[e] to v[( e + 1 ) % 3]), its plane in cells with an
      // integer normal (never normalised, so every height is exact), and the points above it as
      // a list through gh_build's next.
      struct gh_face {
        fp64   nx, ny, nz;
        fp64   d;   // n . p == d on the plane
        fp64   len; // |n|, to rank heights over different faces
        uint32 v[3];
        uint32 n[3];
        uint32 head; // the first point above it, qh_none for none
        uint32 mark; // the search that last visited it: 2s seen, 2s + 1 tested and not seen
        bool   alive;
        bool   queued; // its slot is in the work stack (once at most, so the stack fits)
      };

      // A horizon edge a -> b of the visible region, and the face g beyond it with its edge ge.
      struct gh_rim {
        uint32 a;
        uint32 b;
        uint32 g;
        uint32 ge;
      };

      inline fp64 gh_height( const gh_face &f, const gh_points &s, uint32 p ) {
        return f.nx * s.gx[p] + f.ny * s.gy[p] + f.nz * s.gz[p] - f.d;
      }

      inline void gh_plane( gh_face &f, const gh_points &s ) {
        const uint32 a = f.v[0], b = f.v[1], c = f.v[2];
        const fp64   ux = s.gx[b] - s.gx[a], uy = s.gy[b] - s.gy[a], uz = s.gz[b] - s.gz[a];
        const fp64   wx = s.gx[c] - s.gx[a], wy = s.gy[c] - s.gy[a], wz = s.gz[c] - s.gz[a];
        f.nx  = uy * wz - uz * wy;
        f.ny  = uz * wx - ux * wz;
        f.nz  = ux * wy - uy * wx;
        f.d   = f.nx * s.gx[a] + f.ny * s.gy[a] + f.nz * s.gz[a];
        f.len = sqrt( f.nx * f.nx + f.ny * f.ny + f.nz * f.nz );
      }

      // The first tetrahedron's corners, or fewer than 4 when the points are flat, on a line or
      // one point. Extremes: the lowest x, the point furthest from it, the one furthest from
      // their line, the one furthest from their plane. Zero tests are exact; the ranking of
      // distances from the line may round, which only changes which point is picked.
      struct gh_start {
        uint32 v[4];
        uint32 count;
      };

      inline gh_start gh_first( const gh_points &s ) {
        gh_start t;
        t.count = 0;
        if( s.count == 0 ) {
          return t;
        }
        uint32 a = 0;
        for( uint32 i = 1; i < s.count; ++i ) {
          a = s.gx[i] < s.gx[a] ? i : a;
        }
        t.v[t.count++] = a;
        uint32 b       = a;
        fp64   best    = 0;
        for( uint32 i = 0; i < s.count; ++i ) {
          const fp64 dx = s.gx[i] - s.gx[a], dy = s.gy[i] - s.gy[a], dz = s.gz[i] - s.gz[a];
          const fp64 d2 = dx * dx + dy * dy + dz * dz;
          if( d2 > best ) {
            best = d2;
            b    = i;
          }
        }
        if( best == 0 ) {
          return t;
        }
        t.v[t.count++] = b;
        const fp64 ux = s.gx[b] - s.gx[a], uy = s.gy[b] - s.gy[a], uz = s.gz[b] - s.gz[a];
        uint32     c = a;
        best         = 0;
        for( uint32 i = 0; i < s.count; ++i ) {
          const fp64 wx = s.gx[i] - s.gx[a], wy = s.gy[i] - s.gy[a], wz = s.gz[i] - s.gz[a];
          const fp64 cx = uy * wz - uz * wy, cy = uz * wx - ux * wz, cz = ux * wy - uy * wx;
          const fp64 c2 = cx * cx + cy * cy + cz * cz; // 0 exactly when every part is
          if( c2 > best ) {
            best = c2;
            c    = i;
          }
        }
        if( best == 0 ) {
          return t;
        }
        t.v[t.count++] = c;
        gh_face f;
        f.v[0] = a;
        f.v[1] = b;
        f.v[2] = c;
        gh_plane( f, s );
        uint32 e = a;
        best     = 0;
        for( uint32 i = 0; i < s.count; ++i ) {
          const fp64 h = fabs( gh_height( f, s, i ) );
          if( h > best ) {
            best = h;
            e    = i;
          }
        }
        if( best == 0 ) {
          return t;
        }
        t.v[t.count++] = e;
        return t;
      }

      // The exact hull of the grid points, as polygons over their indices: Quickhull with every
      // sign test exact, so a point exactly on a face's plane is never above it. Faces that lie
      // in one plane are joined into one polygon, and polygon corners that lie on a straight
      // edge (a point added beyond the end of an edge leaves the old end inside it) are dropped.
      struct gh_polys {
        qh_polys polys;
        bool     solid;
      };

      inline gh_polys gh_build( const gh_points &s, const gh_start &t, mem::arena_ref scratch ) {
        const uint32 m      = s.count;
        const uint32 room   = 2 * m + 8;
        gh_face     *faces  = scratch.push_array<gh_face>( room );
        uint32      *spare  = scratch.push_array<uint32>( room ); // dead faces' slots
        uint32       spares = 0, used = 0;
        uint32      *next   = scratch.push_array<uint32>( m );    // point lists
        uint32      *work   = scratch.push_array<uint32>( room ); // slots with points
        uint32      *stack  = scratch.push_array<uint32>( room ); // the visible search
        uint32      *seen   = scratch.push_array<uint32>( room ); // the visible faces
        gh_rim      *rim    = scratch.push_array<gh_rim>( room ); // the horizon
        uint32      *opened = scratch.push_array<uint32>( m );    // new face starting at a
        uint32      *loose  = scratch.push_array<uint32>( m );    // points to reassign
        uint32       works = 0, search = 1;

        // The tetrahedron, its faces turned outward against the fourth corner.
        const uint32 tv[4][3] =
          { { t.v[0], t.v[1], t.v[2] },
            { t.v[0], t.v[3], t.v[1] },
            { t.v[1], t.v[3], t.v[2] },
            { t.v[2], t.v[3], t.v[0] } };
        gh_face probe;
        probe.v[0] = tv[0][0];
        probe.v[1] = tv[0][1];
        probe.v[2] = tv[0][2];
        gh_plane( probe, s );
        const bool flip = gh_height( probe, s, t.v[3] ) > 0;
        for( uint32 k = 0; k < 4; ++k ) {
          gh_face &f = faces[used++];
          f.v[0]     = tv[k][0];
          f.v[1]     = flip ? tv[k][2] : tv[k][1];
          f.v[2]     = flip ? tv[k][1] : tv[k][2];
          f.head     = qh_none;
          f.mark     = 0;
          f.alive    = true;
          f.queued   = false;
          gh_plane( f, s );
        }
        for( uint32 k = 0; k < 4; ++k ) {
          for( uint32 e = 0; e < 3; ++e ) {
            const uint32 a = faces[k].v[e], b = faces[k].v[( e + 1 ) % 3];
            for( uint32 j = 0; j < 4; ++j ) {
              for( uint32 g = 0; g < 3; ++g ) {
                if( faces[j].v[g] == b && faces[j].v[( g + 1 ) % 3] == a ) {
                  faces[k].n[e] = j;
                }
              }
            }
          }
        }
        // Each other point onto the list of the first face it is above; the rest lie inside.
        for( uint32 i = 0; i < m; ++i ) {
          if( i == t.v[0] || i == t.v[1] || i == t.v[2] || i == t.v[3] ) {
            continue;
          }
          for( uint32 k = 0; k < 4; ++k ) {
            if( gh_height( faces[k], s, i ) > 0 ) {
              next[i]       = faces[k].head;
              faces[k].head = i;
              break;
            }
          }
        }
        for( uint32 k = 0; k < 4; ++k ) {
          if( faces[k].head != qh_none ) {
            faces[k].queued = true;
            work[works++]   = k;
          }
        }

        while( works > 0 ) {
          const uint32 f0  = work[--works];
          faces[f0].queued = false;
          if( !faces[f0].alive || faces[f0].head == qh_none ) {
            continue;
          }
          // The eye: the face's highest point.
          uint32 eye = faces[f0].head;
          fp64   top = gh_height( faces[f0], s, eye );
          for( uint32 p = next[eye]; p != qh_none; p = next[p] ) {
            const fp64 h = gh_height( faces[f0], s, p );
            if( h > top ) {
              top = h;
              eye = p;
            }
          }
          // The faces the eye is above, from f0 across edges; the horizon where it isn't.
          ++search;
          uint32 tops = 0, seens = 0, rims = 0;
          faces[f0].mark = 2 * search;
          stack[tops++]  = f0;
          while( tops > 0 ) {
            const uint32 f = stack[--tops];
            seen[seens++]  = f;
            for( uint32 e = 0; e < 3; ++e ) {
              const uint32 g = faces[f].n[e];
              if( faces[g].mark == 2 * search ) {
                continue;
              }
              if( faces[g].mark != 2 * search + 1 && gh_height( faces[g], s, eye ) > 0 ) {
                faces[g].mark = 2 * search;
                stack[tops++] = g;
                continue;
              }
              faces[g].mark  = 2 * search + 1;
              const uint32 a = faces[f].v[e], b = faces[f].v[( e + 1 ) % 3];
              uint32       ge = 0;
              while( !( faces[g].v[ge] == b && faces[g].v[( ge + 1 ) % 3] == a ) ) {
                ++ge;
              }
              rim[rims++] = gh_rim{ a, b, g, ge };
            }
          }
          // The visible faces' points, but the eye, wait to be placed again; the faces die.
          uint32 looses = 0;
          for( uint32 k = 0; k < seens; ++k ) {
            gh_face &f = faces[seen[k]];
            for( uint32 p = f.head; p != qh_none; p = next[p] ) {
              if( p != eye ) {
                loose[looses++] = p;
              }
            }
            f.alive         = false;
            f.head          = qh_none;
            spare[spares++] = seen[k];
          }
          // A cone of new faces from the horizon to the eye.
          for( uint32 k = 0; k < rims; ++k ) {
            const bool   fresh = spares == 0;
            const uint32 slot  = fresh ? used++ : spare[--spares];
            gh_face     &f     = faces[slot];
            if( fresh ) {
              f.queued = false; // a reused slot keeps its place in the work stack, if it has one
            }
            f.v[0]  = rim[k].a;
            f.v[1]  = rim[k].b;
            f.v[2]  = eye;
            f.n[0]  = rim[k].g;
            f.head  = qh_none;
            f.mark  = 0;
            f.alive = true;
            gh_plane( f, s );
            faces[rim[k].g].n[rim[k].ge] = slot;
            opened[rim[k].a]             = slot;
            rim[k].g                     = slot; // from here, the new face
          }
          for( uint32 k = 0; k < rims; ++k ) {
            const uint32 f = rim[k].g;
            const uint32 g = opened[rim[k].b];
            faces[f].n[1]  = g; // b -> eye, against g's eye -> b
            faces[g].n[2]  = f;
          }
          // Each waiting point onto the first new face it is above; the rest are inside.
          for( uint32 k = 0; k < looses; ++k ) {
            const uint32 p = loose[k];
            for( uint32 j = 0; j < rims; ++j ) {
              gh_face &f = faces[rim[j].g];
              if( gh_height( f, s, p ) > 0 ) {
                if( !f.queued ) {
                  f.queued      = true;
                  work[works++] = rim[j].g;
                }
                next[p] = f.head;
                f.head  = p;
                break;
              }
            }
          }
        }

        // The polygons: faces in one plane joined by a search across edges, each group's
        // outline walked from the edges whose neighbour isn't in it.
        uint32 alive = 0;
        for( uint32 f = 0; f < used; ++f ) {
          alive += faces[f].alive ? 1 : 0;
        }
        uint32  *group = scratch.push_array<uint32>( used );
        uint32  *after = scratch.push_array<uint32>( m ); // outline: the corner after a
        uint32  *loop  = scratch.push_array<uint32>( m + 1 );
        gh_polys r     = { qh_polys( scratch, alive, 3 * alive ), true };
        for( uint32 f = 0; f < used; ++f ) {
          group[f] = qh_none;
        }
        for( uint32 f0 = 0; f0 < used; ++f0 ) {
          if( !faces[f0].alive || group[f0] != qh_none ) {
            continue;
          }
          const gh_face &p0   = faces[f0];
          uint32         tops = 0, members = 0;
          group[f0]     = f0;
          stack[tops++] = f0;
          while( tops > 0 ) {
            const uint32 f  = stack[--tops];
            seen[members++] = f;
            for( uint32 e = 0; e < 3; ++e ) {
              const uint32 g = faces[f].n[e];
              if( group[g] != qh_none ) {
                continue;
              }
              bool flat = true;
              for( uint32 c = 0; c < 3 && flat; ++c ) {
                flat = gh_height( p0, s, faces[g].v[c] ) == 0;
              }
              if( flat ) {
                group[g]      = f0;
                stack[tops++] = g;
              }
            }
          }
          uint32 start = qh_none;
          for( uint32 k = 0; k < members; ++k ) {
            const gh_face &f = faces[seen[k]];
            for( uint32 e = 0; e < 3; ++e ) {
              if( group[f.n[e]] != f0 ) {
                after[f.v[e]] = f.v[( e + 1 ) % 3];
                start         = f.v[e];
              }
            }
          }
          uint32 corners = 0;
          uint32 c       = start;
          do {
            loop[corners++] = c;
            c               = after[c];
          } while( c != start );
          // keep the corners where the outline turns (exact: cells are integers below 2^17)
          for( uint32 k = 0; k < corners; ++k ) {
            const uint32 a = loop[k == 0 ? corners - 1 : k - 1], b = loop[k];
            const uint32 d  = loop[k + 1 == corners ? 0 : k + 1];
            const fp64   ux = s.gx[b] - s.gx[a], uy = s.gy[b] - s.gy[a], uz = s.gz[b] - s.gz[a];
            const fp64   wx = s.gx[d] - s.gx[b], wy = s.gy[d] - s.gy[b], wz = s.gz[d] - s.gz[b];
            const bool   turns =
              uy * wz - uz * wy != 0 || uz * wx - ux * wz != 0 || ux * wy - uy * wx != 0;
            if( turns ) {
              r.polys.verts.push( b );
            }
          }
          // the cells' normal is the input's: the grid is uniform
          r.polys.close( vec3( p0.nx, p0.ny, p0.nz ) / p0.len );
        }
        return r;
      }

      // The grid hull's build up to the shared form, in scratch: the snapped set, the exact hull
      // of its points, or Quickhull at tolerance 0 on them when they are flat, on a line or one
      // point. With measure, the error (the input outside the hull) and the overshoot (the hull
      // outside the input: its vertices against the input's exact hull).
      struct gh_built {
        hull_form   form;
        usize build_points; // the distinct grid points
        fp64        error     = -1;
        fp64        overshoot = -1;
      };

      // Quickhull's filter on the grid points' cells, in exact tests: the points inside or on
      // the hull of the ones it keeps go, and they are never vertices, so the hull is the same.
      // Cells are integers to 65,536, so the cross products stay under 2^34 and the heights
      // under 2^52, exact in fp64 (fused or not). The survivors keep their order.
      inline void gh_filter( gh_points &s, mem::arena_ref scratch ) {
        vec3 *cells = scratch.push_array<vec3>( s.count );
        vec3 *kept  = scratch.push_array<vec3>( s.count );
        for( uint32 k = 0; k < s.count; ++k ) {
          cells[k] = vec3( s.gx[k], s.gy[k], s.gz[k] );
        }
        const uint32 left =
          qh_filter( cells, s.count, kept, 8, qh_filter_limits{ 16, 8, true }, scratch );
        if( left < s.count ) {
          for( uint32 k = 0; k < left; ++k ) {
            s.gx[k] = kept[k].x;
            s.gy[k] = kept[k].y;
            s.gz[k] = kept[k].z;
            s.at[k] = s.low + kept[k] * s.step;
          }
          s.count = left;
        }
      }

      inline gh_built grid_hull_form(
        const vec3 *points, usize n, const grid_hull_options &options, mem::arena_ref scratch
      ) {
        const bool measure = options.measure_error;
        fp64       r       = std::floor( options.resolution );
        r                  = r < 1 ? 1 : ( r > gh_resolution_limit ? gh_resolution_limit : r );
        gh_points s        = gh_make_points( points, n, r, scratch );
        for( usize i = 0; i < n; ++i ) {
          gh_add( s, points[i], r );
        }
        if( s.count >= options.filter_points ) {
          gh_filter( s, scratch );
        }
        gh_built g;
        g.build_points         = s.count;
        const gh_start  t      = gh_first( s );
        const qh_target target = { scratch, false, 0, 0, 0, true, false };
        if( t.count == 4 ) {
          const gh_polys p    = gh_build( s, t, scratch );
          const qh_mass  mass = qh_mass_of( s.at, p.polys );
          g.form =
            qh_write(
              s.at, s.count, p.polys, nullptr, 0, 3, mass.volume, mass.centroid, target, scratch
            )
              .form;
        } else {
          quickhull_options o;
          o.tolerance = 0;
          g.form      = quickhull( s.at, s.count, scratch, false, o, scratch, true ).hull.form;
        }
        if( measure ) {
          g.error                = hull_error_form( g.form, points, n, scratch );
          const usize mark = scratch.pos();
          quickhull_options exact;
          exact.tolerance      = 0;
          const qh_build input = quickhull( points, n, scratch, false, exact, scratch, true );
          g.overshoot          = hull_error_form( input.hull.form, s.at, s.count, scratch );
          scratch.pop( scratch.pos() - mark );
        }
        return g;
      }

      // ---- Covering hulls (quickhull_options::cover) ------------------------------------------

      // The points whose hull is the covering hull, in scratch; count 0 when there is none (no
      // cover or budget, or the budget hull isn't a solid), and the build goes on as usual.
      struct hull_cover_points {
        const vec3 *points;
        uint32      count;
        usize build_points;   // the budget build's
        bool        budget_reached; // the budget build's
      };

      inline bool hull_covers( const quickhull_options &options ) {
        return options.cover != hull_cover_none &&
               ( options.vertex_limit != 0 || options.face_limit != 0 );
      }

      // The options for the covering hull's own build: the exact hull of its points.
      inline quickhull_options hull_cover_build_options( const quickhull_options &options ) {
        quickhull_options o = options;
        o.tolerance         = 0;
        o.vertex_limit      = 0;
        o.face_limit        = 0;
        o.cover             = hull_cover_none;
        o.coplanar_list     = false;
        o.measure_error     = false;
        return o;
      }

      // The corners of the region planes n.(x - centre) <= o enclose (each o > 0: the centre
      // inside), into out (room for `room`): through the polar dual about the centre, where a
      // plane is the point n / o, the planes' hull's faces are the corners. Returns the count,
      // or a count above room when they don't fit or bound no solid (out then holds nothing
      // useful).
      inline uint32 hull_plane_corners(
        const vec3 *normals, const fp64 *offsets, uint32 count, const vec3 &centre, vec3 *out,
        uint32 room, mem::arena_ref scratch
      ) {
        const usize mark = scratch.pos();
        vec3             *dual = scratch.push_array<vec3>( count );
        for( uint32 f = 0; f < count; ++f ) {
          dual[f] = normals[f] / offsets[f];
        }
        quickhull_options exact;
        exact.tolerance    = 0;
        exact.interior     = hull_interior_none;
        const qh_build   d = quickhull( dual, count, scratch, false, exact, scratch, true );
        const hull_form &g = d.hull.form;
        uint32           r = g.face_count;
        if( g.dimension == 3 && r <= room ) {
          for( uint32 f = 0; f < r; ++f ) {
            // the dual face's plane m.y = q, about the origin of the dual points
            const vec3   m = g.normals[f];
            const uint32 c = g.corners[g.face_first[f]];
            const fp64   q = dot( m, vec3( g.x[c], g.y[c], g.z[c] ) ) + dot( m, g.centroid );
            out[f]         = centre + m / q;
          }
        } else if( g.dimension != 3 ) {
          r = room + 1;
        }
        scratch.pop( scratch.pos() - mark );
        return r;
      }

      // How far the corners stand beyond the plane n.(x - centre) <= offset.
      inline fp64 hull_crop_depth(
        const vec3 &n, fp64 offset, const vec3 *corners, uint32 count, const vec3 &centre
      ) {
        fp64 d = -DBL_MAX;
        for( uint32 k = 0; k < count; ++k ) {
          const fp64 t = dot( n, corners[k] - centre );
          d            = t > d ? t : d;
        }
        return d - offset;
      }

      // Planes, the one with the largest depth first.
      struct hull_deepest {
        const fp64 *depth;

        bool before( uint32 a, uint32 b ) const { return depth[a] > depth[b]; }
      };

      // The principal axes of the form's vertices (about its centroid): the eigenvectors of
      // their covariance, by cyclic Jacobi rotations. Columns of the returned basis; any
      // orthonormal basis when the vertices give none.
      struct hull_axes {
        vec3 axis[3];
      };

      inline hull_axes hull_principal_axes( const hull_form &h ) {
        fp64 c[3][3] = { { 0, 0, 0 }, { 0, 0, 0 }, { 0, 0, 0 } };
        for( uint32 v = 0; v < h.vertex_count; ++v ) {
          const fp64 p[3] = { h.x[v], h.y[v], h.z[v] };
          for( int i = 0; i < 3; ++i ) {
            for( int j = 0; j < 3; ++j ) {
              c[i][j] += p[i] * p[j];
            }
          }
        }
        fp64 e[3][3] = { { 1, 0, 0 }, { 0, 1, 0 }, { 0, 0, 1 } }; // rows: the axes so far
        for( int sweep = 0; sweep < 16; ++sweep ) {
          const fp64 off = c[0][1] * c[0][1] + c[0][2] * c[0][2] + c[1][2] * c[1][2];
          const fp64 on  = c[0][0] * c[0][0] + c[1][1] * c[1][1] + c[2][2] * c[2][2];
          if( off <= 1e-30 * on ) {
            break;
          }
          for( int p = 0; p < 2; ++p ) {
            for( int q = p + 1; q < 3; ++q ) {
              if( c[p][q] == 0 ) {
                continue;
              }
              // the rotation in the p, q plane that zeroes c[p][q]
              const fp64 theta = ( c[q][q] - c[p][p] ) / ( 2 * c[p][q] );
              const fp64 t     = ( theta >= 0 ? 1.0 : -1.0 ) /
                                 ( ( theta >= 0 ? theta : -theta ) + sqrt( theta * theta + 1 ) );
              const fp64 cs = 1 / sqrt( t * t + 1 ), sn = t * cs;
              for( int k = 0; k < 3; ++k ) {
                const fp64 a = c[k][p], b = c[k][q];
                c[k][p] = cs * a - sn * b;
                c[k][q] = sn * a + cs * b;
              }
              for( int k = 0; k < 3; ++k ) {
                const fp64 a = c[p][k], b = c[q][k];
                c[p][k] = cs * a - sn * b;
                c[q][k] = sn * a + cs * b;
              }
              for( int k = 0; k < 3; ++k ) {
                const fp64 a = e[p][k], b = e[q][k];
                e[p][k] = cs * a - sn * b;
                e[q][k] = sn * a + cs * b;
              }
            }
          }
        }
        hull_axes r;
        for( int i = 0; i < 3; ++i ) {
          r.axis[i] = vec3( e[i][0], e[i][1], e[i][2] );
        }
        return r;
      }

      // Crop (hull_cover_crop, PhysX's default): the box round the input on the exact hull's
      // principal axes, cut each time by the exact hull's plane it stands furthest beyond,
      // until the next cut would take it over the budget or none stands out. In scratch.
      inline hull_cover_points hull_crop(
        const vec3 *points, usize n, const quickhull_options &options, mem::arena_ref scratch
      ) {
        hull_cover_points r     = { nullptr, 0, 0, false };
        quickhull_options exact = options;
        exact.tolerance         = 0;
        exact.vertex_limit      = 0;
        exact.face_limit        = 0;
        exact.cover             = hull_cover_none;
        exact.measure_error     = false;
        const qh_build   b      = quickhull( points, n, scratch, false, exact, scratch, true );
        const hull_form &h      = b.hull.form;
        if( h.dimension != 3 ) {
          return r;
        }
        const uint32 nf      = h.face_count;
        fp64        *offsets = scratch.push_array<fp64>( nf ); // about h's centroid
        for( uint32 f = 0; f < nf; ++f ) {
          fp64 o = -DBL_MAX;
          for( uint32 k = h.face_first[f]; k < h.face_first[f + 1]; ++k ) {
            const uint32 v = h.corners[k];
            const fp64   d = dot( h.normals[f], vec3( h.x[v], h.y[v], h.z[v] ) );
            o              = d > o ? d : o;
          }
          offsets[f] = o;
        }
        // The vertex budget, at least a box's 8; a face budget counts the cut planes.
        uint32 room = options.vertex_limit != 0 ? options.vertex_limit : 0xffffffffu;
        room        = room < 8 ? 8 : room;
        const uint32 plane_room =
          options.face_limit != 0 ? ( options.face_limit < 6 ? 6 : options.face_limit ) : nf + 6;
        // The planes so far: the box's six, then the cuts.
        vec3           *normals = scratch.push_array<vec3>( usize( nf ) + 6 );
        fp64           *planes  = scratch.push_array<fp64>( usize( nf ) + 6 );
        const hull_axes axes    = hull_principal_axes( h );
        fp64            scale   = 0;
        for( int i = 0; i < 3; ++i ) {
          fp64 hi = -DBL_MAX, lo = DBL_MAX;
          for( uint32 v = 0; v < h.vertex_count; ++v ) {
            const fp64 d = dot( axes.axis[i], vec3( h.x[v], h.y[v], h.z[v] ) );
            hi           = d > hi ? d : hi;
            lo           = d < lo ? d : lo;
          }
          normals[2 * i]     = axes.axis[i];
          planes[2 * i]      = hi;
          normals[2 * i + 1] = -axes.axis[i];
          planes[2 * i + 1]  = -lo;
          scale              = hi - lo > scale ? hi - lo : scale;
        }
        uint32 count    = 6;
        uint32 room_out = room < 0x7fffffffu ? room : 2 * nf + 16;
        vec3  *corners  = scratch.push_array<vec3>( room_out );
        vec3  *next     = scratch.push_array<vec3>( room_out );
        uint32 ncorners =
          hull_plane_corners( normals, planes, count, h.centroid, corners, room_out, scratch );
        if( ncorners > room_out ) {
          return r;
        }
        // A max-heap of the planes by how far the corners stood beyond each when last
        // measured. Cuts only shrink the shape, so a measure is an upper bound: the top is
        // measured again, and taken when it still stands out at least as far as the next.
        // Below this a plane no longer cuts: the tolerance, as for the lean build (relative to
        // half the vertices' bounding box diagonal), and rounding.
        vec3 lo( h.x[0], h.y[0], h.z[0] ), hi = lo;
        for( uint32 v = 1; v < h.vertex_count; ++v ) {
          const vec3 p( h.x[v], h.y[v], h.z[v] );
          lo = vec3( p.x < lo.x ? p.x : lo.x, p.y < lo.y ? p.y : lo.y, p.z < lo.z ? p.z : lo.z );
          hi = vec3( p.x > hi.x ? p.x : hi.x, p.y > hi.y ? p.y : hi.y, p.z > hi.z ? p.z : hi.z );
        }
        const fp64 within = options.tolerance * 0.5 * len( hi - lo );
        const fp64 flat   = within > 1e-12 * scale ? within : 1e-12 * scale;
        bool       full   = false; // a cut was refused for the budget
        fp64      *depth  = scratch.push_array<fp64>( nf );
        typedef col::fixed_array<uint32> planes_left;
        col::heap<uint32, hull_deepest, planes_left> heap(
          planes_left( scratch, nf ), hull_deepest{ depth }
        );
        for( uint32 f = 0; f < nf; ++f ) {
          const fp64 d = hull_crop_depth( h.normals[f], offsets[f], corners, ncorners, h.centroid );
          if( d > flat ) {
            depth[f] = d;
            heap.items.push( f );
          }
        }
        heap.settle();
        while( count < plane_room && heap.count() > 0 ) {
          const uint32 top = heap.top();
          const fp64   d =
            hull_crop_depth( h.normals[top], offsets[top], corners, ncorners, h.centroid );
          if( d <= flat ) {
            heap.pop();
            continue;
          }
          // the next largest bound: the larger of the top's children
          fp64 next_bound = -DBL_MAX;
          if( heap.count() > 1 ) {
            next_bound = depth[heap.items[1]];
          }
          if( heap.count() > 2 && depth[heap.items[2]] > next_bound ) {
            next_bound = depth[heap.items[2]];
          }
          if( d < next_bound ) {
            depth[top] = d;
            heap.settle_top();
            continue;
          }
          normals[count] = h.normals[top];
          planes[count]  = offsets[top];
          const uint32 c =
            hull_plane_corners( normals, planes, count + 1, h.centroid, next, room_out, scratch );
          if( c > room ) {
            full = true;
            break;
          }
          heap.pop();
          ++count;
          ncorners = c;
          vec3 *t  = corners;
          corners  = next;
          next     = t;
        }
        r.points         = corners;
        r.count          = ncorners;
        r.build_points   = b.build_points;
        r.budget_reached = full || ( options.face_limit != 0 && count >= plane_room );
        return r;
      }

      // The covering hull's points (hull_cover), in scratch.
      inline hull_cover_points hull_cover(
        const vec3 *points, usize n, const quickhull_options &options, mem::arena_ref scratch
      ) {
        hull_cover_points r = { nullptr, 0, 0, false };
        if( !hull_covers( options ) || n == 0 || n > 0xffffffffu ) {
          return r;
        }
        return hull_crop( points, n, options, scratch );
      }

      // A covering hull's error (the input outside it) and overshoot (it outside the input):
      // the error pass of the input against the exact hull of the covering points, and of the
      // covering points against the input's exact hull (about one more build).
      struct hull_cover_measures {
        fp64 error;
        fp64 overshoot;
      };

      inline hull_cover_measures hull_cover_measure(
        const hull_cover_points &c, const vec3 *points, usize n, mem::arena_ref scratch
      ) {
        const usize mark = scratch.pos();
        quickhull_options exact;
        exact.tolerance       = 0;
        hull_cover_measures r = { 0, 0 };
        const qh_build own   = quickhull( c.points, c.count, scratch, false, exact, scratch, true );
        r.error              = hull_error_form( own.hull.form, points, n, scratch );
        const qh_build input = quickhull( points, n, scratch, false, exact, scratch, true );
        r.overshoot          = hull_error_form( input.hull.form, c.points, c.count, scratch );
        scratch.pop( scratch.pos() - mark );
        return r;
      }

      // ---- Support sampling (support_sample_options, hull.h) ----------------------------------

      constexpr uint32 ss_steps_limit = 64;

      // The input's support points in the sampled directions, each point once, in input order.
      struct ss_points {
        vec3  *points;
        uint32 count;
      };

      // The directions are the integer vectors (i, j, k) with the largest of |i|, |j|, |k| equal
      // to `steps`: the surface of a cube, 24 steps^2 + 2 of them. They are not normalised: a
      // direction's length doesn't change which point is furthest along it. One pass over the
      // points keeps, for every direction, the furthest point so far (the first on a tie).
      inline ss_points ss_sample(
        const vec3 *points, usize n, uint32 steps, mem::arena_ref scratch
      ) {
        const uint32 s     = steps < 1 ? 1 : ( steps > ss_steps_limit ? ss_steps_limit : steps );
        const uint32 count = 24 * s * s + 2;
        fp64        *dx    = scratch.push_array<fp64>( count );
        fp64        *dy    = scratch.push_array<fp64>( count );
        fp64        *dz    = scratch.push_array<fp64>( count );
        fp64        *best  = scratch.push_array<fp64>( count );
        uint32      *pick  = scratch.push_array<uint32>( count );
        const int32  side  = int32( s );
        uint32       d     = 0;
        for( int32 i = -side; i <= side; ++i ) {
          for( int32 j = -side; j <= side; ++j ) {
            for( int32 k = -side; k <= side; ++k ) {
              if( i == -side || i == side || j == -side || j == side || k == -side || k == side ) {
                dx[d] = fp64( i );
                dy[d] = fp64( j );
                dz[d] = fp64( k );
                ++d;
              }
            }
          }
        }
        for( uint32 k = 0; k < count; ++k ) {
          best[k] = dx[k] * points[0].x + dy[k] * points[0].y + dz[k] * points[0].z;
          pick[k] = 0;
        }
        for( usize i = 1; i < n; ++i ) {
          const fp64   px = points[i].x, py = points[i].y, pz = points[i].z;
          const uint32 at = uint32( i );
          for( uint32 k = 0; k < count; ++k ) {
            const fp64 h = dx[k] * px + dy[k] * py + dz[k] * pz;
            if( h > best[k] ) {
              best[k] = h;
              pick[k] = at;
            }
          }
        }
        // Each picked point once, in input order.
        uint8 *taken = scratch.push_array<uint8>( n );
        for( usize i = 0; i < n; ++i ) {
          taken[i] = 0;
        }
        uint32 found = 0;
        for( uint32 k = 0; k < count; ++k ) {
          found += taken[pick[k]] == 0 ? 1 : 0;
          taken[pick[k]] = 1;
        }
        ss_points r = { scratch.push_array<vec3>( found ), 0 };
        for( usize i = 0; i < n; ++i ) {
          if( taken[i] != 0 ) {
            r.points[r.count++] = points[i];
          }
        }
        return r;
      }

      // The Quickhull options for the support points' hull: the caller's, measuring only when
      // they cover, for the overshoot (the error is measured against the whole input instead).
      inline quickhull_options ss_build_options( const support_sample_options &sample ) {
        quickhull_options qh = sample.quickhull;
        qh.measure_error     = sample.measure_error && hull_covers( sample.quickhull );
        return qh;
      }

      // The report of a build on the support points, made the input's: the error, measured by
      // the caller, is against the whole input; the overshoot is 0 unless the hull covers.
      inline void ss_report(
        hull_build_report &r, usize input, const ss_points &s,
        const support_sample_options &sample
      ) {
        r.input_points = input;
        r.build_points = s.count;
        if( sample.measure_error && !hull_covers( sample.quickhull ) ) {
          r.overshoot = 0; // its vertices are input points
        }
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
