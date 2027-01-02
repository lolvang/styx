#pragma once
#include "../util/swap.h"
#include "helpers/cap_manifold_helpers.inl"
#include "helpers/manifold_helpers.inl"

namespace styx {
  namespace geometric {
    namespace helpers {
      inline manifold_res face_points(
        const contact_shapes &with, mem::arena_ref scratch, fp64 margin, const contact_res &found,
        const manifold_history &history, const manifold_options &options
      );
      inline manifold_res cap_points(
        const contact_shapes &with, mem::arena_ref scratch, fp64 margin, const contact_res &found,
        const manifold_history &history, const cap_manifold_options &options
      );

      // The contact query: convex_contact(), or, given last frame's normal (not zero), GJK started
      // from it and EPA when deep (gjk_epa_contact()), so a resting pair skips MPR's walk in from
      // the shapes' centres.
      inline contact_res manifold_query(
        const contact_shapes &with, mem::arena_ref scratch, const vec3 &direction,
        const vec3 &warm_normal, const contact_motion *motion
      ) {
        if( warm_normal.x == 0 && warm_normal.y == 0 && warm_normal.z == 0 ) {
          return convex_query( with, scratch, direction, motion );
        }
        return gjk_epa_query( with, scratch, warm_normal );
      }

      // Last frame's normal in world space when the warm query is on and there is a history,
      // else zero.
      inline vec3 warm_normal_of( const shape &b, const manifold_history &history, bool on ) {
        if( !on || history.count == 0 ) {
          return vec3( 0, 0, 0 );
        }
        return rotate( history.normal_b, b.rotation );
      }

      // A's position and rotation in B's space, as the result keeps them.
      inline void set_found_pose( manifold_res &res, const shape &a, const shape &b ) {
        res.found_offset = rotate( a.position - b.position, conj( b.rotation ) );
        res.found_turn   = conj( b.rotation ) * a.rotation;
        res.still_frames = 0;
      }

      // The pose shortcut: when A has moved less than move times the margin and turned less than
      // angle in B's space since the history's points were found, those points back in
      // world space, each A point moved onto the old normal through its B point; the points the
      // move took more than the margin apart (by more than the move allowed, as the cap keeps
      // points at the margin's edge) dropped. The contact is the deepest point's. No points when
      // off, when the history has been reused limit frames in a row (limit above 0), when the pose
      // moved further, or when no point is left or none overlaps.
      inline manifold_res still_points(
        const shape &a, const shape &b, fp64 margin, const manifold_history &history, fp64 move,
        fp64 angle, uint32 limit
      ) {
        manifold_res res;
        res.count = 0;
        if(
          move <= 0 || history.count == 0 || history.refine_rising ||
          ( limit > 0 && history.still_frames >= limit )
        ) {
          return res;
        }
        const vec3 offset = rotate( a.position - b.position, conj( b.rotation ) );
        const quat turn   = conj( b.rotation ) * a.rotation;
        if(
          len( offset - history.found_offset ) > move * margin ||
          std::fabs( dot( turn, history.found_turn ) ) < sin_cos( 0.5 * angle ).cos
        ) {
          return res;
        }
        const vec3 n     = rotate( history.normal_b, b.rotation );
        uint32     count = 0, deepest = 0;
        for( uint32 k = 0; k < history.count; ++k ) {
          const vec3 pa = a.position + rotate( history.point_a[k], a.rotation );
          const vec3 pb = b.position + rotate( history.point_b[k], b.rotation );
          const fp64 d  = dot( pa - pb, n );
          if( d > margin * ( 1 + move ) ) {
            continue;
          }
          res.points[count].point_a  = pb + n * d;
          res.points[count].point_b  = pb;
          res.points[count].distance = d;
          if( count > 0 && d < res.points[deepest].distance ) {
            deepest = count;
          }
          ++count;
        }
        if( count == 0 || res.points[deepest].distance > 0 ) {
          return res;
        }
        res.count                  = count;
        res.normal                 = n;
        res.contact.status         = contact_shallow;
        res.contact.converged      = true;
        res.contact.chosen_normal  = false;
        res.contact.mpr_iterations = 0;
        res.contact.gjk_iterations = 0;
        res.contact.epa_iterations = 0;
        res.contact.distance       = res.points[deepest].distance;
        res.contact.point_a        = res.points[deepest].point_a;
        res.contact.point_b        = res.points[deepest].point_b;
        res.contact.normal         = n;
        res.contact.part_a         = 0;
        res.contact.part_b         = 0;
        res.found_offset           = history.found_offset;
        res.found_turn             = history.found_turn;
        res.still_frames           = history.still_frames + 1;
        res.refine_depth[0]        = history.refine_depth[0];
        res.refine_depth[1]        = history.refine_depth[1];
        res.refine_rising          = false;
        return res;
      }
    } // namespace helpers

    inline manifold_res convex_manifold(
      const shape &a, const shape &b, mem::arena_ref scratch, fp64 margin, const vec3 &direction,
      const manifold_history &history, const manifold_options &options, const contact_motion *motion
    ) {
      {
        const manifold_res still = helpers::still_points(
          a, b, margin, history, options.still_move, options.still_angle, options.still_limit
        );
        if( still.count > 0 ) {
          return still;
        }
      }
      helpers::need_convex( a, b, "styx::geometric::convex_manifold takes convex shapes only" );
      const helpers::contact_shapes with = helpers::contact_shapes_of( a, b, margin );
      const vec3        warm  = helpers::warm_normal_of( b, history, options.warm_query );
      const contact_res found = helpers::manifold_query( with, scratch, direction, warm, motion );
      manifold_res res = helpers::face_points( with, scratch, margin, found, history, options );
      helpers::set_found_pose( res, a, b );
      return res;
    }

    namespace helpers {
      // How deep each split face may grow next frame (A's, then B's), and whether either goes up.
      struct grown_faces {
        uint8 depth[2];
        bool  rising;
      };

      // A split face grown where the other feature reaches past it, to its depth; when both are, A
      // once more against B's grown face. A face cut short by its depth asks for one level more
      // next frame.
      STYX_FORCE_INLINE grown_faces grow_faces(
        const shape &a, const shape &b, manifold_feature &fa, manifold_feature &fb,
        const uint8 depth[2], const manifold_options &options, mem::arena_ref scratch
      ) {
        const uint32     da = depth[0], db = depth[1];
        const uint32     cm     = options.refine_corners_most;
        refine_res       grow_a = refine_feature( a, fa, fb, da, cm, scratch );
        const refine_res grow_b = refine_feature( b, fb, fa, db, cm, scratch );
        if( grow_b.grew ) {
          grow_a = refine_feature( a, fa, fb, da, cm, scratch );
        }
        const uint32 most = options.refine_depth_most < 255 ? options.refine_depth_most : 255;
        const bool   up_a = grow_a.wants_deeper && da < most;
        const bool   up_b = grow_b.wants_deeper && db < most;
        grown_faces  r;
        r.depth[0] = uint8( ( da < most ? da : most ) + ( up_a ? 1 : 0 ) );
        r.depth[1] = uint8( ( db < most ? db : most ) + ( up_b ? 1 : 0 ) );
        r.rising   = up_a || up_b;
        return r;
      }

      // The reference feature, which the other, the incident one, is clipped to along n.
      struct feature_pair {
        const manifold_feature *ref; // null when neither will do
        const manifold_feature *inc;
        bool                    ref_a;   // the reference is A's
        bool                    snapped; // n is the reference face's normal, not the contact's
        vec3                    n;       // from B towards A
      };

      // A polygon if either is one, else A's edge when both are edges.
      STYX_FORCE_INLINE feature_pair pair_features(
        const manifold_feature &fa, const manifold_feature &fb, const vec3 &n,
        const manifold_options &options
      ) {
        feature_pair r       = { nullptr, nullptr, true, false, n };
        const fp64   align_a = fabs( dot( fa.normal, n ) );
        const fp64   align_b = fabs( dot( fb.normal, n ) );
        if(
          fa.count >= 3 && ( fb.count < 3 || align_a + options.reference_hysteresis >= align_b )
        ) {
          r.ref_a = true;
        } else if( fb.count >= 3 ) {
          r.ref_a = false;
        } else if( fa.count != 2 || fb.count != 2 ) {
          return r; // a point on either side
        }
        r.ref = r.ref_a ? &fa : &fb;
        r.inc = r.ref_a ? &fb : &fa;
        if( r.ref->count >= 3 && options.snap_angle > 0 ) {
          const vec3 face = r.ref_a ? -r.ref->normal : r.ref->normal; // from B towards A
          if( dot( face, n ) >= sin_cos( options.snap_angle ).cos ) {
            r.n       = face;
            r.snapped = true;
          }
        }
        return r;
      }

      // The incident feature's points while they are clipped, with room for the next ones.
      struct clipped_points {
        vec3  *points;
        vec3  *spare;
        uint32 count;
      };

      // Clips them to dot( m, p ) <= c.
      STYX_FORCE_INLINE void clip_points( clipped_points &w, const vec3 &m, fp64 c ) {
        w.count = clip( w.points, w.count, m, c, w.spare );
        util::swap( w.points, w.spare );
      }

      // Clips them to the prism that the reference face sweeps along n.
      STYX_FORCE_INLINE void clip_to_face(
        clipped_points &w, const feature_pair &f, const manifold_options &options,
        mem::arena_ref scratch
      ) {
        const manifold_feature &ref = *f.ref;
        if( options.interval_clip && f.inc->count >= 3 ) {
          const uint32 count = interval_face( *f.inc, ref, f.n, w.points, scratch );
          if( count != ~uint32( 0 ) ) {
            w.count = count;
            return;
          }
        }
        vec3 centre( 0, 0, 0 );
        for( uint32 k = 0; k < ref.count; ++k ) {
          centre += ref.points[k];
        }
        centre = centre / fp64( ref.count );
        // Box3D's early stop: no more clips once the polygon has fewer than 3 corners.
        const uint32 least = options.clip_stop && w.count >= 3 ? 3 : 1;
        for( uint32 k = 0; k < ref.count && w.count >= least; ++k ) {
          const vec3 &p = ref.points[k];
          const vec3 &q = ref.points[k + 1 == ref.count ? 0 : k + 1];
          vec3        m = cross( q - p, f.n );
          if( dot( m, m ) == 0 ) {
            continue;
          }
          if( dot( m, centre - p ) > 0 ) {
            m = -m;
          }
          clip_points( w, m, dot( m, p ) );
        }
      }

      // Face against face (the incident face within the hysteresis of the normal, about 11.5
      // degrees), the part further than `reach` from the reference face goes: cut there rather than
      // losing a corner past it, so that a face resting on a larger one keeps the area of it in
      // contact. Edges and steep faces keep only their points within the margin.
      STYX_FORCE_INLINE void clip_to_reach(
        clipped_points &w, const feature_pair &f, fp64 reach, const manifold_options &options
      ) {
        const fp64 nn   = dot( f.ref->normal, f.n );
        const bool flat = options.face_cut && f.inc->count >= 3 &&
                          fabs( dot( f.inc->normal, f.n ) ) + options.reference_hysteresis >= 1;
        if( flat && fabs( nn ) >= 0.1 && w.count > 0 ) {
          const fp64 s = f.ref_a ? 1 : -1;
          clip_points(
            w, f.ref->normal * ( -s / nn ), reach - s * dot( f.ref->normal, f.ref->points[0] ) / nn
          );
        }
      }

      // The incident feature clipped to the prism the reference feature sweeps along n: for an
      // edge, the slab between the planes square to it at its ends.
      STYX_FORCE_INLINE clipped_points clip_incident(
        const feature_pair &f, fp64 reach, const manifold_options &options, mem::arena_ref scratch
      ) {
        const manifold_feature &ref = *f.ref, &inc = *f.inc;
        const uint32            room = inc.count + ref.count + 2;
        clipped_points          w;
        w.points = scratch.push_array<vec3>( room );
        w.spare  = scratch.push_array<vec3>( room );
        w.count  = inc.count;
        for( uint32 k = 0; k < inc.count; ++k ) {
          w.points[k] = inc.points[k];
        }
        if( ref.count >= 3 ) {
          clip_to_face( w, f, options, scratch );
          clip_to_reach( w, f, reach, options );
        } else {
          const vec3 e = ref.points[1] - ref.points[0];
          clip_points( w, -e, -dot( e, ref.points[0] ) );
          clip_points( w, e, dot( e, ref.points[1] ) );
        }
        return w;
      }

      // The reference core's point for q, a point of the incident one: along n from it on a face's
      // plane, `nn` being dot( ref.normal, n ), or the closest on an edge (two edges side by side).
      STYX_FORCE_INLINE vec3
        reference_point( const manifold_feature &ref, const vec3 &q, const vec3 &n, fp64 nn ) {
        if( ref.count >= 3 ) {
          return q + n * ( dot( ref.normal, ref.points[0] - q ) / nn );
        }
        const vec3 e  = ref.points[1] - ref.points[0];
        const fp64 ee = dot( e, e );
        const fp64 t  = ee > 0 ? dot( q - ref.points[0], e ) / ee : 0;
        return ref.points[0] + e * clamp( t, 0, 1 );
      }

      struct paired_points {
        manifold_point *points;
        uint32          count;
        fp64            deepest; // the least distance
      };

      // The clipped points with those of the reference core along n from them, the ones within
      // `keep` of touching. Points within `tol` of an earlier one are left out.
      STYX_FORCE_INLINE paired_points pair_points(
        const feature_pair &f, const clipped_points &w, fp64 ra, fp64 rb, fp64 keep, fp64 tol,
        mem::arena_ref scratch
      ) {
        paired_points r  = { nullptr, 0, 1e300 };
        const vec3    n  = f.n;
        const fp64    nn = dot( f.ref->normal, n );
        if( f.ref->count >= 3 && fabs( nn ) < 0.1 ) {
          return r; // the face nearly along the normal: no point on it along n
        }
        r.points = scratch.push_array<manifold_point>( w.count > 0 ? w.count : 1 );
        for( uint32 k = 0; k < w.count; ++k ) {
          const vec3 q        = w.points[k];
          const vec3 other    = reference_point( *f.ref, q, n, nn );
          const vec3 pa_core  = f.ref_a ? other : q;
          const vec3 pb_core  = f.ref_a ? q : other;
          const vec3 g        = pa_core - pb_core;
          const fp64 d_core   = dot( g, n );
          const fp64 lateral  = len( g - n * d_core ); // 0 on a face; edges may be off by a little
          const fp64 distance = d_core - ra - rb;
          if( distance > keep || lateral > keep ) {
            continue;
          }
          const vec3 point_b = pb_core + n * rb;
          bool       same    = false;
          for( uint32 j = 0; j < r.count; ++j ) {
            const vec3 off = r.points[j].point_b - point_b;
            same           = same || dot( off, off ) <= tol * tol;
          }
          if( same ) {
            continue;
          }
          manifold_point &p = r.points[r.count++];
          p.point_a         = pa_core - n * ra;
          p.point_b         = point_b;
          p.distance        = distance;
          r.deepest         = distance < r.deepest ? distance : r.deepest;
        }
        return r;
      }

      struct picked_points {
        uint32 index[4];
        uint32 count;
      };

      // At most four of them, last frame's preferred.
      STYX_FORCE_INLINE picked_points pick_points(
        const paired_points &p, const contact_shapes &with, const vec3 &n, fp64 margin,
        const manifold_history &history, const manifold_options &options, mem::arena_ref scratch
      ) {
        picked_points r;
        if( p.count <= 4 ) {
          for( uint32 k = 0; k < p.count; ++k ) {
            r.index[k] = k;
          }
          r.count = p.count;
          return r;
        }
        const bool *old = nullptr;
        if( options.pick_keep > 0 && history.count > 0 ) {
          old = old_candidates(
            p.points, p.count, with.a, with.b, history, options.warm_reach * margin, scratch
          );
        }
        r.count = reduce(
          p.points, p.count, n, r.index, options.far_pick, old, options.pick_keep, 0.02 * margin
        );
        return r;
      }

      // Takes the shallowest of four away.
      inline void drop_shallowest( picked_points &r, const manifold_point *points ) {
        uint32 shallow = 0;
        for( uint32 k = 1; k < 4; ++k ) {
          if( points[r.index[k]].distance > points[r.index[shallow]].distance ) {
            shallow = k;
          }
        }
        r.index[shallow] = r.index[3];
        r.count          = 3;
      }

      inline manifold_res face_points(
        const contact_shapes &with, mem::arena_ref scratch, fp64 margin, const contact_res &found,
        const manifold_history &history, const manifold_options &options
      ) {
        manifold_res res;
        res.contact = found;
        res.normal  = res.contact.normal;
        res.count   = 0;
        if( res.contact.status == contact_separated ) {
          return res;
        }
        // The contact's own point, used when the features give no better.
        res.count              = 1;
        res.points[0].point_a  = res.contact.point_a;
        res.points[0].point_b  = res.contact.point_b;
        res.points[0].distance = res.contact.distance;

        const usize       start = scratch.pos();
        manifold_feature  fa    = feature( with.a, -res.contact.normal, scratch );
        manifold_feature  fb    = feature( with.b, res.contact.normal, scratch );
        const grown_faces grown =
          grow_faces( with.a, with.b, fa, fb, history.refine_depth, options, scratch );
        res.refine_depth[0] = grown.depth[0];
        res.refine_depth[1] = grown.depth[1];
        res.refine_rising   = grown.rising;

        const feature_pair f = pair_features( fa, fb, res.contact.normal, options );
        if( f.ref == nullptr ) {
          scratch.pop( scratch.pos() - start );
          return res; // the contact's point is the manifold
        }
        const fp64 ra = with.a.core.radius, rb = with.b.core.radius;
        const fp64 within = margin > 0 ? margin : 0;
        const fp64 size   = 1 + len( res.contact.point_a );
        const fp64 tol    = 1e-9 * size;

        const clipped_points w = clip_incident( f, within + ra + rb, options, scratch );
        const paired_points  p = pair_points( f, w, ra, rb, within + tol, tol, scratch );
        if( p.count > 0 ) {
          picked_points pick = pick_points( p, with, f.n, margin, history, options, scratch );
          res.normal         = f.n;
          res.count          = 0;
          // The clipped feature missed the deepest point (a curved feature between its vertices):
          // the contact's point, in points[0] already, stays instead of the shallowest.
          if( !f.snapped && p.deepest > res.contact.distance + 1e-8 * size ) {
            res.count = 1;
            if( pick.count == 4 ) {
              drop_shallowest( pick, p.points );
            }
          }
          for( uint32 k = 0; k < pick.count; ++k ) {
            res.points[res.count++] = p.points[pick.index[k]];
          }
        }
        scratch.pop( scratch.pos() - start );
        return res;
      }

    } // namespace helpers

    shape part_of( const shape &s, uint32 part ); // combined.h

    inline manifold_history manifold_history_of(
      const manifold_res &m, const shape &whole_a, const shape &whole_b
    ) {
      const shape      a = part_of( whole_a, m.contact.part_a );
      const shape      b = part_of( whole_b, m.contact.part_b );
      manifold_history h;
      h.part_a = m.contact.part_a;
      h.part_b = m.contact.part_b;
      h.count  = m.count;
      for( uint32 k = 0; k < m.count; ++k ) {
        h.point_a[k] = rotate( m.points[k].point_a - a.position, conj( a.rotation ) );
        h.point_b[k] = rotate( m.points[k].point_b - b.position, conj( b.rotation ) );
      }
      h.normal_b     = rotate( m.normal, conj( b.rotation ) );
      h.found_offset = m.found_offset;
      h.found_turn   = m.found_turn;
      h.still_frames = m.still_frames;
      if( m.count > 0 ) {
        h.refine_depth[0] = m.refine_depth[0];
        h.refine_depth[1] = m.refine_depth[1];
        h.refine_rising   = m.refine_rising;
      }
      return h;
    }

    inline col::slice<manifold_history> manifold_histories_of(
      col::slice<const manifold_res> m, const shape &a, const shape &b, mem::arena_ref arena
    ) {
      manifold_history *h = arena.push_array<manifold_history>( m.count );
      for( usize i = 0; i < m.count; ++i ) {
        h[i] = manifold_history_of( m.data[i], a, b );
      }
      return col::slice<manifold_history>{ h, m.count };
    }

    inline manifold_res convex_cap_manifold(
      const shape &a, const shape &b, mem::arena_ref scratch, fp64 margin, const vec3 &direction,
      const manifold_history &history, const cap_manifold_options &options,
      const contact_motion *motion
    ) {
      {
        const manifold_res still = helpers::still_points(
          a, b, margin, history, options.still_move, options.still_angle, options.still_limit
        );
        if( still.count > 0 ) {
          return still;
        }
      }
      helpers::need_convex( a, b, "styx::geometric::convex_cap_manifold takes convex shapes only" );
      const helpers::contact_shapes with = helpers::contact_shapes_of( a, b, margin );
      const vec3        warm  = helpers::warm_normal_of( b, history, options.warm_query );
      const contact_res found = helpers::manifold_query( with, scratch, direction, warm, motion );
      manifold_res      res = helpers::cap_points( with, scratch, margin, found, history, options );
      helpers::set_found_pose( res, a, b );
      return res;
    }

    inline manifold_res manifold_at(
      const shape &a, const shape &b, mem::arena_ref scratch, const contact_res &found, fp64 margin,
      const manifold_options &options
    ) {
      manifold_res res = helpers::face_points(
        helpers::contact_shapes_of( a, b, margin ), scratch, margin, found, manifold_history(),
        options
      );
      helpers::set_found_pose( res, a, b );
      return res;
    }

    inline manifold_res cap_manifold_at(
      const shape &a, const shape &b, mem::arena_ref scratch, const contact_res &found, fp64 margin,
      const cap_manifold_options &options
    ) {
      manifold_res res = helpers::cap_points(
        helpers::contact_shapes_of( a, b, margin ), scratch, margin, found, manifold_history(),
        options
      );
      helpers::set_found_pose( res, a, b );
      return res;
    }

    namespace helpers {
      inline manifold_res cap_points(
        const contact_shapes &with, mem::arena_ref scratch, fp64 margin, const contact_res &found,
        const manifold_history &history, const cap_manifold_options &options
      ) {
        if( found.status == contact_separated || !has_cap( with.a ) || !has_cap( with.b ) ) {
          return face_points( with, scratch, margin, found, history, manifold_options() );
        }
        cap_work wk;
        wk.sa                  = &with.a;
        wk.sb                  = &with.b;
        wk.margin              = margin;
        wk.history             = &history;
        wk.options             = &options;
        wk.counts              = options.counts;
        manifold_res &res      = wk.res;
        res.contact            = found;
        res.normal             = res.contact.normal;
        res.count              = 1;
        res.points[0].point_a  = res.contact.point_a;
        res.points[0].point_b  = res.contact.point_b;
        res.points[0].distance = res.contact.distance;
        const usize mark       = scratch.pos();
        wk.find_caps( scratch );
        if( wk.ca.planes > 0 && wk.cb.planes > 0 ) {
          wk.find_outlines( scratch );
          if( wk.intersect_outlines( scratch ) ) {
            wk.clip_region_to_reach( scratch );
            wk.find_candidates( scratch );
            wk.find_points( scratch );
          }
        }
        scratch.pop( scratch.pos() - mark );
        return res;
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
