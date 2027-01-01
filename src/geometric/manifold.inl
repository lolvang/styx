#pragma once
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
      // angle in B's space since the history's points were found, res is those points back in
      // world space, each A point moved onto the old normal through its B point; the points the
      // move took more than the margin apart (by more than the move allowed, as the cap keeps
      // points at the margin's edge) dropped. The contact is the deepest point's. False when off,
      // when the history has been reused limit frames in a row (limit above 0), when the pose
      // moved further, or when no point is left or none overlaps.
      inline bool still_points(
        manifold_res &res, const shape &a, const shape &b, fp64 margin,
        const manifold_history &history, fp64 move, fp64 angle, uint32 limit
      ) {
        if(
          move <= 0 || history.count == 0 || history.refine_rising ||
          ( limit > 0 && history.still_frames >= limit )
        ) {
          return false;
        }
        const vec3 offset = rotate( a.position - b.position, conj( b.rotation ) );
        const quat turn   = conj( b.rotation ) * a.rotation;
        if(
          len( offset - history.found_offset ) > move * margin ||
          std::fabs( dot( turn, history.found_turn ) ) < sin_cos( 0.5 * angle ).cos
        ) {
          return false;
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
          return false;
        }
        for( uint32 k = count; k < manifold_point_room; ++k ) {
          res.points[k].point_a  = vec3( 0, 0, 0 );
          res.points[k].point_b  = vec3( 0, 0, 0 );
          res.points[k].distance = 0;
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
        return true;
      }
    } // namespace helpers

    inline manifold_res convex_manifold(
      const shape &a, const shape &b, mem::arena_ref scratch, fp64 margin, const vec3 &direction,
      const manifold_history &history, const manifold_options &options, const contact_motion *motion
    ) {
      manifold_res res;
      if(
        helpers::still_points(
          res, a, b, margin, history, options.still_move, options.still_angle, options.still_limit
        )
      ) {
        return res;
      }
      helpers::need_convex( a, b, "styx::geometric::convex_manifold takes convex shapes only" );
      const helpers::contact_shapes with = helpers::contact_shapes_of( a, b, margin );
      const vec3        warm  = helpers::warm_normal_of( b, history, options.warm_query );
      const contact_res found = helpers::manifold_query( with, scratch, direction, warm, motion );
      res = helpers::face_points( with, scratch, margin, found, history, options );
      helpers::set_found_pose( res, a, b );
      return res;
    }

    namespace helpers {
      inline manifold_res face_points(
        const contact_shapes &with, mem::arena_ref scratch, fp64 margin, const contact_res &found,
        const manifold_history &history, const manifold_options &options
      ) {
        manifold_res res;
        res.contact = found;
        res.normal  = res.contact.normal;
        res.count   = 0;
        for( uint32 k = 0; k < manifold_point_room; ++k ) {
          res.points[k].point_a  = vec3( 0, 0, 0 );
          res.points[k].point_b  = vec3( 0, 0, 0 );
          res.points[k].distance = 0;
        }
        if( res.contact.status == contact_separated ) {
          return res;
        }
        // Until the faces are found, the depths carry over.
        res.refine_depth[0] = history.refine_depth[0];
        res.refine_depth[1] = history.refine_depth[1];
        // The contact's own point, used when the features give no better.
        res.count              = 1;
        res.points[0].point_a  = res.contact.point_a;
        res.points[0].point_b  = res.contact.point_b;
        res.points[0].distance = res.contact.distance;

        const shape              &a     = with.a;
        const shape              &b     = with.b;
        const fp64                ra    = a.core.radius;
        const fp64                rb    = b.core.radius;
        const usize               start = scratch.pos();
        vec3                      n     = res.contact.normal;
        helpers::manifold_feature fa    = helpers::feature( a, -n, scratch );
        helpers::manifold_feature fb    = helpers::feature( b, n, scratch );
        // A split face grown where the other feature reaches past it, to its depth; when both
        // are, A once more against B's grown face. A face cut short by its depth asks for one
        // level more next frame.
        {
          const uint32     da = history.refine_depth[0], db = history.refine_depth[1];
          const uint32     cm     = options.refine_corners_most;
          refine_res       grow_a = refine_feature( a, fa, fb, da, cm, scratch );
          const refine_res grow_b = refine_feature( b, fb, fa, db, cm, scratch );
          if( grow_b.grew ) {
            grow_a = refine_feature( a, fa, fb, da, cm, scratch );
          }
          const uint32 most   = options.refine_depth_most < 255 ? options.refine_depth_most : 255;
          const bool   up_a   = grow_a.wants_deeper && da < most,
                       up_b   = grow_b.wants_deeper && db < most;
          res.refine_depth[0] = uint8( up_a ? da + 1 : ( da < most ? da : most ) );
          res.refine_depth[1] = uint8( up_b ? db + 1 : ( db < most ? db : most ) );
          res.refine_rising   = up_a || up_b;
        }

        // The reference feature: a polygon if either is one, else A's edge when both are edges.
        const fp64 align_a = fabs( dot( fa.normal, n ) );
        const fp64 align_b = fabs( dot( fb.normal, n ) );
        bool       ref_a;
        if(
          fa.count >= 3 && ( fb.count < 3 || align_a + options.reference_hysteresis >= align_b )
        ) {
          ref_a = true;
        } else if( fb.count >= 3 ) {
          ref_a = false;
        } else if( fa.count == 2 && fb.count == 2 ) {
          ref_a = true;
        } else {
          scratch.pop( scratch.pos() - start );
          return res; // a point on either side: the contact's point is the manifold
        }
        const helpers::manifold_feature &ref = ref_a ? fa : fb;
        const helpers::manifold_feature &inc = ref_a ? fb : fa;

        bool snapped = false;
        if( ref.count >= 3 && options.snap_angle > 0 ) {
          const vec3 face = ref_a ? -ref.normal : ref.normal; // from B towards A
          if( dot( face, n ) >= sin_cos( options.snap_angle ).cos ) {
            n       = face;
            snapped = true;
          }
        }

        // Clip the incident feature to the prism the reference feature sweeps along n (for an
        // edge, the slab between the planes square to it at its ends).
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
          centre       = centre / fp64( ref.count );
          bool clipped = false;
          if( options.interval_clip && inc.count >= 3 ) {
            count   = helpers::interval_face( inc, ref, n, buf0, scratch );
            clipped = count != ~uint32( 0 );
            count   = clipped ? count : inc.count;
          }
          // Box3D's early stop: no more clips once the polygon has fewer than 3 corners.
          const uint32 least = options.clip_stop && count >= 3 ? 3 : 1;
          for( uint32 k = 0; k < ref.count && count >= least && !clipped; ++k ) {
            const vec3 &p = ref.points[k];
            const vec3 &q = ref.points[k + 1 == ref.count ? 0 : k + 1];
            vec3        m = cross( q - p, n );
            if( dot( m, m ) == 0 ) {
              continue;
            }
            if( dot( m, centre - p ) > 0 ) {
              m = -m;
            }
            count   = helpers::clip( buf0, count, m, dot( m, p ), buf1 );
            vec3 *t = buf0;
            buf0    = buf1;
            buf1    = t;
          }
          // Then, face against face (the incident face within the hysteresis of the normal, about
          // 11.5 degrees), the part beyond the margin goes: cut at the margin rather than losing a
          // corner past it, so that a face resting on a larger one keeps the area of it in contact.
          // Edges and steep faces keep only their points within the margin.
          const fp64 nn   = dot( ref.normal, n );
          const bool flat = options.face_cut && inc.count >= 3 &&
                            fabs( dot( inc.normal, n ) ) + options.reference_hysteresis >= 1;
          if( flat && fabs( nn ) >= 0.1 && count > 0 ) {
            const fp64 s     = ref_a ? 1 : -1;
            const fp64 reach = ( margin > 0 ? margin : 0 ) + ra + rb;
            const vec3 m     = ref.normal * ( -s / nn );
            count            = helpers::clip(
              buf0, count, m, reach - s * dot( ref.normal, ref.points[0] ) / nn, buf1
            );
            vec3 *t = buf0;
            buf0    = buf1;
            buf1    = t;
          }
        } else {
          const vec3 e = ref.points[1] - ref.points[0];
          count        = helpers::clip( buf0, count, -e, -dot( e, ref.points[0] ), buf1 );
          count        = helpers::clip( buf1, count, e, dot( e, ref.points[1] ), buf0 );
        }

        // Each clipped point q of the incident core and the point of the reference core along n
        // from it; kept when within the margin of touching.
        manifold_point *pts     = scratch.push_array<manifold_point>( count > 0 ? count : 1 );
        uint32          kept    = 0;
        const fp64      size    = 1 + len( res.contact.point_a );
        const fp64      tol     = 1e-9 * size;
        const fp64      keep    = ( margin > 0 ? margin : 0 ) + tol;
        fp64            deepest = 1e300;
        for( uint32 k = 0; k < count; ++k ) {
          const vec3 q = buf0[k];
          vec3       other; // the reference core's point for q
          if( ref.count >= 3 ) {
            // along n onto the reference face's plane
            const fp64 nn = dot( ref.normal, n );
            if( fabs( nn ) < 0.1 ) {
              continue; // the face nearly along the normal: no point on it along n
            }
            other = q + n * ( dot( ref.normal, ref.points[0] - q ) / nn );
          } else {
            // the closest point of the reference edge: two edges side by side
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
          const fp64 lateral  = len( g - n * d_core ); // 0 on a face; edges may be off by a little
          const fp64 distance = d_core - ra - rb;
          if( distance > keep || lateral > keep ) {
            continue;
          }
          bool same = false;
          for( uint32 j = 0; j < kept; ++j ) {
            const vec3 off = pts[j].point_b - ( pb_core + n * rb );
            same           = same || dot( off, off ) <= tol * tol;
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
            const bool *old = nullptr;
            if( options.pick_keep > 0 && history.count > 0 ) {
              old = helpers::old_candidates(
                pts, kept, a, b, history, options.warm_reach * margin, scratch
              );
            }
            picked = helpers::reduce(
              pts, kept, n, pick, options.far_pick, old, options.pick_keep, 0.02 * margin
            );
          }
          // The clipped feature missed the deepest point (a curved feature between its vertices):
          // the contact's point goes in instead of the shallowest.
          uint32 out = 0;
          if( !snapped && deepest > res.contact.distance + 1e-8 * size ) {
            out = 1; // points[0] holds the contact's point already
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
      manifold_res res;
      if(
        helpers::still_points(
          res, a, b, margin, history, options.still_move, options.still_angle, options.still_limit
        )
      ) {
        return res;
      }
      helpers::need_convex( a, b, "styx::geometric::convex_cap_manifold takes convex shapes only" );
      const helpers::contact_shapes with = helpers::contact_shapes_of( a, b, margin );
      const vec3        warm  = helpers::warm_normal_of( b, history, options.warm_query );
      const contact_res found = helpers::manifold_query( with, scratch, direction, warm, motion );
      res = helpers::cap_points( with, scratch, margin, found, history, options );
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
        if( !has_cap( with.a ) || !has_cap( with.b ) ) {
          return face_points( with, scratch, margin, found, history, manifold_options() );
        }
        helpers::cap_work wk;
        manifold_res     &res = wk.res;
        wk.sa                 = &with.a;
        wk.sb                 = &with.b;
        wk.margin             = margin;
        wk.history            = &history;
        wk.options            = &options;
        wk.counts             = options.counts;
        res.contact           = found;
        for( uint32 k = 0; k < manifold_point_room; ++k ) {
          res.points[k].point_a  = vec3( 0, 0, 0 );
          res.points[k].point_b  = vec3( 0, 0, 0 );
          res.points[k].distance = 0;
        }
        res.normal = res.contact.normal;
        res.count  = 0;
        if( res.contact.status == contact_separated ) {
          return res;
        }
        res.count              = 1;
        res.points[0].point_a  = res.contact.point_a;
        res.points[0].point_b  = res.contact.point_b;
        res.points[0].distance = res.contact.distance;
        helpers::cap_stage_caps( wk, margin, scratch );
        if( wk.ca.planes == 0 || wk.cb.planes == 0 ) {
          scratch.pop( scratch.pos() - wk.start );
          return res;
        }
        helpers::cap_stage_outlines( wk, scratch );
        if( !helpers::cap_stage_intersect( wk, margin, scratch ) ) {
          scratch.pop( scratch.pos() - wk.start );
          return res;
        }
        helpers::cap_stage_clips( wk, scratch );
        helpers::cap_stage_candidates( wk, scratch );
        helpers::cap_stage_points( wk, scratch );
        scratch.pop( scratch.pos() - wk.start );
        return res;
      }
    } // namespace helpers
  } // namespace geometric
} // namespace styx
