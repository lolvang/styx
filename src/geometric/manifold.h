#pragma once
#include "contact.h"

namespace styx {
  namespace geometric {
    // A contact manifold: a few points that together hold two shapes resting on each other,
    // where contact() gives one. It starts from convex_contact()'s normal, takes the feature of
    // each core that faces the other (a point, an edge, or a polygon: a box face, a cap, a hull
    // face), clips one feature against the other on the contact plane, and keeps the clipped points
    // that are within the margin of touching, reduced to four that keep the deepest and span the
    // largest area; the cap manifold adds those that carry the weight. Round features (spheres,
    // ellipsoids, a tilted cylinder's rim) give one point, the contact's.
    //
    // The reference feature, the one clipped against, is the polygon whose normal is closest to
    // the contact normal, A's unless B's is clearly closer, so equal faces don't swap between
    // frames. Caps, discs and ellipses are polygons of 8 vertices, the first at the deepest point.
    // The features are those of the shapes the margin makes (contact.h), so on a box with a
    // radius below the margin the points sit the margin in from the corners.
    //
    // Face against face (the other feature a polygon within about 11.5 degrees of the normal),
    // the clipped polygon is also cut where it leaves the margin, so a face tilted on a larger
    // one keeps the part of it within the margin, not only the corners there. Edges and steeper
    // faces keep only their points within the margin.

    // The most points a manifold holds: the room in manifold_res and manifold_history. The face
    // manifold gives up to 4. The cap manifold gives up to cap_manifold_options::point_limit: 4,
    // and up to 3 more that carry the weight. 4 makes both structs smaller and turns those off.
    constexpr uint32 manifold_point_room = 7;
    static_assert( manifold_point_room >= 4, "a manifold holds at least 4 points" );

    // One point: point_a - point_b == normal * distance, except where two edges lie side by side
    // (capsules, a cylinder on its side against an edge), where the points are the edges'
    // closest and may also differ across the normal, by at most the margin.
    struct manifold_point {
      vec3 point_a;  // on A's surface
      vec3 point_b;  // on B's surface
      fp64 distance; // along the normal; minus the depth where they overlap
    };

    struct manifold_res {
      contact_res    contact; // the contact it grew from
      vec3           normal;  // from B towards A: contact.normal, or the snapped face normal
      uint32         count;   // 0 when the shapes are apart, else 1 to manifold_point_room
      manifold_point points[manifold_point_room]; // the first count; the rest are not set
      // A's position and rotation in B's space when the points were found: now, or, when the
      // pose shortcut reused last frame's points, then. For manifold_history_of().
      vec3 found_offset;
      quat found_turn;
      // How many frames in a row the pose shortcut has reused these points: 0 when they were
      // found now.
      uint32 still_frames;
      // The depth each shape's split face may grow to next frame (A's, then B's), and whether
      // either went up: a face cut short by its depth asks for one level more each frame, up to
      // manifold_options::refine_depth_most. For manifold_history_of().
      uint8 refine_depth[2] = { 0, 0 };
      bool  refine_rising   = false;
    };

    // Last frame's points, each in its own shape's space, with the normal in B's space and the
    // pose they were found at: made by manifold_history_of() from last frame's result and the
    // shapes as they were then. A point fixed on A stays put in A's space while it slides over
    // B, and the other way round. The cap manifold's reduction is seeded from the points, and
    // both manifolds' pose shortcut reuses them.
    struct manifold_history {
      uint32 count = 0;
      vec3   point_a[manifold_point_room]; // in A's own space
      vec3   point_b[manifold_point_room]; // in B's
      vec3   normal_b;                     // in B's space
      vec3   found_offset;
      quat   found_turn;
      uint32 still_frames = 0; // frames in a row the points were reused
      // The depth each split face may grow to (A's, then B's), and whether last frame raised
      // it: then the pose shortcut doesn't hold, so the deeper face is found.
      uint8 refine_depth[2] = { 0, 0 };
      bool  refine_rising   = false;
      // Which of A's and B's parts it is between, in whose spaces the points are then.
      uint16 part_a = 0, part_b = 0;
    };

    // The shapes are those the manifold was asked of, whole when they are combined.
    manifold_history manifold_history_of( const manifold_res &m, const shape &a, const shape &b );

    // One for each of a list, in the same order: what manifold() takes next frame. The arena's last
    // block.
    col::slice<manifold_history> manifold_histories_of(
      col::slice<const manifold_res> m, const shape &a, const shape &b, mem::arena_ref arena
    );

    // How the reduction to four points makes its second pick, the point furthest from the
    // deepest: by distance alone, or weighted by depth below zero distance as Jolt does (distance
    // squared times depth squared) or Box3D (distance squared plus 4 depth squared).
    enum manifold_far_pick { far_pick_distance, far_pick_jolt, far_pick_box3d };

    // The face manifold's options. Measured against each other in the manifold matrix; the ones
    // that don't pay will be removed.
    // What manifold() and cap_manifold() do with the manifolds of combined shapes' parts: one for
    // each normal along which the shapes touch, instead of one for each two parts that do. Lengths
    // are in margins.
    struct merge_options {
      bool enabled = true; // false: one for each two parts, seams and all
      // Those whose normals are within this angle (radians) of a first one's go together.
      fp64 same_normal = 0.0872664625997165; // 5 degrees
      // Where two parts of a shape meet, one can push from an edge that the other covers. Such a
      // manifold is left out, unless the edge is higher than seam_step, or its points are further
      // than seam_reach from the part that covers it.
      fp64 seam_step  = 0.5;
      fp64 seam_reach = 1.5;
      // How much of each shape's radius is there only for the shapes to be found from further away
      // (a length, not in margins): seams are judged on the surfaces below it.
      fp64 skin = 0;
      // When more than four points come together: last frame's are only displaced by points better
      // by more than 1 / pick_keep, as manifold_options'.
      fp64 pick_keep = 0.8;
    };

    struct manifold_options {
      // When the reference face's normal is within this angle (radians) of the contact normal,
      // the manifold uses the face normal, so a box resting on a face has an exact normal; 0
      // turns it off.
      fp64 snap_angle = 0;
      // A's face stays the reference unless B's is closer to the normal by more than this (as
      // the cosines' difference), so equal faces don't swap between frames. Face against face
      // within it (about 11.5 degrees) the clipped polygon is also cut at the margin.
      fp64 reference_hysteresis = 0.02;
      bool face_cut = true; // false: never cut at the margin, keep only points within it
      // The pose shortcut, with a history: while A has moved less than still_move times the
      // margin and turned less than still_angle (radians) in B's space since its points were
      // found, they are put back in world space, their depths measured along the old normal,
      // and no query runs; a point is dropped only when more than the margin plus that move
      // apart. still_move 0 turns it off. After still_limit reused frames in a row (0: no
      // limit) the next one is found anew; a caller can also look at the history's still_frames.
      fp64   still_move  = 0.02;
      fp64   still_angle = 0.0017453292519943296; // 0.1 degrees
      uint32 still_limit = 0;
      // With a history, when the pose shortcut doesn't hold: the contact query is GJK started
      // from last frame's normal (gjk_epa_contact()) instead of convex_contact()'s MPR from the
      // shapes' centres. The old normal then also replaces the direction argument.
      bool warm_query = true;
      // The reduction's second pick.
      manifold_far_pick far_pick = far_pick_distance;
      // Clip the incident face to the reference face by Bepu's interval clipping (each incident
      // edge against all the reference's side planes at once) instead of plane by plane
      // (Sutherland-Hodgman). Face against face only, the incident face within about 84 degrees
      // of the contact plane.
      bool interval_clip = false;
      // Box3D's early stop: the side-plane clips end once the incident polygon has fewer than 3
      // corners (when it started with 3 or more).
      bool clip_stop = false;
      // Above 0: Box3D's pecking order with a history. Each pick of the reduction favours the
      // points nearest last frame's points (within warm_reach of the margin), which a new point
      // displaces only when better by more than 1 / pick_keep. On by default: it halves the
      // points' jumps on round shapes rocking on their flat side. 0 turns it off.
      fp64 pick_keep  = 0.95;
      fp64 warm_reach = 0.5;
      // A lean hull's split face (helpers::hull_split_form) is found as its first piece, the
      // quad of corners spread round it, which an object resting on the face off the quad
      // would miss. The manifold grows the face into the pieces across its edges where the other
      // feature reaches past them, one level per frame of depth, kept in the history: while the
      // face is cut short by its depth, the next frame may go one level deeper, up to
      // refine_depth_most; once nothing reaches past it the depth stays. Without a history the
      // depth is 0, the quad. refine_corners_most bounds the grown face's corners; reaching it
      // counts as done.
      uint32 refine_depth_most   = 6;
      uint32 refine_corners_most = 32;
      // For manifold() of combined shapes.
      merge_options merged;
    };

    // The manifold of two convex shapes, which touch in one place. A combined one is reported
    // through STYX_MEM_FAIL, then abort; manifold() below takes any.
    //
    // margin, direction and motion as convex_contact(), so the contact in the result tells how far
    // apart shapes without points are; history from last frame, or none, for the pose shortcut.
    // Points that are more than the margin apart are dropped. Memory: scratch as convex_contact(),
    // plus a few hundred bytes for the features (a hull's face 4 bytes per hull vertex more), all
    // given back before returning.
    manifold_res convex_manifold(
      const shape &a, const shape &b, mem::arena_ref scratch, fp64 margin = 0.01,
      const vec3 &direction = vec3( 0, 0, 0 ), const manifold_history &history = manifold_history(),
      const manifold_options &options = manifold_options(), const contact_motion *motion = nullptr
    );

    // The manifold of a contact that a query has found, without another query. The status has to
    // be other than separated.
    manifold_res manifold_at(
      const shape &a, const shape &b, mem::arena_ref scratch, const contact_res &found,
      fp64 margin = 0.01, const manifold_options &options = manifold_options()
    );

    // ---- The cap manifold ----
    //
    // The same result type from the shapes' caps instead of one feature each: a core's cap is its
    // part within a slab under its support plane, as deep as the margin less the cores' distance.
    // The two caps' outlines are intersected on the contact plane, the region is cut where the
    // gap between the caps' surfaces exceeds the margin, and the candidates (the region's
    // corners, the caps' points in it and the crossings of their edges) are reduced to four. No
    // face is picked and no shape is the reference, so a contact over several faces of a hull
    // (a curved hull lying flat, a noisy box side) keeps all of it. Round cores (a point, an
    // ellipsoid) have no cap; with one, the result is convex_manifold()'s.

    // Which candidates the cap manifold reduces.
    enum cap_candidates {
      cap_candidates_region,   // the region's corners, the caps' points in it, edge crossings
      cap_candidates_points,   // the caps' points and crossings, the corners only when none
      cap_candidates_vertices, // as points, without the points where edges leave the slab
      cap_candidates_deep      // as region, then again deep_share of the way to the margin
    };

    // Sums over calls, for measuring: the caps' points, planes and edges, their outlines'
    // corners, the region's corners after the outlines and after the pair clips, the planes the
    // clips kept, the candidates and the points, the calls whose outlines came from the caps'
    // rings, and how often last frame's points were tried and kept.
    struct cap_manifold_counts {
      fp64   points_a = 0, points_b = 0, planes_a = 0, planes_b = 0, edges_a = 0, edges_b = 0;
      fp64   outline_a = 0, outline_b = 0, region_outlines = 0, region_clips = 0, planes_kept = 0;
      fp64   candidates = 0, points = 0, ring_outlines = 0;
      uint64 warm_tried = 0, warm_used = 0;
    };

    // The cap manifold's options. Measured against each other in the manifold matrix; the ones
    // that don't pay will be removed.
    struct cap_manifold_options {
      // Clip only by the plane pairs that can cut the region, found first.
      bool prune_planes = true;
      // Take a cap's outline from its points round the slab's floor where they are in order,
      // instead of a 2D hull of all its points.
      bool ring_outlines = true;
      // Intersect the two outlines by Bepu's interval clipping (each edge of one against all of
      // the other's edge lines at once) instead of clipping one by each of the other's edges in
      // turn (Sutherland-Hodgman).
      bool           interval_outlines = false;
      cap_candidates candidates        = cap_candidates_region;
      // cap_candidates_deep's level: the candidates and the region are cut this share of the way
      // from the deepest candidate to the margin.
      fp64 deep_share = 0.25;
      // The points that touch, or would after a tilt of touch_tilt (radians: their gap over the
      // points' extent), go first: the four are chosen among them, and a fourth from the rest when
      // they are three. Only where they span at least touch_area of what all the points do. 0
      // turns it off.
      fp64 touch_tilt = 0.003;
      fp64 touch_area = 0.01;
      // The most points to give, 4 to manifold_point_room. The first 4 are chosen to span much;
      // past them come points that carry: of the three a shape pressed straight down would rest
      // on, the ones the 4 need to hold it as high, the deepest first. Without them a shape with an
      // uneven face rocks between corners and creeps (explorations/solver). More points cost the
      // solver more. 4 turns it off.
      uint32 point_limit = manifold_point_room;
      // They are added when the 4 alone would let the shape sink further than all the points do
      // by more than this share of how far the points reach. Lower adds them more often; below 0
      // turns it off.
      fp64 carry_sink = 0.0001;
      // With a history: each old point seeds the reduction with the nearest candidate within
      // warm_reach times the margin of it, in either shape's space; the seeded choice is kept if
      // its area is at least warm_keep of the choice without it.
      fp64 warm_reach = 0.5;
      fp64 warm_keep  = 0.9;
      // The pose shortcut, as manifold_options'.
      fp64   still_move  = 0.02;
      fp64   still_angle = 0.0017453292519943296;
      uint32 still_limit = 0;
      // The warm contact query, as manifold_options'.
      bool warm_query = true;
      // The reduction's second pick, as manifold_options'. Jolt's by default (2026-12-21): by
      // distance alone it took points at the band's edge over a small face's own corners, and
      // round hulls rolled under a solver (explorations/solver); to be measured again.
      manifold_far_pick far_pick = far_pick_jolt;
      // Box3D's early stop: the region's clips end once it has fewer than 3 corners (when it
      // started with 3 or more).
      bool clip_stop = false;
      // Above 0: Box3D's pecking order instead of the warm choice's one check of the whole set.
      // Each pick of the reduction favours the candidates nearest last frame's points (within
      // warm_reach), which a new point displaces only when better by more than 1 / pick_keep.
      fp64 pick_keep = 0;
      // A hull gives the face along the normal instead of its cap, unless the face is rough: a
      // corner outside it lies nearer its plane than this share of the hull's mean width
      // (face_gap, shape.h) and within the manifold's reach. A face costs far less than the cap of
      // a hull of many corners; a rough one alone, one of several nearly in a plane, holds the hull
      // badly. A higher limit gives more caps: slower and safer. A hull without gaps, the pieces
      // of a split face and a face seen nearly edge on give the cap. A box gives its face where it
      // lies within about 11.5 degrees of the normal. 0 turns the choice off: always the cap.
      fp64 rough_limit = 0.005;
      // Where to add the counts; none when null.
      cap_manifold_counts *counts = nullptr;
      // For cap_manifold() of combined shapes.
      merge_options merged;
    };

    // margin, direction and motion as convex_contact(); history from last frame, or none. Memory:
    // scratch as convex_contact(), plus the caps: 1 to 3 KB per hull vertex, all given back before
    // returning.
    manifold_res convex_cap_manifold(
      const shape &a, const shape &b, mem::arena_ref scratch, fp64 margin = 0.01,
      const vec3 &direction = vec3( 0, 0, 0 ), const manifold_history &history = manifold_history(),
      const cap_manifold_options &options = cap_manifold_options(),
      const contact_motion       *motion  = nullptr
    );

    // As manifold_at().
    manifold_res cap_manifold_at(
      const shape &a, const shape &b, mem::arena_ref scratch, const contact_res &found,
      fp64 margin = 0.01, const cap_manifold_options &options = cap_manifold_options()
    );

    // ---- Shapes of any kind ----
    //
    // How two shapes touch: one manifold for each normal along which they do, with up to four
    // points chosen among those of all their parts. A table on a floor has one, with a point under
    // each leg; in a corner it has one for the floor and one for each wall. Nothing pushes from
    // where two parts of a shape meet (merge_options). Two convex shapes have one manifold or none:
    // convex_manifold()'s or convex_cap_manifold()'s.
    //
    // contact.part_a and contact.part_b name two of the parts that touch there, the first ones; the
    // points may be others'. The list is sorted by them. merge_options::enabled = false gives the
    // manifold of each two parts instead.
    //
    // `last` is what manifold_histories_of() made of last frame's list, or empty. While the shapes
    // hardly move to each other its points are used again, without looking at the parts. With a
    // motion, there are also parts that are apart but could come together, without points, but not
    // those between the points of a manifold.
    //
    // The list is the arena's last block, for the caller to give back, with the pairs of parts it
    // looked at before it: 8 bytes for each and up to 24 more. While it runs it takes
    // up to three times sizeof( manifold_res ) for each, 97 bytes for each part, and what the
    // query of convex shapes does.
    col::slice<manifold_res> manifold(
      const shape &a, const shape &b, mem::arena_ref arena, fp64 margin = 0.01,
      const vec3                        &direction = vec3( 0, 0, 0 ),
      col::slice<const manifold_history> last = col::slice<const manifold_history>{ nullptr, 0 },
      const manifold_options &options = manifold_options(), const contact_motion *motion = nullptr
    );
    col::slice<manifold_res> cap_manifold(
      const shape &a, const shape &b, mem::arena_ref arena, fp64 margin = 0.01,
      const vec3                        &direction = vec3( 0, 0, 0 ),
      col::slice<const manifold_history> last    = col::slice<const manifold_history>{ nullptr, 0 },
      const cap_manifold_options        &options = cap_manifold_options(),
      const contact_motion              *motion  = nullptr
    );
  } // namespace geometric
} // namespace styx

#include "manifold.inl"
