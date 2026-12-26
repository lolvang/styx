#pragma once

#include "world.h"

namespace styx {
  namespace physics {
    // Half a centimetre, for lengths in m: how far a contact point may move over a body in a step
    // and still be the same point, and the size of errors that don't matter.
    constexpr fp64 linear_slop = 0.005;

    // The manifold's margin, m: how far apart the points of one contact may be from its closest.
    constexpr fp64 contact_margin = 0.01;

    enum manifold_kind : uint32 {
      manifold_kind_face = 0, // geometric::manifold()
      manifold_kind_cap  = 1, // geometric::cap_manifold()
    };

    // How contacts are found, whichever solver reads them.
    struct contact_options {
      manifold_kind kind = manifold_kind_cap;
      // Shapes get contact points before they touch, so that the solver can stop a body at the
      // surface instead of inside it. A contact starts once the shapes are closer than this less
      // contact_margin, and then has points up to this far apart.
      fp64                            reach = 4 * linear_slop;
      geometric::manifold_options     face; // for manifold_kind_face
      geometric::cap_manifold_options cap;  // for manifold_kind_cap
    };

    // The pairs of bodies that may be within `reach` of each other, sorted by a, then b: those
    // whose bounding spheres are, and whose boxes along the world's axes are along each axis. Left
    // out are pairs of two static bodies, of one group other than 0, and with a joint between them.
    // Sleeping bodies are looked at as awake ones are.
    //
    // The broad phase, which this brings up to date, looks at each body, but searches only for
    // those that have moved some way since they were last searched for. A world without one gives
    // the same list, but compares the spheres of every pair, so the time grows with the square of
    // the number of bodies.
    //
    // The list lies in scratch, for the caller to give back: 8 bytes per pair. Without a broad
    // phase, or while it has no room for the pairs it keeps (broad_phase_options), other things lie
    // before it: up to 85 bytes per body and 300 more, or 28 for each pair that would be kept.
    col::slice<body_pair> find_pairs( world &w, fp64 reach, mem::arena_ref scratch );

    // Finds the contacts of the pairs, from where the bodies are now, into w.contacts; those that
    // were there become w.last_contacts, and the ones before them are gone.
    //
    // The pairs are find_pairs', with at least the options' reach, or a caller's own in the same
    // order. Each pair whose shapes are close enough gives one contact (contact_options). It says
    // which contact and which points of last_contacts it continues, and starts with their impulses.
    //
    // A point continues the old one whose places on both bodies are within a linear_slop of its
    // own, or else one body's (a point that slides). A lone point always continues a lone one (a
    // ball that rolls).
    //
    // Takes sizeof( contact_pair ) per contact from the world's contact arenas, which it uses by
    // turns. Scratch holds one pair's manifold at a time and is given back: 60 KB, or 90 KB with
    // hulls of 128 vertices.
    void find_contacts(
      world &w, col::slice<body_pair> pairs, const contact_options &o, mem::arena_ref scratch
    );
  } // namespace physics
} // namespace styx

#include "contacts.inl"
