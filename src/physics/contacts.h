#pragma once

#include "../threads/pool.h"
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
      fp64 reach = 4 * linear_slop;
      // Whether a step also finds the pairs that would first touch during it, which are further
      // apart than the reach at its start, and those of two moving bodies that would if one of them
      // were stopped. Without, a fast body is only found once it is inside another, or is through
      // it.
      bool                            look_ahead = true;
      geometric::manifold_options     face; // for manifold_kind_face
      geometric::cap_manifold_options cap;  // for manifold_kind_cap
    };

    // The pairs of bodies that may be within `reach` of each other, sorted by a, then b: those
    // whose bounding spheres are, and whose boxes along the world's axes are along each axis. Left
    // out are pairs of two static bodies, of one group other than 0, and with a joint between them.
    // And pairs of which neither body moves, as both sleep or one is static.
    //
    // With `ahead` above 0, s, also those that may come within the reach in that time, if they go
    // on as they move now or if one of them is stopped. A step looks as far ahead as it is long.
    //
    // The broad phase, which this brings up to date, looks at the bodies that move and those that
    // wake was called for, and searches only for those that have moved some way since they were
    // last searched for. A world without one gives
    // the same list, but compares the spheres of every pair, so the time grows with the square of
    // the number of bodies.
    //
    // The list lies in scratch, for the caller to give back: 8 bytes per pair. Without a broad
    // phase, or while it has no room for the pairs it keeps (broad_phase_options), other things lie
    // before it: up to 85 bytes per body and 300 more, or 28 for each pair that would be kept.
    //
    // With `threads`, the calling thread's worker in a pool (thr::pool::outside, or what a job was
    // given), the pool's threads share the work, but not in a world without a broad phase. The list
    // is the same. Scratch then holds up to 130 bytes more for each body that is searched for.
    col::slice<body_pair> find_pairs(
      world &w, fp64 reach, fp64 ahead, mem::arena_ref scratch, thr::worker *threads = nullptr
    );

    // Finds the contacts of the pairs, from where the bodies are now, into w.contacts; those that
    // were there become w.last_contacts, and the ones before them are gone.
    //
    // The pairs are find_pairs', with at least the options' reach, or a caller's own in the same
    // order. Each pair whose shapes are close enough gives one contact (contact_options), or where
    // a body has several parts one for each normal along which they are, sorted by a part of each
    // (geometric::merge_options, in the options' face and cap). It says which contact and which
    // points of last_contacts it continues, and starts with their impulses.
    //
    // With `ahead` above 0, s, which find_pairs should get too, a pair further apart than the reach
    // that would touch within that time, if it went on as it moves now, gives a contact too: the
    // normal and the points are those of the moment it first touches, and the points are then put
    // on both bodies where they are now. So the two of a point needn't lie across from each other,
    // and `distance` is how far apart they are along the normal. One that would overlap by no more
    // than contact_margin after that time is left for the next step to find.
    //
    // So does a pair of moving bodies less than 5 cm apart that would touch within that time if one
    // of them was stopped, such as two rows of a pile that fall together. Its normal and points are
    // from where the bodies are now, and it does nothing unless one is stopped. Without it the
    // upper would fall into the lower when that lands.
    //
    // A point continues the old one whose places on both bodies are within a linear_slop of its
    // own, or else one body's (a point that slides). A lone point always continues a lone one (a
    // ball that rolls).
    //
    // Pairs of which neither body moves give nothing. The contacts of a body that fell asleep are
    // set aside in w.resting, unless the other body is awake, and nothing looks at them again. When
    // one of the bodies was woken, or something fast touches its island, the search finds the whole
    // island's contacts where they are now, and they continue those that were set aside
    // (contact_key::from_resting). It wakes those bodies (sleep.h).
    //
    // Takes sizeof( contact_pair ) per pair or contact, whichever are more, from the world's
    // contact arenas, which it uses by turns, a quarter more when it needs more than before, and
    // sizeof( resting_contact ) per contact set aside from the third. Scratch is given back: 60 KB
    // for one pair's manifold at a time, or 90 KB with hulls of 128 vertices, 14 bytes per body,
    // and when an island wakes its pairs and all others once more, 8 bytes each. Of one pair at a
    // time also up to three manifolds and a contact for each two parts that may touch.
    //
    // The pairs needn't hold those of bodies that sleep: when an island wakes, the search finds its
    // pairs itself, as find_pairs would.
    //
    // With `threads`, the calling thread's worker in a pool (thr::pool::outside, or what a job was
    // given), the pool's threads share the work. The contacts are the same to the bit.
    // The manifolds of a pair are then made in one thread's own scratch, and `scratch` holds more:
    // 512 contacts, and as many as there are pairs or twice those the last search found, but no
    // more than for 2048 of its pairs.
    void find_contacts(
      world &w, col::slice<body_pair> pairs, const contact_options &o, fp64 ahead,
      mem::arena_ref scratch, thr::worker *threads = nullptr
    );
  } // namespace physics
} // namespace styx

#include "contacts.inl"
