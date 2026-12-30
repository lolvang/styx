#pragma once

#include "contacts.h"

namespace styx {
  namespace physics {
    // Ground is often made of several static bodies side by side, and a body that slides over it
    // must not catch where two of them meet. Contacts are found for two bodies at a time, so one
    // with the next piece may push back from an edge that the piece before it covers. The same goes
    // for the parts of one body, whether it moves or not.

    struct seam_options {
      bool enabled = true;
      // m: how much higher than the ground around it an edge may be and still be slid over. A
      // higher one stops a body as a step does. At 0 pieces must be level to about rounding.
      fp64 step = linear_slop;
      // m: how far from a piece a contact point may be and still be covered by it. Points lie up
      // to contact_margin / 2 in from an edge, so this less that is the widest gap slid over.
      fp64 reach = 3 * linear_slop;
    };

    // Takes out of w.contacts those between an awake body and a static one that another static body
    // it touches covers. A contact's point is covered when it lies on the other or close to it,
    // when the other is the nearest surface in the direction the contact pushes, and when the
    // static body it is with doesn't rise above the other there, as a wall on a floor does. The
    // contact goes when all of its points are covered, by one body or several. A body keeps at
    // least one contact of those that cover each other, with a normal between theirs.
    //
    // Of two bodies that both move, it takes out in the same way the contacts with a part of one
    // that another part of it covers.
    //
    // For between find_contacts and the solver, after wake_islands, whose islands stay valid.
    // Sleeping bodies are not looked at again: a contact that comes back while its body sleeps
    // goes the same way.
    //
    // Returns how many it took out. They are found again by the next search and start without
    // impulses there. Gives scratch back, 57 bytes per body slot and 20 per contact.
    uint32 drop_covered_contacts( world &w, const seam_options &o, mem::arena_ref scratch );
  } // namespace physics
} // namespace styx

#include "seams.inl"
