// memory_tracker's members (memory_tracker.h), after the helpers they read the arenas with.
#include "helpers/memory_tracker_helpers.inl"

namespace styx {
  namespace mem {
    inline memory_tracker::~memory_tracker() { helpers::tracker_list::clear( *this ); }

    inline memory_tracker::memory_tracker( memory_tracker &&other ) noexcept
    : head_( other.head_ ), last_( other.last_ ) {
      helpers::tracker_list::adopt( *this );
      other.head_ = nullptr;
      other.last_ = memory_report{};
    }

    inline memory_tracker &memory_tracker::operator=( memory_tracker &&other ) noexcept {
      if( this != &other ) {
        helpers::tracker_list::clear( *this ); // its own arenas become untracked
        head_ = other.head_;
        last_ = other.last_;
        helpers::tracker_list::adopt( *this );
        other.head_ = nullptr;
        other.last_ = memory_report{};
      }
      return *this;
    }

    inline const memory_report &memory_tracker::update() {
      memory_report r = last_;
      r.arenas        = 0;
      r.in_use        = 0;
      r.peaks         = 0;
      r.committed     = 0;
      r.reserved      = 0;
      for( const arena_state *s = head_; s != nullptr; s = s->link.next ) {
        const arena_stats a = helpers::read_stats( *s );
        ++r.arenas;
        r.in_use += a.in_use;
        r.peaks += a.peak;
        r.committed += a.committed;
        r.reserved += a.reserved;
      }
      helpers::raise( r.in_use_peak, r.in_use );
      helpers::raise( r.committed_peak, r.committed );
      helpers::raise( r.reserved_peak, r.reserved );
      last_ = r;
      return last_;
    }

    template <class F> void memory_tracker::for_each( F f ) const {
      for( const arena_state *s = head_; s != nullptr; s = s->link.next ) {
        f( helpers::read_stats( *s ) );
      }
    }
  } // namespace mem
} // namespace styx
