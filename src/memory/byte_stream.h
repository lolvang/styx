#pragma once
#include <cstring>

#include "../types/types.h"
#include "set.h"

namespace styx {
  namespace mem {
    // Numbers packed one after another into bytes, without padding, or read back from them. One
    // function that passes a record's fields in turn does both, so the two can't drift apart:
    //
    //   void pass_ball( mem::byte_stream &s, ball &b ) {
    //     mem::pass( s, b.radius );
    //     mem::pass( s, b.colour );
    //   }
    //
    // The bytes are the machine's own, little-endian on all that styx supports.
    struct byte_stream {
      uint8       *to;   // where to write, or nullptr when reading
      const uint8 *from; // where to read, or nullptr when writing
      usize        size, at;
      bool         ended; // there was no room for something passed: that is 0 where it was read
    };

    inline byte_stream write_stream( uint8 *to, usize size ) {
      return byte_stream{ to, nullptr, size, 0, false };
    }
    inline byte_stream read_stream( const uint8 *from, usize size ) {
      return byte_stream{ nullptr, from, size, 0, false };
    }

    inline void pass_bytes( byte_stream &s, void *data, usize count ) {
      if( s.ended || s.size - s.at < count ) {
        s.ended = true;
        if( s.to == nullptr ) {
          mem::set( data, 0, count );
        }
        return;
      }
      if( s.to != nullptr ) {
        std::memcpy( s.to + s.at, data, count );
      } else {
        std::memcpy( data, s.from + s.at, count );
      }
      s.at += count;
    }

    inline void pass( byte_stream &s, uint8 &v ) { pass_bytes( s, &v, sizeof v ); }
    inline void pass( byte_stream &s, uint32 &v ) { pass_bytes( s, &v, sizeof v ); }
    inline void pass( byte_stream &s, uint64 &v ) { pass_bytes( s, &v, sizeof v ); }
    inline void pass( byte_stream &s, int64 &v ) { pass_bytes( s, &v, sizeof v ); }
    inline void pass( byte_stream &s, fp64 &v ) { pass_bytes( s, &v, sizeof v ); }

    // Rounded to a fp32 on the way.
    inline void pass_rounded( byte_stream &s, fp64 &v ) {
      fp32 f = s.to != nullptr ? fp32( v ) : 0;
      pass_bytes( s, &f, sizeof f );
      if( s.to == nullptr ) {
        v = f;
      }
    }

    // A flag as one byte.
    inline void pass_flag( byte_stream &s, bool &v ) {
      uint8 b = s.to != nullptr && v ? 1 : 0; // what is read into may be unset
      pass( s, b );
      if( s.to == nullptr ) {
        v = b != 0;
      }
    }
  } // namespace mem
} // namespace styx
