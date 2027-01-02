#pragma once
#include <cstddef>

#include "str.h"

namespace styx {
  namespace col {
    // Builds text in an arena by appending pieces, then finishes it as a str:
    //
    //   col::string_builder b( arena );
    //   b.append( "kernel " );
    //   b.append_int( k );
    //   const col::str name = b.finish();
    //
    // Its buffer grows by doubling: in place while it is the arena's last push, otherwise by a
    // new push with the text copied over, leaving the old buffer until the arena's reset.
    // finish() adds the zero byte, gives the unused bytes back when the buffer is still last,
    // and leaves the builder empty for the next text. Anything else pushed to the arena while
    // building makes the next growth copy; it is still correct.
    //
    // The builder holds an arena_ref, so it must not outlive a move of its arena. Under
    // STYX_MEM_CHECK every append and finish checks that the arena hasn't been reset since the
    // buffer was taken. It can be moved, which leaves the source empty, but not copied: two
    // builders would append into one buffer.
    class string_builder {
      public:
      explicit string_builder( mem::arena_ref a );
      string_builder( const string_builder & )            = delete;
      string_builder &operator=( const string_builder & ) = delete;
      string_builder( string_builder &&other ) noexcept;
      string_builder &operator=( string_builder &&other ) noexcept; // drops what this held

      void append( str_slice s ); // also a str
      // A literal, or another char array holding a zero-terminated string. A literal's length
      // is known when compiling, so its copy is inline moves rather than a call.
      template <usize N> void append( const char ( &z )[N] );
      void                    append( char c );
      void append_code_point( char32_t c ); // as UTF-8; U+FFFD for one that isn't a character
      void append_int( int64 v );
      void append_uint( uint64 v );
      void append_fp64( fp64 v ); // the shortest text that reads back as v (std::to_chars)
      void append_fixed( fp64 v, int decimals ); // as printf's "%.*f" (std::to_chars)

      usize     size() const;     // bytes appended so far
      str_slice contents() const; // the text so far; valid until the next append
      str       finish();         // the finished text; the builder is then empty

      private:
      void  take( string_builder &other );
      char *room( usize n ); // where n more bytes go, with one more for the zero after
      void  grow( usize n ); // room's growth

      mem::arena_ref arena_;
      char          *data_; // null until the first append after construction or finish()
      usize          size_;
      usize          cap_;
      usize          resets_; // the arena's reset count when data_ was taken
    };
  } // namespace col
} // namespace styx

#include "string_builder.inl"
