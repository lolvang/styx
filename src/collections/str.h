#pragma once
#include <cstddef>

#include "slice.h"

namespace styx {
  namespace col {
    // Text is UTF-8: every Unicode character is one to four bytes, so the text types hold bytes
    // (char) and sizes count bytes. Searching, cutting and comparing work byte by byte and stay
    // correct, since no character's bytes appear inside another's; walking characters is
    // decode_utf8's job. Case folding and normalisation are out of scope.

    // A view of `size` bytes of text at `data`: it owns nothing, and no zero byte after the end
    // is promised, since it may point into the middle of other text. data is never null.
    struct str_slice {
      const char *data;
      std::size_t size;

      str_slice();                                   // empty
      str_slice( const char *z );                    // a zero-terminated string, such as a literal
      str_slice( const char *p, std::size_t n );     // n bytes at p
      explicit str_slice( slice<const char> bytes ); // bytes taken to be text

      char operator[]( std::size_t i ) const; // the index is checked under STYX_MEM_CHECK
    };

    // Finished text: a str_slice whose byte data[size] is zero, so data can go straight to
    // printf, fopen and the OS. Functions that need the zero take a str; cutting a str gives a
    // str_slice, since the piece may not end at the zero. A string_builder or copy() makes one
    // in an arena; a literal is one too. It is never changed.
    struct str : str_slice {
      str();                               // ""
      str( const char *z );                // a zero-terminated string, such as a literal
      str( const char *p, std::size_t n ); // p[n] must be 0 (checked under STYX_MEM_CHECK)
    };

    const char       *begin( str_slice s );
    const char       *end( str_slice s );
    slice<const char> bytes( str_slice s );

    // Pieces. Positions past the end are clamped, so these never fail: take( s, 100 ) of a
    // 5-byte s is s.
    str_slice take( str_slice s, std::size_t n );                     // the first n bytes
    str_slice drop( str_slice s, std::size_t n );                     // all but the first n bytes
    str_slice take_last( str_slice s, std::size_t n );                // the last n bytes
    str_slice drop_last( str_slice s, std::size_t n );                // all but the last n bytes
    str_slice sub( str_slice s, std::size_t start, std::size_t end ); // bytes [start, end)
    str_slice trim( str_slice s );       // without leading and trailing ASCII white space
    str_slice trim_start( str_slice s ); // without leading ASCII white space
    str_slice trim_end( str_slice s );   // without trailing ASCII white space

    // Searching: the index of the first (or last) match, or s.size when there is none, so
    // take( s, find( s, ',' ) ) is everything before the first comma, or all of s.
    std::size_t find( str_slice s, char c );
    std::size_t find( str_slice s, str_slice what ); // an empty `what` is found at 0
    std::size_t find_last( str_slice s, char c );
    bool        contains( str_slice s, str_slice what );
    bool        starts_with( str_slice s, str_slice prefix );
    bool        ends_with( str_slice s, str_slice suffix );

    // s cut at the first separator: the text before it and after it, and whether there was
    // one. Without a separator, before is all of s and after is empty. Splitting a line into
    // fields is a loop of cuts.
    struct cut_res {
      str_slice before;
      str_slice after;
      bool      found;
    };
    cut_res cut( str_slice s, char sep );
    cut_res cut( str_slice s, str_slice sep );

    // Byte-wise comparison: negative, zero or positive as a sorts before, equal to or after b
    // (a prefix sorts first). For UTF-8 this is code point order.
    int  compare( str_slice a, str_slice b );
    bool operator==( str_slice a, str_slice b );
    bool operator!=( str_slice a, str_slice b );
    bool operator<( str_slice a, str_slice b );

    // A 64-bit hash of the bytes, for hash maps: 8 bytes at a time, each mixed in with a folded
    // 128-bit multiply, then splitmix64's finalizer. Not seeded, so not for keys an attacker
    // chooses.
    uint64 hash( str_slice s );

    // Numbers at the start of s, as std::from_chars reads them: no leading white space or '+',
    // and doubles in fixed or scientific form, or inf or nan. ok is false when s doesn't start
    // with a number or it doesn't fit the type; rest is the text after the number (all of s
    // when not ok).
    struct parsed_int64 {
      int64     value;
      str_slice rest;
      bool      ok;
    };
    struct parsed_uint64 {
      uint64    value;
      str_slice rest;
      bool      ok;
    };
    struct parsed_fp64 {
      fp64      value;
      str_slice rest;
      bool      ok;
    };
    parsed_int64  parse_int64( str_slice s );
    parsed_uint64 parse_uint64( str_slice s );
    parsed_fp64   parse_fp64( str_slice s );

    // UTF-8. decode_utf8 reads the character starting at byte i (i < s.size): its code point and
    // its size in bytes. Bytes that aren't valid UTF-8 (a stray continuation byte, a cut-off or
    // overlong sequence, a surrogate, a value above U+10FFFF) decode one byte at a time as
    // U+FFFD with valid false, so a walk always moves on:
    //   for( std::size_t i = 0; i < s.size; i += decode_utf8( s, i ).size ) { ... }
    // encode_utf8 gives a code point's bytes (U+FFFD for one that isn't a valid character).
    struct code_point {
      char32_t    value;
      std::size_t size;
      bool        valid;
    };
    struct utf8_bytes {
      char        bytes[4];
      std::size_t size;
    };
    code_point  decode_utf8( str_slice s, std::size_t i );
    utf8_bytes  encode_utf8( char32_t c );
    bool        valid_utf8( str_slice s );
    std::size_t count_code_points( str_slice s ); // an invalid byte counts as one

    // s copied into the arena with a zero byte after it.
    str copy( mem::arena_ref a, str_slice s );
  } // namespace col
} // namespace styx

#include "str.inl"
