#pragma once
#include <charconv>
#include <cstring>
#include <system_error>

#include "helpers/str_helpers.inl"

namespace styx {
  namespace col {
    // str_slice and str

    inline str_slice::str_slice() : data( "" ), size( 0 ) {}
    inline str_slice::str_slice( const char *z ) : data( z ), size( std::strlen( z ) ) {}
    inline str_slice::str_slice( const char *p, std::size_t n ) : data( p ), size( n ) {}
    inline str_slice::str_slice( slice<const char> bytes )
    : data( bytes.count != 0 ? bytes.data : "" ), size( bytes.count ) {}
    inline char str_slice::operator[]( std::size_t i ) const {
      helpers::check_index( i, size, "str_slice" );
      return data[i];
    }

    inline str::str() : str_slice() {}
    inline str::str( const char *z ) : str_slice( z ) {}
    inline str::str( const char *p, std::size_t n ) : str_slice( p, n ) {
#if defined( STYX_MEM_CHECK )
      if( p[n] != 0 ) {
        mem::helpers::fail( "styx: str: the byte after the end is not zero" );
      }
#endif
    }

    inline const char       *begin( str_slice s ) { return s.data; }
    inline const char       *end( str_slice s ) { return s.data + s.size; }
    inline slice<const char> bytes( str_slice s ) { return slice<const char>{ s.data, s.size }; }

    // Pieces

    inline str_slice take( str_slice s, std::size_t n ) {
      return str_slice( s.data, n < s.size ? n : s.size );
    }
    inline str_slice drop( str_slice s, std::size_t n ) {
      const std::size_t k = n < s.size ? n : s.size;
      return str_slice( s.data + k, s.size - k );
    }
    inline str_slice take_last( str_slice s, std::size_t n ) {
      return drop( s, s.size - ( n < s.size ? n : s.size ) );
    }
    inline str_slice drop_last( str_slice s, std::size_t n ) {
      return take( s, s.size - ( n < s.size ? n : s.size ) );
    }
    inline str_slice sub( str_slice s, std::size_t start, std::size_t end ) {
      const std::size_t e = end < s.size ? end : s.size;
      const std::size_t b = start < e ? start : e;
      return str_slice( s.data + b, e - b );
    }
    inline str_slice trim_start( str_slice s ) {
      std::size_t i = 0;
      while( i < s.size && helpers::is_space( s.data[i] ) ) {
        ++i;
      }
      return str_slice( s.data + i, s.size - i );
    }
    inline str_slice trim_end( str_slice s ) {
      std::size_t n = s.size;
      while( n > 0 && helpers::is_space( s.data[n - 1] ) ) {
        --n;
      }
      return str_slice( s.data, n );
    }
    inline str_slice trim( str_slice s ) { return trim_end( trim_start( s ) ); }

    // Searching

    inline std::size_t find( str_slice s, char c ) {
      if( s.size == 0 ) {
        return 0;
      }
      const void *p = std::memchr( s.data, c, s.size );
      return p != nullptr ? std::size_t( static_cast<const char *>( p ) - s.data ) : s.size;
    }
    inline std::size_t find( str_slice s, str_slice what ) {
      if( what.size == 0 ) {
        return 0;
      }
      if( what.size > s.size ) {
        return s.size;
      }
      const std::size_t last = s.size - what.size; // the last start that fits
      std::size_t       i    = 0;
      while( i <= last ) {
        const void *p = std::memchr( s.data + i, what.data[0], last - i + 1 );
        if( p == nullptr ) {
          return s.size;
        }
        i = std::size_t( static_cast<const char *>( p ) - s.data );
        if( std::memcmp( s.data + i, what.data, what.size ) == 0 ) {
          return i;
        }
        ++i;
      }
      return s.size;
    }
    inline std::size_t find_last( str_slice s, char c ) {
      for( std::size_t i = s.size; i > 0; --i ) {
        if( s.data[i - 1] == c ) {
          return i - 1;
        }
      }
      return s.size;
    }
    inline bool contains( str_slice s, str_slice what ) {
      return what.size == 0 || find( s, what ) != s.size;
    }
    inline bool starts_with( str_slice s, str_slice prefix ) {
      return prefix.size <= s.size &&
             ( prefix.size == 0 || std::memcmp( s.data, prefix.data, prefix.size ) == 0 );
    }
    inline bool ends_with( str_slice s, str_slice suffix ) {
      return suffix.size <= s.size &&
             ( suffix.size == 0 ||
               std::memcmp( s.data + s.size - suffix.size, suffix.data, suffix.size ) == 0 );
    }

    inline cut_res cut( str_slice s, char sep ) {
      const std::size_t i = find( s, sep );
      if( i == s.size ) {
        return cut_res{ s, str_slice( s.data + s.size, 0 ), false };
      }
      return cut_res{ take( s, i ), drop( s, i + 1 ), true };
    }
    inline cut_res cut( str_slice s, str_slice sep ) {
      const std::size_t i = find( s, sep );
      if( i == s.size && sep.size != 0 ) {
        return cut_res{ s, str_slice( s.data + s.size, 0 ), false };
      }
      return cut_res{ take( s, i ), drop( s, i + sep.size ), true };
    }

    // Comparing and hashing

    inline int compare( str_slice a, str_slice b ) {
      const std::size_t n = a.size < b.size ? a.size : b.size;
      const int         c = n != 0 ? std::memcmp( a.data, b.data, n ) : 0;
      if( c != 0 ) {
        return c < 0 ? -1 : 1;
      }
      return a.size < b.size ? -1 : a.size > b.size ? 1 : 0;
    }
    // Texts up to 32 bytes, as map keys mostly are, are compared here a word at a time: a call to
    // memcmp cost the hash map about 3 ns per hit with clang and MSVC.
    STYX_FORCE_INLINE bool operator==( str_slice a, str_slice b ) {
      const std::size_t n = a.size;
      if( n != b.size ) {
        return false;
      }
      if( n > 32 ) {
        return std::memcmp( a.data, b.data, n ) == 0;
      }
      return helpers::same_short( a.data, b.data, n );
    }
    inline bool operator!=( str_slice a, str_slice b ) { return !( a == b ); }
    inline bool operator<( str_slice a, str_slice b ) { return compare( a, b ) < 0; }

    // The length seeds the state, each 8-byte word is mixed in with a folded 128-bit multiply,
    // and the last 1-8 bytes are read as two overlapping 4-byte loads or three single bytes
    // (which, given the length, tell every text apart), so nothing is read outside the text.
    // Forced inline: MSVC called it on every find, passing the text through memory.
    STYX_FORCE_INLINE uint64 hash( str_slice s ) {
      const uint64 k1 = 0x9e3779b97f4a7c15ull;
      const uint64 k2 = 0xd6e8feb86659fd93ull;
      const char  *p  = s.data;
      std::size_t  n  = s.size;
      uint64       h  = helpers::mul_fold( uint64( n ) ^ k1, k2 );
      while( n > 8 ) {
        uint64 w;
        mem::copy<8>( &w, p );
        h = helpers::mul_fold( w ^ k1, h ^ k2 );
        p += 8;
        n -= 8;
      }
      uint64 w = 0;
      if( n >= 4 ) {
        uint32 a;
        uint32 b;
        mem::copy<4>( &a, p );
        mem::copy<4>( &b, p + n - 4 );
        w = uint64( a ) | ( uint64( b ) << 32 );
      } else if( n > 0 ) {
        const unsigned char *q = reinterpret_cast<const unsigned char *>( p );
        w = ( uint64( q[0] ) << 16 ) | ( uint64( q[n >> 1] ) << 8 ) | uint64( q[n - 1] );
      }
      return helpers::mix( helpers::mul_fold( w ^ k1, h ^ k2 ) );
    }

    // Numbers

    inline parsed_int64 parse_int64( str_slice s ) {
      int64                        v = 0;
      const std::from_chars_result r = std::from_chars( s.data, s.data + s.size, v );
      if( r.ec != std::errc() ) {
        return parsed_int64{ 0, s, false };
      }
      return parsed_int64{ v, str_slice( r.ptr, std::size_t( s.data + s.size - r.ptr ) ), true };
    }
    inline parsed_uint64 parse_uint64( str_slice s ) {
      uint64                       v = 0;
      const std::from_chars_result r = std::from_chars( s.data, s.data + s.size, v );
      if( r.ec != std::errc() ) {
        return parsed_uint64{ 0, s, false };
      }
      return parsed_uint64{ v, str_slice( r.ptr, std::size_t( s.data + s.size - r.ptr ) ), true };
    }
    inline parsed_fp64 parse_fp64( str_slice s ) {
      fp64                         v = 0;
      const std::from_chars_result r = std::from_chars( s.data, s.data + s.size, v );
      if( r.ec != std::errc() ) {
        return parsed_fp64{ 0, s, false };
      }
      return parsed_fp64{ v, str_slice( r.ptr, std::size_t( s.data + s.size - r.ptr ) ), true };
    }

    // UTF-8

    inline code_point decode_utf8( str_slice s, std::size_t i ) {
      helpers::check_index( i, s.size, "decode_utf8" );
      const code_point     bad  = code_point{ 0xFFFD, 1, false };
      const unsigned char *p    = reinterpret_cast<const unsigned char *>( s.data ) + i;
      const std::size_t    left = s.size - i;
      const unsigned       c0   = p[0];
      if( c0 < 0x80 ) {
        return code_point{ char32_t( c0 ), 1, true };
      }
      std::size_t n;
      char32_t    cp;
      char32_t    min; // the smallest code point that needs n bytes: below it is overlong
      if( ( c0 & 0xE0 ) == 0xC0 ) {
        n   = 2;
        cp  = c0 & 0x1F;
        min = 0x80;
      } else if( ( c0 & 0xF0 ) == 0xE0 ) {
        n   = 3;
        cp  = c0 & 0x0F;
        min = 0x800;
      } else if( ( c0 & 0xF8 ) == 0xF0 ) {
        n   = 4;
        cp  = c0 & 0x07;
        min = 0x10000;
      } else {
        return bad; // a continuation byte, or 0xF8-0xFF
      }
      if( left < n ) {
        return bad;
      }
      for( std::size_t k = 1; k < n; ++k ) {
        if( ( p[k] & 0xC0 ) != 0x80 ) {
          return bad;
        }
        cp = ( cp << 6 ) | ( p[k] & 0x3F );
      }
      if( cp < min || cp > 0x10FFFF || ( cp >= 0xD800 && cp <= 0xDFFF ) ) {
        return bad;
      }
      return code_point{ cp, n, true };
    }

    inline utf8_bytes encode_utf8( char32_t c ) {
      if( c > 0x10FFFF || ( c >= 0xD800 && c <= 0xDFFF ) ) {
        c = 0xFFFD;
      }
      utf8_bytes b = { { 0, 0, 0, 0 }, 0 };
      if( c < 0x80 ) {
        b.bytes[0] = char( c );
        b.size     = 1;
      } else if( c < 0x800 ) {
        b.bytes[0] = char( 0xC0 | ( c >> 6 ) );
        b.bytes[1] = char( 0x80 | ( c & 0x3F ) );
        b.size     = 2;
      } else if( c < 0x10000 ) {
        b.bytes[0] = char( 0xE0 | ( c >> 12 ) );
        b.bytes[1] = char( 0x80 | ( ( c >> 6 ) & 0x3F ) );
        b.bytes[2] = char( 0x80 | ( c & 0x3F ) );
        b.size     = 3;
      } else {
        b.bytes[0] = char( 0xF0 | ( c >> 18 ) );
        b.bytes[1] = char( 0x80 | ( ( c >> 12 ) & 0x3F ) );
        b.bytes[2] = char( 0x80 | ( ( c >> 6 ) & 0x3F ) );
        b.bytes[3] = char( 0x80 | ( c & 0x3F ) );
        b.size     = 4;
      }
      return b;
    }

    inline bool valid_utf8( str_slice s ) {
      std::size_t i = 0;
      while( i < s.size ) {
        const code_point c = decode_utf8( s, i );
        if( !c.valid ) {
          return false;
        }
        i += c.size;
      }
      return true;
    }

    inline std::size_t count_code_points( str_slice s ) {
      std::size_t n = 0;
      for( std::size_t i = 0; i < s.size; i += decode_utf8( s, i ).size ) {
        ++n;
      }
      return n;
    }

    inline str copy( mem::arena_ref a, str_slice s ) {
      char *p = static_cast<char *>( a.push_bytes( s.size + 1, 1 ) );
      if( s.size != 0 ) {
        mem::copy( p, s.data, s.size );
      }
      p[s.size] = 0;
      return str( p, s.size );
    }
  } // namespace col
} // namespace styx
