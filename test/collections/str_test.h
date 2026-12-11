#pragma once
#include <algorithm>
#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

#include "../memory/arena_test.h" // fail_message

namespace styx {
  namespace str_test {
    using namespace styx::col;
    using arena_test::fail_message;

    inline std::string text( str_slice s ) { return std::string( s.data, s.size ); }

    // Flips the top bit of the byte at p.
    inline void flip_top( char *p ) { *p = char( static_cast<unsigned char>( *p ) ^ 0x80u ); }

    TEST_CASE( "col_slice" ) {
      int        values[4] = { 1, 2, 3, 4 };
      slice<int> s{ values, 4 };
      s[2] = 30;
      CHECK( values[2] == 30 );
      int sum = 0;
      for( int v : s ) {
        sum += v;
      }
      CHECK( sum == 37 );
      slice<const int> c{ values, 3 };
      CHECK( c[0] == 1 );
      CHECK( fail_message( [&]() { (void)c[3]; } ).find( "styx: slice: index 3" ) == 0 );
    }

    TEST_CASE( "col_str_slice_and_str" ) {
      str_slice e;
      CHECK( e.size == 0 );
      CHECK( e.data != nullptr );
      str_slice l = "hello";
      CHECK( l.size == 5 );
      CHECK( l[1] == 'e' );
      CHECK( fail_message( [&]() { (void)l[5]; } ).find( "styx: str_slice: index 5" ) == 0 );
      str z = "abc";
      CHECK( z.size == 3 );
      CHECK( z.data[3] == 0 );
      str_slice as_slice = z; // a str is a str_slice
      CHECK( as_slice == "abc" );
      const char buf[] = { 'a', 'b', 'c', 'd' };
      CHECK( str_slice( buf, 2 ) == "ab" );
      CHECK( fail_message( [&]() { str( buf, 2 ); } ).find( "styx: str:" ) == 0 );
      str empty;
      CHECK( empty.size == 0 );
      CHECK( empty.data[0] == 0 );
      const slice<const char> b = bytes( l );
      CHECK( b.count == 5 );
      CHECK( str_slice( b ) == l );
      CHECK( str_slice( slice<const char>{ nullptr, 0 } ).data != nullptr );
      std::string walked;
      for( char c : l ) {
        walked += c;
      }
      CHECK( walked == "hello" );
    }

    TEST_CASE( "col_str_pieces" ) {
      const str_slice s = "hello world";
      CHECK( text( take( s, 5 ) ) == "hello" );
      CHECK( text( take( s, 100 ) ) == "hello world" );
      CHECK( text( drop( s, 6 ) ) == "world" );
      CHECK( drop( s, 100 ).size == 0 );
      CHECK( text( take_last( s, 5 ) ) == "world" );
      CHECK( text( take_last( s, 100 ) ) == "hello world" );
      CHECK( text( drop_last( s, 6 ) ) == "hello" );
      CHECK( drop_last( s, 100 ).size == 0 );
      CHECK( text( sub( s, 3, 8 ) ) == "lo wo" );
      CHECK( text( sub( s, 6, 100 ) ) == "world" );
      CHECK( sub( s, 8, 3 ).size == 0 );
      CHECK( sub( s, 50, 60 ).size == 0 );
      CHECK( text( trim( " \t a b \r\n" ) ) == "a b" );
      CHECK( text( trim_start( "  a " ) ) == "a " );
      CHECK( text( trim_end( "  a " ) ) == "  a" );
      CHECK( trim( " \t " ).size == 0 );
      CHECK( trim( "" ).size == 0 );
    }

    TEST_CASE( "col_str_search" ) {
      const str_slice s = "a,b,,cab";
      CHECK( find( s, ',' ) == 1 );
      CHECK( find( s, 'x' ) == s.size );
      CHECK( find( "", 'x' ) == 0 );
      CHECK( find( s, "ab" ) == 6 );
      CHECK( find( s, ",," ) == 3 );
      CHECK( find( s, "abc" ) == s.size );
      CHECK( find( s, "" ) == 0 );
      CHECK( find( "ab", "abc" ) == 2 );
      CHECK( find( "aaab", "aab" ) == 1 );
      CHECK( find_last( s, ',' ) == 4 );
      CHECK( find_last( s, 'x' ) == s.size );
      CHECK( contains( s, "b,," ) );
      CHECK( !contains( s, "ba" ) );
      CHECK( contains( s, "" ) );
      CHECK( starts_with( s, "a,b" ) );
      CHECK( starts_with( s, "" ) );
      CHECK( !starts_with( "a", "ab" ) );
      CHECK( ends_with( s, "cab" ) );
      CHECK( !ends_with( s, "ca" ) );
      CHECK( !ends_with( "b", "ab" ) );
    }

    TEST_CASE( "col_str_cut" ) {
      cut_res c = cut( "key=value", '=' );
      CHECK( c.found );
      CHECK( text( c.before ) == "key" );
      CHECK( text( c.after ) == "value" );
      c = cut( "key", '=' );
      CHECK( !c.found );
      CHECK( text( c.before ) == "key" );
      CHECK( c.after.size == 0 );
      c = cut( "a::b::c", "::" );
      CHECK( text( c.before ) == "a" );
      CHECK( text( c.after ) == "b::c" );
      CHECK( !cut( "a:b", "::" ).found );

      // Splitting into fields keeps empty ones, including the last.
      str_slice                rest = "a,b,,c,";
      std::vector<std::string> fields;
      for( ;; ) {
        const cut_res f = cut( rest, ',' );
        fields.push_back( text( f.before ) );
        if( !f.found ) {
          break;
        }
        rest = f.after;
      }
      CHECK( fields == std::vector<std::string>{ "a", "b", "", "c", "" } );
    }

    TEST_CASE( "col_str_compare_and_hash" ) {
      CHECK( compare( "abc", "abd" ) < 0 );
      CHECK( compare( "abd", "abc" ) > 0 );
      CHECK( compare( "ab", "abc" ) < 0 );
      CHECK( compare( "abc", "abc" ) == 0 );
      CHECK( compare( "", "" ) == 0 );
      CHECK( compare( "\xC3\xA9", "z" ) > 0 ); // bytes compare unsigned: code point order
      CHECK( str_slice( "abc" ) == str( "abc" ) );
      CHECK( str_slice( "abc" ) != "ab" );
      CHECK( str_slice( "ab" ) < "abc" );

      // == compares texts up to 32 bytes itself and longer ones with memcmp: equal text at any
      // length from 0 to 40 and at other addresses is equal, and a change of any one byte, to any
      // bit, is not.
      {
        const char *t = "0123456789abcdefghijklmnopqrstuvwxyzABCDEF";
        char        u[64];
        std::memcpy( u + 5, t, 42 );
        int wrong = 0;
        for( std::size_t n = 0; n <= 40; ++n ) {
          wrong += !( str_slice( t, n ) == str_slice( u + 5, n ) );
          for( std::size_t i = 0; i < n; ++i ) {
            for( int bit = 0; bit < 8; ++bit ) {
              u[5 + i] = char( u[5 + i] ^ ( 1 << bit ) );
              wrong += str_slice( t, n ) == str_slice( u + 5, n );
              u[5 + i] = char( u[5 + i] ^ ( 1 << bit ) );
            }
          }
        }
        CHECK( wrong == 0 );
      }

      // Equal text hashes equally wherever it lies; every length from 0 to 40 hashes to a
      // different value, and so does every one-bit change and every pair of top-bit changes
      // (which a hash of plain 64-bit multiplies can cancel).
      const char *a = "0123456789abcdefghijklmnopqrstuvwxyzABCDEF";
      char        b[64];
      std::memcpy( b + 3, a, 42 );
      std::vector<uint64> seen;
      for( std::size_t n = 0; n <= 40; ++n ) {
        const uint64 h = hash( str_slice( a, n ) );
        CHECK( h == hash( str_slice( b + 3, n ) ) );
        seen.push_back( h );
      }
      for( std::size_t n = 1; n <= 40; ++n ) {
        for( std::size_t i = 0; i < n; ++i ) {
          b[3 + i] ^= 1;
          seen.push_back( hash( str_slice( b + 3, n ) ) );
          b[3 + i] ^= 1;
          flip_top( b + 3 + i );
          for( std::size_t j = i + 1; j < n; ++j ) {
            flip_top( b + 3 + j );
            seen.push_back( hash( str_slice( b + 3, n ) ) );
            flip_top( b + 3 + j );
          }
          flip_top( b + 3 + i );
        }
      }
      std::sort( seen.begin(), seen.end() );
      CHECK( std::adjacent_find( seen.begin(), seen.end() ) == seen.end() );
    }

    TEST_CASE( "col_str_parse" ) {
      const parsed_int64 i = parse_int64( "-123abc" );
      CHECK( i.ok );
      CHECK( i.value == -123 );
      CHECK( text( i.rest ) == "abc" );
      CHECK( !parse_int64( "abc" ).ok );
      CHECK( text( parse_int64( "abc" ).rest ) == "abc" );
      CHECK( !parse_int64( "" ).ok );
      CHECK( !parse_int64( " 1" ).ok );
      CHECK( !parse_int64( "99999999999999999999" ).ok );
      CHECK( parse_int64( "-9223372036854775808" ).value == INT64_MIN );
      const parsed_uint64 u = parse_uint64( "18446744073709551615" );
      CHECK( u.ok );
      CHECK( u.value == UINT64_MAX );
      CHECK( !parse_uint64( "-1" ).ok );
      const parsed_fp64 d = parse_fp64( "1.5e3 ns" );
      CHECK( d.ok );
      CHECK( d.value == 1500.0 );
      CHECK( text( d.rest ) == " ns" );
      CHECK( parse_fp64( "0.1" ).value == 0.1 );
      CHECK( parse_fp64( "-2" ).value == -2.0 );
      CHECK( parse_fp64( "inf" ).ok );
      CHECK( !parse_fp64( "x1" ).ok );
    }

    TEST_CASE( "col_utf8" ) {
      const str_slice   s        = "a\xC3\xA9\xE2\x82\xAC\xF0\x9F\x98\x80"; // a é € 😀
      const char32_t    cps[4]   = { U'a', 0xE9, 0x20AC, 0x1F600 };
      const std::size_t sizes[4] = { 1, 2, 3, 4 };
      std::size_t       i        = 0;
      for( int k = 0; k < 4; ++k ) {
        const code_point c = decode_utf8( s, i );
        CHECK( c.valid );
        CHECK( c.value == cps[k] );
        CHECK( c.size == sizes[k] );
        i += c.size;
      }
      CHECK( i == s.size );
      CHECK( valid_utf8( s ) );
      CHECK( count_code_points( s ) == 4 );
      CHECK( valid_utf8( "" ) );

      // Invalid: a stray continuation byte, a cut-off sequence, overlong forms, a surrogate,
      // above U+10FFFF, and bytes that never start a character. Each decodes as one U+FFFD byte.
      // clang-format off
      const char *bad[] = { "\x80", "\xE2\x82", "\xC0\xAF", "\xE0\x80\xAF", "\xF0\x80\x80\xAF",
                            "\xED\xA0\x80", "\xF4\x90\x80\x80", "\xF8\x88\x80\x80\x80", "\xFF" };
      // clang-format on
      for( const char *b : bad ) {
        const str_slice  t = b;
        const code_point c = decode_utf8( t, 0 );
        CHECK( !c.valid );
        CHECK( c.value == 0xFFFD );
        CHECK( c.size == 1 );
        CHECK( !valid_utf8( t ) );
        CHECK( count_code_points( t ) == t.size );
      }
      CHECK(
        count_code_points(
          "a\x80"
          "b"
        ) == 3
      );
      CHECK(
        fail_message( [&]() { decode_utf8( s, s.size ); } ).find( "styx: decode_utf8: index" ) == 0
      );

      // Every boundary encodes and decodes back; surrogates and values past U+10FFFF encode as
      // U+FFFD.
      // clang-format off
      const char32_t round[] = { 0,      0x7F,   0x80,   0x7FF,   0x800,
                                 0xD7FF, 0xE000, 0xFFFF, 0x10000, 0x10FFFF };
      // clang-format on
      for( char32_t c : round ) {
        const utf8_bytes b = encode_utf8( c );
        const code_point d = decode_utf8( str_slice( b.bytes, b.size ), 0 );
        CHECK( d.valid );
        CHECK( d.value == c );
        CHECK( d.size == b.size );
      }
      CHECK( encode_utf8( 0xD800 ).size == 3 );
      CHECK( decode_utf8( str_slice( encode_utf8( 0xD800 ).bytes, 3 ), 0 ).value == 0xFFFD );
      CHECK( decode_utf8( str_slice( encode_utf8( 0x110000 ).bytes, 3 ), 0 ).value == 0xFFFD );
    }

    TEST_CASE( "col_str_copy" ) {
      mem::fixed_arena a( 4096 );
      const char       buf[] = { 'x', 'y', 'z', '!' };
      const str        s     = copy( a, str_slice( buf, 3 ) );
      CHECK( s == "xyz" );
      CHECK( s.data[3] == 0 );
      CHECK( s.data != buf );
      CHECK( a.pos() == 4 );
      const str e = copy( a, "" );
      CHECK( e.size == 0 );
      CHECK( e.data[0] == 0 );
    }
  } // namespace str_test
} // namespace styx
