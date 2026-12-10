#pragma once
#include <cmath>
#include <cstring>
#include <string>
#include <type_traits>
#include <utility>

#include "../memory/arena_test.h" // fail_message
#include "str_test.h"             // text

namespace styx {
  namespace string_builder_test {
    using namespace styx::col;
    using arena_test::fail_message;
    using str_test::text;

    TEST_CASE( "col_string_builder_append" ) {
      mem::growing_arena a( 4096, 4096, 1 << 20 );
      string_builder     b( a );
      CHECK( b.size() == 0 );
      CHECK( b.contents().size == 0 );
      b.append( "kernel " );
      b.append_int( -42 );
      b.append( ',' );
      b.append( str( " done" ) );
      b.append( str_slice() );
      CHECK( text( b.contents() ) == "kernel -42, done" );
      const str s = b.finish();
      CHECK( s == "kernel -42, done" );
      CHECK( s.data[s.size] == 0 );
      CHECK( a.pos() == s.size + 1 ); // finish gave the unused bytes back
      CHECK( b.size() == 0 );

      // The builder is reused for the next text, right after the first.
      b.append( "next" );
      const str t = b.finish();
      CHECK( t == "next" );
      CHECK( t.data == s.data + s.size + 1 );
      CHECK( s == "kernel -42, done" );

      CHECK( b.finish() == "" ); // nothing appended: no arena memory
      CHECK( a.pos() == s.size + t.size + 2 );
    }

    TEST_CASE( "col_string_builder_numbers" ) {
      mem::fixed_arena a( 1 << 16 );
      string_builder   b( a );
      const int64      ints[] = { 0, 7, -7, 10, 99, 100, -100, 123456789, INT64_MAX, INT64_MIN };
      for( int64 v : ints ) {
        b.append_int( v );
        CHECK( text( b.finish() ) == std::to_string( v ) );
      }
      b.append_uint( UINT64_MAX );
      CHECK( text( b.finish() ) == "18446744073709551615" );
      b.append_uint( 1000 );
      CHECK( text( b.finish() ) == "1000" );

      b.append_fp64( 0.1 );
      CHECK( text( b.finish() ) == "0.1" );
      b.append_fp64( -1.7976931348623157e308 );
      CHECK( text( b.finish() ) == "-1.7976931348623157e+308" );
      b.append_fp64( 1e300 );
      CHECK( parse_fp64( b.finish() ).value == 1e300 );
      b.append_fixed( 3.14159, 2 );
      CHECK( text( b.finish() ) == "3.14" );
      b.append_fixed( -0.0005, 3 );
      CHECK( text( b.finish() ) == "-0.001" );
      b.append_fixed( 2.5, 0 );
      CHECK( text( b.finish() ) == "2" );
      b.append_fixed( 1.0, -3 );
      CHECK( text( b.finish() ) == "1" );
      b.append_fixed( 1e300, 1 ); // too long for the first try
      const str big = b.finish();
      CHECK( big.size == 303 );
      CHECK( ends_with( big, ".0" ) );
      CHECK( parse_fp64( big ).value == 1e300 );
    }

    TEST_CASE( "col_string_builder_code_points" ) {
      mem::fixed_arena a( 4096 );
      string_builder   b( a );
      b.append_code_point( U'a' );
      b.append_code_point( 0xE9 );
      b.append_code_point( 0x20AC );
      b.append_code_point( 0x1F600 );
      b.append_code_point( 0xD800 ); // not a character: U+FFFD
      const str s = b.finish();
      CHECK( s == "a\xC3\xA9\xE2\x82\xAC\xF0\x9F\x98\x80\xEF\xBF\xBD" );
      CHECK( valid_utf8( s ) );
      CHECK( count_code_points( s ) == 5 );
    }

    // Growing stays in place while the buffer is the arena's last push, and copies once
    // something else was pushed; the text is right either way.
    TEST_CASE( "col_string_builder_growth" ) {
      mem::growing_arena a( 4096, 4096, 1 << 22 );
      mem::arena_ref     r = a;
      string_builder     b( a );
      std::string        expect;
      b.append( 'x' );
      expect += 'x';
      const char *first = b.contents().data;
      for( int i = 0; i < 20000; ++i ) {
        b.append( "abc" );
        expect += "abc";
      }
      CHECK( b.contents().data == first ); // grew in place all the way
      CHECK( text( b.contents() ) == expect );
      r.push_bytes( 1, 1 ); // something else on top
      for( int i = 0; i < 30000; ++i ) {
        b.append( "de" );
        expect += "de";
      }
      CHECK( b.contents().data != first ); // copied once, then in place again
      const str s = b.finish();
      CHECK( text( s ) == expect );
      CHECK( s.data[s.size] == 0 );
    }

    // Appending the builder's own text to itself works: the old buffer stays valid.
    TEST_CASE( "col_string_builder_append_self" ) {
      mem::fixed_arena a( 1 << 16 );
      mem::arena_ref   r = a;
      string_builder   b( a );
      b.append( "0123456789" );
      for( int i = 0; i < 6; ++i ) {
        r.push_bytes( 1, 1 ); // force a copy on the next growth
        b.append( b.contents() );
      }
      const str s = b.finish();
      CHECK( s.size == 640 );
      CHECK( text( take( s, 20 ) ) == "01234567890123456789" );
      CHECK( text( take_last( s, 10 ) ) == "0123456789" );
    }

    // A function can start a text and hand the builder back to go on with.
    inline string_builder started( mem::arena_ref a, const char *head ) {
      string_builder b( a );
      b.append( head );
      return b;
    }

    TEST_CASE( "col_string_builder_move" ) {
      CHECK( !std::is_copy_constructible<string_builder>::value );
      CHECK( std::is_nothrow_move_constructible<string_builder>::value );
      CHECK( std::is_nothrow_move_assignable<string_builder>::value );
      mem::fixed_arena a( 4096 );
      string_builder   b = started( a, "head" );
      b.append( ", tail" );
      string_builder c( std::move( b ) );
      CHECK( b.size() == 0 );
      CHECK( c.finish() == "head, tail" );
      b.append( "fresh" ); // the source starts a new text
      c = std::move( b );
      CHECK( c.finish() == "fresh" );
      CHECK( b.finish() == "" );
    }

    TEST_CASE( "col_string_builder_reset_check" ) {
      mem::fixed_arena a( 4096 );
      string_builder   b( a );
      b.append( "abc" );
      a.reset();
      CHECK(
        fail_message( [&]() { b.append( 'd' ); } ).find( "styx: string_builder: its arena was" ) ==
        0
      );
      CHECK(
        fail_message( [&]() { b.finish(); } ).find( "styx: string_builder: its arena was" ) == 0
      );

      // A builder that was finished may build again after a reset.
      string_builder c( a );
      c.append( "x" );
      (void)c.finish();
      a.reset();
      c.append( "y" );
      CHECK( c.finish() == "y" );
    }
  } // namespace string_builder_test
} // namespace styx
