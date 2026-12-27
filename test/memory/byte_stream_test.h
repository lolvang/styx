#pragma once

namespace styx {
  namespace byte_stream_test {
    struct record {
      uint8  a;
      uint32 b;
      uint64 c;
      fp64   d, rounded;
      bool   flag;
    };
    inline void pass_record( mem::byte_stream &s, record &r ) {
      mem::pass( s, r.a );
      mem::pass( s, r.b );
      mem::pass( s, r.c );
      mem::pass( s, r.d );
      mem::pass_rounded( s, r.rounded );
      mem::pass_flag( s, r.flag );
    }

    TEST_CASE( "mem_byte_stream" ) {
      const usize size = 1 + 4 + 8 + 8 + 4 + 1;
      uint8       bytes[size + 1];
      record      in{ 7, 0x01020304, 0x05060708090A0B0Cull, 0.1, 0.1, true };
      bytes[size] = 0xA5;
      // too little room: it says so and writes nothing beyond
      for( usize room = 0; room <= size; ++room ) {
        for( usize i = 0; i < size; ++i ) {
          bytes[i] = 0xA5;
        }
        mem::byte_stream s = mem::write_stream( bytes, room );
        pass_record( s, in );
        CHECK( s.ended == ( room < size ) );
        CHECK( s.at <= room );
        CHECK( ( room == size || bytes[room] == 0xA5 ) );
      }
      CHECK( bytes[size] == 0xA5 );
      for( usize room = 0; room <= size; ++room ) {
        mem::byte_stream s = mem::read_stream( bytes, room );
        record           out{ 9, 9, 9, 9, 9, false };
        pass_record( s, out );
        CHECK( s.ended == ( room < size ) );
        CHECK( out.a == ( room >= 1 ? 7 : 0 ) );
        CHECK( out.d == ( room >= 21 ? 0.1 : 0 ) );
        CHECK( out.rounded == ( room >= 25 ? fp64( 0.1f ) : 0 ) );
        CHECK( out.flag == ( room == size ) );
      }
    }
  } // namespace byte_stream_test
} // namespace styx
