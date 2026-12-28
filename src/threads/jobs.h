#pragma once
#include "../collections/slice.h"
#include "pool.h"

namespace styx {
  namespace thr {
    // Jobs with types. A job is a function from an argument struct to a result:
    //
    //   cell_data load_cell( const load_args &a, thr::worker &me );
    //
    //   thr::job<cell_data> j = thr::start( me, load_cell, { "a.bin", 7 }, arena ); // goes on
    //   cell_data          &c = thr::wait( me, j );
    //
    //   thr::jobs<contact>  js = thr::start_all( me, find_contact, arguments, arena );
    //   col::slice<contact> cs = thr::wait( me, js ); // in the arguments' order
    //   col::slice<contact> cs = thr::run_all( me, find_contact, arguments, arena ); // both at
    //   once
    //
    // Whoever waits does what nobody has begun with of what it waits for, and nothing else, so it
    // never ends up in something long. A job may start jobs of its own and wait for them, with the
    // `me` it was given.
    //
    // Results lie in the arena given, with 24 bytes for each start or start_all, and the argument
    // of a single job if it is larger than 16 bytes. The arena must stay as it is until the job was
    // waited for. Arguments given as a slice aren't copied and must stay too. Every job started
    // must be waited for, by the thread that started it. Results and arguments need no destructors.
    //
    // For work that splits itself in two again and again, both() is cheaper than start and wait.
    //
    // Each thread has room for 64 single jobs of its own that no thread was free for when they were
    // started, and the pool for 32 calls of start_all and run_all. Each keeps its place until it
    // was waited for. Beyond that, start and start_all do the work themselves before they return.

    template <class R> struct job {
      helpers::work *w;
      R             *result; // there once the job was waited for
    };
    template <class R> struct jobs {
      helpers::work *w;
      R             *results;
      uint32         count;
    };
    template <> struct job<void> {
      helpers::work *w;
    };
    template <> struct jobs<void> {
      helpers::work *w;
      uint32         count;
    };

    // Asks for the memory that a job with these arguments will read, with fetch(). The pool calls
    // it for the jobs a few places ahead of the one a thread is at (pool_options::jobs_ahead). It
    // pays when many arguments point to memory spread out; arrays in order the CPU fetches ahead by
    // itself.
    template <class A> using fetch_fn = void ( * )( const A & );

    // What both() gives.
    template <class R> struct two {
      R a, b;
    };

    // T, where a call shouldn't guess it, so that { ... } works as an argument.
    template <class T> struct given {
      typedef T type;
    };

    // Starts fn( args, a thread ) and goes on.
    template <class R, class A>
    job<R> start(
      worker &me, R ( *fn )( const A &, worker & ), const typename given<A>::type &args,
      mem::arena_ref arena
    );

    // Starts a job for each of the arguments and goes on. `grain`: how many of them a thread takes
    // at a time; 0: an eighth of an even share.
    template <class R, class A>
    jobs<R> start_all(
      worker &me, R ( *fn )( const A &, worker & ), typename given<col::slice<const A>>::type args,
      mem::arena_ref arena, uint32 grain = 0, typename given<fetch_fn<A>>::type ahead = nullptr
    );

    // Waits until it is done, and gives the result.
    template <class R> R            &wait( worker &me, const job<R> &j );
    template <class R> col::slice<R> wait( worker &me, const jobs<R> &js );
    inline void                      wait( worker &me, const job<void> &j );
    inline void                      wait( worker &me, const jobs<void> &js );

    // Waits for jobs of any kinds. Their results are then at job::result and jobs::results.
    template <class... J> void wait_all( worker &me, const J &...js );

    // Whether wait would return at once. Without waiting: for a loop that looks now and then
    // whether something has been loaded.
    template <class J> bool is_done( worker &me, const J &j );

    // Calls fn with a and with b, and returns when both are done. For work that splits itself, such
    // as a sort or a walk down a tree, where fn calls both() again for its halves:
    //
    //   uint64 sum_of( const range &r, thr::worker &me ) {
    //     if( r.to - r.from < 100 ) { ... }
    //     const uint32           m = ( r.from + r.to ) / 2;
    //     const thr::two<uint64> s = thr::both( me, sum_of, { r.from, m }, { m, r.to } );
    //     return s.a + s.b;
    //   }
    //
    // Costs a few ns as long as no other thread is without work: b stays with this thread until one
    // asks, which is noticed at the next both() inside a. So a single long job that calls no both()
    // is better given with start(). Takes nothing from an arena.
    template <class R, class A>
    two<R> both(
      worker &me, R ( *fn )( const A &, worker & ), const typename given<A>::type &a,
      const typename given<A>::type &b
    );
    template <class A>
    void both(
      worker &me, void ( *fn )( const A &, worker & ), const typename given<A>::type &a,
      const typename given<A>::type &b
    );

    // Starts and waits. Takes only the results' room from the arena.
    template <class R, class A>
    col::slice<R> run_all(
      worker &me, R ( *fn )( const A &, worker & ), typename given<col::slice<const A>>::type args,
      mem::arena_ref arena, uint32 grain = 0, typename given<fetch_fn<A>>::type ahead = nullptr
    );
    template <class A>
    void run_all(
      worker                                   &me, void ( *fn )( const A &, worker & ),
      typename given<col::slice<const A>>::type args, uint32 grain = 0,
      typename given<fetch_fn<A>>::type ahead = nullptr
    );
  } // namespace thr
} // namespace styx

#include "helpers/jobs_helpers.inl"

#include "jobs.inl"
