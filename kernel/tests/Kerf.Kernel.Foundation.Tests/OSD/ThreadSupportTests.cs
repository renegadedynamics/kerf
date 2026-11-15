// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

// How OsdParallel finds threads and whether a thread may block (decisions 30301, 30302), each answer from a function
// the test gives. The browser runs themselves are in the decisions: they need a browser.

using Kerf.Engine.Foundation;

namespace Kerf.Kernel.Foundation.Tests;

public class ThreadSupportTests
{
    private static bool? Unasked() => throw new InvalidOperationException("the runtime feature was asked for");

    private static bool NotStarted() => throw new InvalidOperationException("a thread was started");

    [Fact]
    public void Outside_a_browser_and_WASI_there_are_threads_and_nothing_is_asked()
    {
        Assert.True(ThreadSupport.Decide(false, Unasked, NotStarted));
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void In_a_browser_the_runtime_feature_decides_and_no_thread_is_started(bool theIsSupported)
    {
        Assert.Equal(theIsSupported, ThreadSupport.Decide(true, () => theIsSupported, NotStarted));
    }

    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void In_a_browser_without_the_runtime_feature_a_thread_start_decides(bool theStarts)
    {
        int aStarts = 0;
        Assert.Equal(theStarts, ThreadSupport.Decide(true, () => null, () => { ++aStarts; return theStarts; }));
        Assert.Equal(1, aStarts);
    }

    [Fact]
    public void A_start_that_is_not_supported_means_no_threads_and_other_failures_are_not_hidden()
    {
        Assert.True(ThreadSupport.Succeeds(() => { }));
        Assert.False(ThreadSupport.Succeeds(() => throw new PlatformNotSupportedException()));
        Assert.Throws<OutOfMemoryException>(() => ThreadSupport.Succeeds(() => throw new OutOfMemoryException()));
    }

    [Fact]
    public void On_this_runtime_the_answers_are_the_desktops()
    {
        // .NET 10 has no RuntimeFeature.IsMultithreadingSupported; a later runtime running the tests says true
        bool? aFeature = ThreadSupport.ReadIsMultithreadingSupported();
        Assert.True(aFeature is null or true, $"IsMultithreadingSupported is {aFeature}");
        if (Environment.Version.Major == 10)
        {
            Assert.Null(aFeature);
        }

        Assert.True(ThreadSupport.ThreadStarts());
        Assert.True(ThreadSupport.CurrentThreadMayBlock());
        Assert.True(OsdParallel.HasThreads);
    }

    [Fact]
    public void A_thread_that_may_not_block_runs_loops_serially_and_is_asked_only_where_waits_may_be_forbidden()
    {
        int anAsked = 0;
        bool mayBlock() { ++anAsked; return false; }
        bool mayNotBeAsked() => throw new InvalidOperationException("the thread was asked");

        // a desktop: threads, waits never forbidden, so the thread isn't asked
        Assert.False(ThreadSupport.IsSerial(true, false, false, mayNotBeAsked));
        // no threads, or a test's scope: serial, and the thread isn't asked
        Assert.True(ThreadSupport.IsSerial(false, false, true, mayNotBeAsked));
        Assert.True(ThreadSupport.IsSerial(true, true, true, mayNotBeAsked));
        // a browser with threads: serial on a thread that may not block, parallel on one that may
        Assert.True(ThreadSupport.IsSerial(true, false, true, mayBlock));
        Assert.Equal(1, anAsked);
        Assert.False(ThreadSupport.IsSerial(true, false, true, () => true));
    }

    [Fact]
    public void A_thread_the_runtime_marks_may_not_block_and_an_unmarked_one_may_and_the_wait_of_no_time_answers_only_without_marks()
    {
        bool notAsked() => throw new InvalidOperationException("the wait of no time was tried");

        Assert.False(ThreadSupport.MayBlock(true, notAsked));
        Assert.True(ThreadSupport.MayBlock(false, notAsked));
        Assert.True(ThreadSupport.MayBlock(null, () => true));
        Assert.False(ThreadSupport.MayBlock(null, () => false));
    }

    [Theory]
    [InlineData(24, 0, false, 24)]   // a desktop: a thread for each processor, no cap
    [InlineData(64, 0, false, 64)]
    [InlineData(24, 8, false, 8)]    // a test's scope on a desktop
    [InlineData(24, 0, true, 4)]     // a browser with threads: at most four
    [InlineData(2, 0, true, 2)]
    [InlineData(24, 8, true, 4)]
    [InlineData(24, 1, true, 1)]
    public void A_loop_in_a_browser_with_threads_runs_on_at_most_four_threads_and_a_desktops_degree_is_unchanged(
        int theProcessors, int theScopeDegree, bool theIsBrowserWithThreads, int theExpected)
    {
        Assert.Equal(4, ThreadSupport.BrowserMaxDegree);
        Assert.Equal(theExpected, ThreadSupport.LoopDegree(theScopeDegree, theProcessors, theIsBrowserWithThreads));
    }

    [Fact]
    public void The_probe_does_not_wait_and_leaves_the_thread_able_to_lock_again()
    {
        System.Diagnostics.Stopwatch aWatch = System.Diagnostics.Stopwatch.StartNew();
        for (int i = 0; i < 1000; ++i)
        {
            Assert.True(ThreadSupport.CurrentThreadMayBlock());
        }
        // a thousand waits of no time: far under a second even on a loaded machine
        Assert.True(aWatch.ElapsedMilliseconds < 1000, $"{aWatch.ElapsedMilliseconds} ms");

        // other threads probe their own locks at once
        Parallel.For(0, 64, _ => Assert.True(ThreadSupport.CurrentThreadMayBlock()));
    }
}
