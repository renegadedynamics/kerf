// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Diagnostics;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Meshing;
using Kerf.Topology;

namespace Kerf.Kernel.Reliability.Tests;

/// <summary>
/// Time limits are the caller's (decisions 97501 and 97502): <see cref="Cancellation.Within"/> cancels after a time and says
/// so with <see cref="TimeLimitExceededException"/>, told apart from a user's cancel; Kerf has none of its own.
/// </summary>
public class TimeLimitTests
{
    private static Shape Box(double x = 0) => Solid.Box(2, 2, 2, new Frame3D(new Point3D(x, 0, 0), Direction3D.UnitZ)).Value.Shape;

    // A limit of a tick has passed before anything starts: under a millisecond, Within cancels its source as the scope
    // opens (not by the pool's timer, which a busy machine delays), so on any machine however busy
    private static readonly TimeSpan Tick = TimeSpan.FromTicks(1);

    private static CancellationToken Cancelled()
    {
        using var source = new CancellationTokenSource();
        CancellationToken token = source.Token;
        source.Cancel();
        return token;
    }

    [Fact]
    public void A_limit_reached_stops_an_operation_and_says_so()
    {
        Shape a = Box(), b = Box(1);
        using (Cancellation.Within(Tick))
        {
            // Exactly the limit's exception, a cancellation, naming the limit
            var fused = Assert.Throws<TimeLimitExceededException>(() => a.Fuse(b));
            Assert.IsAssignableFrom<OperationCanceledException>(fused);
            Assert.Equal(Tick, fused.Limit);
            Assert.Contains("Cancellation.Within", fused.Message, StringComparison.Ordinal);
            Assert.Throws<TimeLimitExceededException>(() => a.Fillet(a.AllEdges(), 0.1));
            Assert.Throws<TimeLimitExceededException>(() => a.Mesh());
            Assert.Throws<TimeLimitExceededException>(() => Cancellation.ThrowIfRequested());
            Assert.Throws<TimeLimitExceededException>(() => Cancellation.ThrowIfRequested(Cancellation.Current));
        }

        // Ended, it stops nothing
        Assert.True(Box().Fuse(Box(1)).IsSuccess);
        Assert.False(Cancellation.Current.CanBeCanceled);
    }

    [Fact]
    public void A_users_cancel_is_a_plain_cancellation_inside_a_limit_or_around_it()
    {
        Shape a = Box(), b = Box(1);
        using (Cancellation.Within(TimeSpan.FromMinutes(10)))
        using (Cancellation.Use(Cancelled()))
        {
            var thrown = Assert.ThrowsAny<OperationCanceledException>(() => a.Fuse(b));
            Assert.IsNotType<TimeLimitExceededException>(thrown);
        }

        // The user's token outside, joined by the limit's scope: cancelled by the user, not the limit
        using (Cancellation.Use(Cancelled()))
        using (Cancellation.Within(TimeSpan.FromMinutes(10)))
        {
            var thrown = Assert.ThrowsAny<OperationCanceledException>(() => a.Fuse(b));
            Assert.IsNotType<TimeLimitExceededException>(thrown);
        }

        // An operation's own token cancelled, no limit in force: plain
        var own = Assert.ThrowsAny<OperationCanceledException>(() => a.Fuse(b, cancellationToken: Cancelled()));
        Assert.IsNotType<TimeLimitExceededException>(own);
    }

    [Fact]
    public void A_limit_under_a_millisecond_has_passed_as_the_scope_opens()
    {
        // Review of lane TIM: CancelAfter(0) went by the pool's timer, so right after Within(a tick) the token was live in
        // 1,999 of 2,000 tries
        for (int i = 0; i < 2000; i++)
        {
            using (Cancellation.Within(Tick))
            {
                Assert.True(Cancellation.Current.IsCancellationRequested, $"try {i}");
            }
        }
        using (Cancellation.Within(TimeSpan.FromMilliseconds(0.999)))
        {
            Assert.True(Cancellation.Current.IsCancellationRequested);
        }
    }

    [Fact]
    public void An_operation_given_its_own_token_obeys_a_limit_and_its_own_cancel_is_plain()
    {
        Shape a = Box(), b = Box(1);
        using var live = new CancellationTokenSource();
        using (Cancellation.Within(Tick))
        {
            // The earliest limit stops the work, a token of its own or not
            Assert.Throws<TimeLimitExceededException>(() => a.Fuse(b, cancellationToken: live.Token));
            // The caller's own token cancelled, inside a limit reached too: the caller's cancel
            var own = Assert.ThrowsAny<OperationCanceledException>(() => a.Fuse(b, cancellationToken: Cancelled()));
            Assert.IsNotType<TimeLimitExceededException>(own);
            var checkedOwn = Assert.ThrowsAny<OperationCanceledException>(() => Cancellation.ThrowIfRequested(Cancelled()));
            Assert.IsNotType<TimeLimitExceededException>(checkedOwn);
        }
    }

    [Fact]
    public void A_limit_is_read_on_the_clock_not_only_by_its_timer()
    {
        // Past the limit, a check sees it whether or not the pool's timer has fired (a loaded run once returned success at
        // 1,876 ms under a limit of 1,000): the check reads the deadline and cancels the source itself
        using (Cancellation.Within(TimeSpan.FromMilliseconds(30)))
        {
            Thread.Sleep(60);
            Assert.Throws<TimeLimitExceededException>(() => Cancellation.ThrowIfRequested(CancellationToken.None));
            Assert.True(Cancellation.Current.IsCancellationRequested);
        }
    }

    [Fact]
    public void Limits_under_a_long_lived_token_keep_nothing_once_ended()
    {
        // Review of lane TIM: each scope's linked registration stayed on the outer token, about 253 B a scope
        using var app = new CancellationTokenSource();
        using (Cancellation.Use(app.Token))
        {
            for (int i = 0; i < 1000; i++)
            {
                using (Cancellation.Within(TimeSpan.FromMinutes(5)))
                {
                }
            }
            long before = GC.GetTotalMemory(true);
            for (int i = 0; i < 200_000; i++)
            {
                using (Cancellation.Within(TimeSpan.FromMinutes(5)))
                {
                }
            }
            long after = GC.GetTotalMemory(true);
            Assert.True(after - before < 4 << 20, $"{(after - before) / 1024.0 / 1024.0:F1} MB kept");
        }
    }

    [Fact]
    public void Nested_limits_name_the_one_reached()
    {
        Shape a = Box(), b = Box(1);
        using (Cancellation.Within(TimeSpan.FromMinutes(10)))
        using (Cancellation.Within(Tick))
        {
            Assert.Equal(Tick, Assert.Throws<TimeLimitExceededException>(() => a.Fuse(b)).Limit);
        }

        using (Cancellation.Within(Tick))
        using (Cancellation.Within(TimeSpan.FromMinutes(10)))
        {
            Assert.Equal(Tick, Assert.Throws<TimeLimitExceededException>(() => a.Fuse(b)).Limit);
        }
    }

    [Fact]
    public void A_limit_ended_early_never_fires()
    {
        CancellationToken inside;
        using (Cancellation.Within(TimeSpan.FromMilliseconds(30)))
        {
            inside = Cancellation.Current;
            Assert.True(inside.CanBeCanceled);
        }

        // Its timer was stopped as the scope ended
        Thread.Sleep(200);
        Assert.False(inside.IsCancellationRequested);
    }

    [Fact]
    public void No_limit_joins_the_token_in_force_only()
    {
        using (Cancellation.Within(Timeout.InfiniteTimeSpan))
        {
            Assert.True(Box().Fuse(Box(1)).IsSuccess);
        }

        using (Cancellation.Use(Cancelled()))
        using (Cancellation.Within(Timeout.InfiniteTimeSpan))
        {
            Assert.True(Cancellation.Current.IsCancellationRequested);
        }
    }

    public static TheoryData<TimeSpan> BadLimits => new()
    {
        TimeSpan.Zero,
        TimeSpan.FromMilliseconds(-2),
        TimeSpan.MinValue,
        TimeSpan.FromDays(50),
        TimeSpan.MaxValue,
    };

    [Theory]
    [MemberData(nameof(BadLimits))]
    public void A_limit_that_isnt_positive_or_a_timer_cant_hold_is_refused(TimeSpan limit)
    {
        var refused = Assert.ThrowsAny<ArgumentOutOfRangeException>(() => Cancellation.Within(limit));
        Assert.Contains("4294967294 ms", refused.Message, StringComparison.Ordinal);
        Assert.False(Cancellation.Current.CanBeCanceled);
    }

    [Fact]
    public void The_longest_limit_a_timer_holds_is_taken()
    {
        using (Cancellation.Within(TimeSpan.FromMilliseconds(4294967294)))
        {
            Assert.True(Box().Fuse(Box(1)).IsSuccess);
        }
    }

    // A plate with many holes: a fillet on every edge takes a good while, in many pieces
    private static Shape Plate(int n)
    {
        Shape block = Solid.Box(n * 4, n * 4, 4).Value.Shape;
        var holes = new List<Shape>();
        for (int i = 0; i < n; i++)
        {
            for (int j = 0; j < n; j++)
            {
                holes.Add(Solid.Cylinder(1, 8, new Frame3D(new Point3D(i * 4 + 2, j * 4 + 2, -2), Direction3D.UnitZ)).Value.Shape);
            }
        }

        return BooleanOperations.Cut([block], holes).Value.Shape;
    }

    [Fact]
    public void A_limit_reached_part_way_stops_the_work_soon_after()
    {
        // Seconds of fillets, stopped by a limit of a tenth of a second soon after it: the engine's checks deep in each step
        // read the token in force, so a host's "Stop" or limit is heard promptly (never hang Swarf). Generous, for a busy machine
        Shape plate = Plate(6);
        var clock = Stopwatch.StartNew();
        using (Cancellation.Within(TimeSpan.FromMilliseconds(100)))
        {
            Assert.Throws<TimeLimitExceededException>(() => plate.Fillet(plate.AllEdges(), 0.3));
        }

        clock.Stop();
        Assert.True(clock.Elapsed < TimeSpan.FromSeconds(10), $"{clock.Elapsed.TotalSeconds:F1} s");
    }
}
