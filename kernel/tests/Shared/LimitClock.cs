// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Diagnostics;

namespace Kerf.Tests.Shared;

/// <summary>
/// A clock for the tests of a time limit, so that they say when the limit passes rather than wait for it on a machine
/// whose speed they don't know: its time stands still for the first <c>still</c> readings, then has moved on a day. Its
/// timers never fire, as where every thread-pool thread is busy, so only an operation's own looks at the clock can see the
/// limit pass. It counts the readings.
/// </summary>
internal sealed class LimitClock(int still) : TimeProvider
{
    private int _readings;

    /// <summary>A clock whose limit has passed at the first reading after the operation starts.</summary>
    public static LimitClock PastAtFirstLook() => new(1);

    /// <summary>A clock whose time never moves: no limit passes on it.</summary>
    public static LimitClock Still() => new(int.MaxValue);

    /// <summary>How many times the clock has been read.</summary>
    public int Readings => Volatile.Read(ref _readings);

    public override long TimestampFrequency => TimeSpan.TicksPerSecond;

    public override long GetTimestamp()
    {
        LongestStretch();
        return Interlocked.Increment(ref _readings) <= still ? 0 : TimeSpan.TicksPerDay;
    }

    private readonly Lock _stretch = new();
    private long _last = Stopwatch.GetTimestamp();
    private TimeSpan _longest;

    /// <summary>The longest real time between two readings so far, and from the last until now.</summary>
    public TimeSpan LongestStretch()
    {
        lock (_stretch)
        {
            long now = Stopwatch.GetTimestamp();
            var since = Stopwatch.GetElapsedTime(_last, now);
            _last = now;
            return _longest = since > _longest ? since : _longest;
        }
    }

    public override ITimer CreateTimer(TimerCallback callback, object? state, TimeSpan dueTime, TimeSpan period) => new Unfired();

    private sealed class Unfired : ITimer
    {
        public bool Change(TimeSpan dueTime, TimeSpan period) => true;

        public void Dispose()
        {
        }

        public ValueTask DisposeAsync() => ValueTask.CompletedTask;
    }
}
