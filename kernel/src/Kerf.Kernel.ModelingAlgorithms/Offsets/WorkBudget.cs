// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf.Offsets;

/// <summary>
/// The work one operation may spend on what it tries beyond OCCT's own way, or on a check that may never end, all its tries together
/// (decision 88307): counted in the steps at which the engine looks whether it was cancelled, each a job of a Boolean, a face classified, a
/// piece of a search. The count is the same on any machine, however busy, where a clock would refuse on one what another makes.
/// </summary>
/// <param name="most">How many such steps.</param>
internal sealed class WorkBudget(long most)
{
    /// <summary>The last guard, for a step that takes far longer than such steps do: far past what the count allows on an idle machine.</summary>
    internal static TimeSpan Guard { get; set; } = TimeSpan.FromSeconds(60);

    private readonly Steps _steps = new();
    private readonly System.Diagnostics.Stopwatch _spent = new();

    /// <summary>What ran out and stopped something, in words; null if nothing did.</summary>
    public string? RanOut { get; private set; }

    /// <summary>The steps taken, as a share of those allowed.</summary>
    public double Share => (double)_steps.Count / most;

    /// <summary>What <paramref name="make"/> gives, or what <paramref name="stopped"/> does where the work, or the time, ran out: told which, in words.</summary>
    /// <remarks>A cancel or a time limit of the caller's goes on up.</remarks>
    public T Within<T>(Func<T> make, Func<string, T> stopped)
    {
        long left = most - _steps.Count;
        TimeSpan time = Guard - _spent.Elapsed;
        if (left <= 0 || time <= TimeSpan.Zero)
        {
            return stopped(Why());
        }
        _spent.Start();
        try
        {
            using Cancellation.Scope guard = Cancellation.Within(time);
            // (a step a millisecond on its own clock)
            using Cancellation.Scope counted = Cancellation.WithinOn(TimeSpan.FromMilliseconds(left), _steps);
            return make();
        }
        catch (OperationCanceledException)
        {
            // (the caller's own)
            Cancellation.ThrowIfRequested();
            return stopped(Why());
        }
        finally
        {
            _spent.Stop();
        }
    }

    private string Why() => RanOut = _steps.Count >= most ? "it took more work than one operation may spend on it"
        : FormattableString.Invariant($"it took more than {Guard.TotalSeconds:0} seconds");

    // A clock that goes on by one each time it is read, as it is at every look
    private sealed class Steps : TimeProvider
    {
        private long _count;

        public long Count => Interlocked.Read(ref _count);

        public override long TimestampFrequency => 1000;

        public override long GetTimestamp() => Interlocked.Increment(ref _count);
    }
}
