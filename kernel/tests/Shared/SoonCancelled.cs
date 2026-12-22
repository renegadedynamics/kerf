// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Diagnostics;

namespace Kerf.Tests.Shared;

/// <summary>
/// A token cancelled after a time by a thread of its own, for the tests that something long stops soon after a cancel.
/// <see cref="CancellationTokenSource.CancelAfter(TimeSpan)"/> needs a free thread-pool thread, which a busy machine may
/// not have for seconds: the work then ran past the time asked, or finished (kernel/docs/ci.md). <see cref="Since"/> is the
/// time from the cancel itself, so a bound on it is a bound on the stopping, however long the machine took to cancel.
/// </summary>
internal sealed class SoonCancelled : IDisposable
{
    private readonly CancellationTokenSource _source = new();
    private readonly ManualResetEventSlim _over = new();
    private readonly Thread _thread;
    private long _cancelled;

    public SoonCancelled(TimeSpan after)
    {
        _thread = new Thread(() =>
        {
            if (!_over.Wait(after))
            {
                Volatile.Write(ref _cancelled, Stopwatch.GetTimestamp());
                _source.Cancel();
            }
        }) { IsBackground = true, Priority = ThreadPriority.AboveNormal };
        _thread.Start();
    }

    public CancellationToken Token => _source.Token;

    /// <summary>How long ago the token was cancelled; zero if it hasn't been.</summary>
    public TimeSpan Since => Volatile.Read(ref _cancelled) is var at && at == 0 ? TimeSpan.Zero : Stopwatch.GetElapsedTime(at);

    public void Dispose()
    {
        _over.Set();
        _thread.Join();
        _over.Dispose();
        _source.Dispose();
    }
}
