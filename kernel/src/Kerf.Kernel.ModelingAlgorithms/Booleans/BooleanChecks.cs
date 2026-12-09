// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;

namespace Kerf.Booleans;

/// <summary>
/// One operation's checks of its Booleans' results (<see cref="BooleanVolumes.Check"/>), sharing the work they do for each
/// face: <c>using (BooleanChecks.Share()) { … }</c> round an operation that checks several Booleans of the same shapes, such
/// as one that makes a Boolean again when its check fails. Each check hands the next what it built for its faces (their
/// intersectors, polyhedra and boxes, their 2D classifiers), so a face asked again is not built again; when the scope ends it
/// is all dropped, and nothing outlives it: no result holds any of it.
/// </summary>
/// <remarks>
/// <para>
/// Every result is the same, to the bit, with or without the scope: a face's work is made from the face alone and what a point
/// leaves in it the next point sets afresh (decisions 47001 and 47002), and only work that can't have changed and had nothing
/// to report is handed on (decision 56201, placeholder). The checked Booleans (<see cref="BooleanOperations.Cut"/> and the
/// others, <see cref="BooleanOperations.RetryWithVolumeCheck"/>, <see cref="BooleanOperations.RetryWithSpheresTurned"/>)
/// open one of their own; a scope opened inside another is part of it, and ends with it.
/// </para>
/// <para>
/// A scope is the thread's that opens it: it is in force on that thread, for the checks made on it, from <see cref="Share"/>
/// until it is disposed, and checks on other threads (an operation's parallel loops and tasks) make their own work, as they
/// would outside it. It holds one check's work at most between checks. Dispose it on the thread that opened it; disposed on
/// another, it still drops everything at once, and the thread that opened it is out of it.
/// </para>
/// </remarks>
public static class BooleanChecks
{
    // The scope open on this thread: a thread's, so opening one costs no copy of the flow's context, and an operation's every
    // public member can open one (decision 56201, placeholder)
    [ThreadStatic]
    private static CheckWork? s_work;

    /// <summary>
    /// Makes the Boolean checks on this thread share their faces' work until the result is disposed; inside a scope already
    /// open on it, a part of that one, which ends with it.
    /// </summary>
    public static Scope Share()
    {
        if (s_work is { IsClosed: false })
        {
            return default;
        }
        var work = new CheckWork();
        s_work = work;
        return new Scope(work);
    }

    /// <summary>The work of the scope open on this thread, for a check starting now, where it fits (<see cref="CheckWork.Fits"/>); null for none.</summary>
    internal static CheckWork? ForACheck() => s_work is { } work && work.Fits() ? work : null;

    /// <summary>What <see cref="Share"/> returns: disposing it ends the scope it opened, and drops what its checks built.</summary>
    public readonly struct Scope : IDisposable
    {
        private readonly CheckWork? _work;

        internal Scope(CheckWork work) => _work = work;

        /// <summary>
        /// Ends the scope and drops everything its checks built; nothing for a scope opened inside another.
        /// </summary>
        public void Dispose()
        {
            if (_work is { } work)
            {
                work.Close();
                if (ReferenceEquals(s_work, work))
                {
                    s_work = null;
                }
            }
        }
    }
}
