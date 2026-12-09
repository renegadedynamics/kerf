// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;

namespace Kerf.Booleans;

/// <summary>
/// The checks of Booleans' results (<see cref="BooleanVolumes.Check"/>) made on this flow of control, sharing the work they do
/// for each face: <c>using (BooleanChecks.Use()) { … }</c> round one operation or one rebuild that checks several Booleans of
/// the same shapes, such as an operation that makes a Boolean again when its check fails, or a model's rebuild whose steps cut
/// and join the same part in turn. Each check hands the next what it built for its faces (their intersectors, polyhedra and
/// boxes, their 2D classifiers), so a face asked again is not built again; when the scope ends it is all dropped, and nothing
/// outlives it: no result holds any of it. It flows into tasks and parallel loops, as <see cref="Cancellation"/> and
/// <see cref="ParallelVolumes"/> do.
/// </summary>
/// <remarks>
/// <para>
/// It changes how fast checks are, never what they find: every result, warning and error is the same, to the bit, with or
/// without the scope. A face's work is made from the face alone and what a point leaves in it the next point sets afresh
/// (decisions 47001 and 47002), and only work that can't have changed and had nothing to report is handed on (decision 56201,
/// placeholder). The checked Booleans (<see cref="BooleanOperations.Cut"/> and the others,
/// <see cref="BooleanOperations.RetryWithVolumeCheck"/>, <see cref="BooleanOperations.RetryWithSpheresTurned"/>) and every
/// Kerf.Modeling operation open one of their own; a scope opened inside another is part of it, and ends with it.
/// </para>
/// <para>
/// A scope is in force from <see cref="Use"/> until it is disposed, on the flow that opened it and in the tasks and parallel
/// loops started from it (so checks made by <c>await Task.Run(…)</c> inside it share its work), and nowhere after: disposing
/// it ends it everywhere, on whichever thread or task the <c>Dispose</c> runs, and drops what it holds at once. Other callers,
/// on flows that didn't start inside it, never see it. Checks running at once in tasks of one scope each take a face's work
/// alone (one takes it, the other makes its own), so sharing it across tasks is safe.
/// </para>
/// <para>
/// Open it with <c>using</c>, round one operation or one rebuild, and never hold it open longer (for a document's life, or
/// between rebuilds): between checks it holds the last clean check's work, with the faces it was made for, and that is kept
/// alive until the scope is disposed (about 6 MB measured on a shaft gauge of 57 Booleans). A scope never disposed stays in
/// force on its flow and the tasks it started; it has no finalizer to end it.
/// </para>
/// </remarks>
public static class BooleanChecks
{
    // The innermost scope opened on this flow; an ended one is passed over to its parent (decision 56203, placeholder)
    private static readonly AsyncLocal<AmbientScope<CheckWork>?> Innermost = new();

    /// <summary>
    /// Makes the Boolean checks on this flow, and in the tasks started from it, share their faces' work until the result is
    /// disposed; inside a scope already open here, a part of that one, which ends with it.
    /// </summary>
    public static Scope Use()
    {
        // Only the outermost scope writes the flow's value: one inside it reads it and joins
        if (AmbientScope<CheckWork>.Live(Innermost.Value) is { Value.IsClosed: false })
        {
            return default;
        }
        return new Scope(AmbientScope<CheckWork>.Open(Innermost, new CheckWork()));
    }

    /// <summary>The work of the scope open here, for a check starting now, where it fits (<see cref="CheckWork.Fits"/>); null for none.</summary>
    internal static CheckWork? ForACheck() => AmbientScope<CheckWork>.Live(Innermost.Value)?.Value is { } work && work.Fits() ? work : null;

    /// <summary>What <see cref="Use"/> returns: disposing it ends the scope it opened, and drops what its checks built.</summary>
    public readonly struct Scope : IDisposable
    {
        private readonly AmbientScope<CheckWork>? _scope;

        internal Scope(AmbientScope<CheckWork> scope) => _scope = scope;

        /// <summary>
        /// Ends the scope, wherever it is disposed, and drops everything its checks built; nothing for a scope opened inside
        /// another.
        /// </summary>
        public void Dispose()
        {
            if (_scope is { } scope)
            {
                scope.Value.Close();
                scope.End(Innermost);
            }
        }
    }
}
