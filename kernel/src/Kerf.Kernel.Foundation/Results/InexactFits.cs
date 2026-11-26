// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

namespace Kerf;

/// <summary>
/// The approximations kept further from what they stand for than their tolerance, deep in the engine, for the operation
/// running them to warn of (decision 11303). Several of OCCT's routines keep an approximation that missed its tolerance
/// where there is no exact form to fall back on (an offset curve's B-spline); the routine can't fail without failing a
/// result OCCT gives, and has no way to warn, so it reports here, and the public operation around it
/// (<c>EngineOperation.Run</c>) turns what was reported into the warning <c>geometry.conversion-inexact</c>.
/// </summary>
/// <remarks>
/// A scope of an ambient setting, as <see cref="Cancellation"/> is (decision 2076): it flows into the parallel loops and
/// tasks started inside it, and a report reaches every scope open on the flow, so an operation run inside another warns,
/// and so does the outer one. A report made outside every scope isn't dropped (decision 11306): it throws
/// <see cref="Kerf.Engine.Foundation.InexactFitException"/>, failing what was running rather than return a result further
/// off than asked with nothing said.
/// </remarks>
internal static class InexactFits
{
    private static readonly AsyncLocal<AmbientScope<Recorder>?> Innermost = new();

    /// <summary>The worst approximation reported in a scope: how far it strays, and the tolerance it was asked for.</summary>
    internal sealed class Recorder
    {
        // A plain object, never a Lock (decision 2476: a contended Lock fails in multithreaded WebAssembly)
        private readonly object _lock = new();
        private double _ratio;

        /// <summary>The largest distance of the worst approximation reported, the one furthest past its tolerance.</summary>
        public double Largest { get; private set; }

        /// <summary>The tolerance the worst was asked for.</summary>
        public double Tolerance { get; private set; }

        /// <summary>How many approximations were reported.</summary>
        public int Count { get; private set; }

        /// <summary>What the worst approximated, in a few words ("an offset curve").</summary>
        public string What { get; private set; } = "";

        internal void Add(double largest, double tolerance, string what)
        {
            lock (_lock)
            {
                Count++;
                double ratio = tolerance > 0 ? largest / tolerance : double.PositiveInfinity;
                if (Count == 1 || ratio > _ratio)
                {
                    _ratio = ratio;
                    Largest = largest;
                    Tolerance = tolerance;
                    What = what;
                }
            }
        }
    }

    /// <summary>Opens a scope that records what's reported inside it until it is disposed.</summary>
    public static Scope Watch()
    {
        var recorder = new Recorder();
        return new Scope(AmbientScope<Recorder>.Open(Innermost, recorder), recorder);
    }

    /// <summary>
    /// Reports an approximation of <paramref name="what"/> kept <paramref name="largest"/> from it where it was asked for
    /// <paramref name="tolerance"/>, to every scope open on this flow; with none open, throws
    /// <see cref="Kerf.Engine.Foundation.InexactFitException"/> (decision 11306).
    /// </summary>
    public static void Report(double largest, double tolerance, string what)
    {
        var innermost = AmbientScope<Recorder>.Live(Innermost.Value);
        if (innermost is null)
        {
            throw new Kerf.Engine.Foundation.InexactFitException(Diagnostic.Error(Code, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                    $"An approximation of {what} would be kept {largest:G3} from it, past its tolerance of {tolerance:G3}, with no exact form to fall back on, and nothing to say so: it isn't returned."))
                .WithValue("largest", largest).WithValue("tolerance", tolerance));
        }

        for (var scope = innermost; scope is not null; scope = AmbientScope<Recorder>.Live(scope.Parent))
        {
            scope.Value.Add(largest, tolerance, what);
        }
    }

    // geometry.conversion-inexact, as GeometryOperations.ConversionInexact names it
    private static readonly DiagnosticCode Code = new("geometry.conversion-inexact");

    /// <summary>What <see cref="Watch"/> returns: its recorder, and disposing it ends the scope.</summary>
    public readonly struct Scope : IDisposable
    {
        private readonly AmbientScope<Recorder>? _scope;

        internal Scope(AmbientScope<Recorder> scope, Recorder recorder)
        {
            _scope = scope;
            Recorded = recorder;
        }

        /// <summary>What was reported in the scope.</summary>
        public Recorder Recorded { get; }

        /// <summary>Ends the scope, wherever it is disposed.</summary>
        public void Dispose() => _scope?.End(Innermost);
    }
}
