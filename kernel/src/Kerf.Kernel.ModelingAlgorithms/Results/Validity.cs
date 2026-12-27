// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Topology;

namespace Kerf.Engine.Foundation;

/// <summary>
/// The check behind "no operation reports success for an invalid result" (decision 1742): OCCT's <c>BRepCheck_Analyzer</c>
/// with its defaults, and the error a failure carrying the shape reports.
/// </summary>
internal static class Validity
{
    /// <summary>
    /// Kerf (decision 83014): <paramref name="shape"/> as it was drawn, without its own placement, which is what is checked:
    /// moving a part doesn't make it invalid, but the check compares coordinates against tolerances near 1e-7, and 100 km
    /// from the origin a coordinate is only known to 1.5e-8. A mirrored or scaled placement is kept, as it isn't a move.
    /// </summary>
    internal static Shape Drawn(in Shape shape) =>
        shape.IsDefault || shape.Placement.IsIdentity || !IsMove(shape.Placement.Transform) ? shape : shape.Located(new Placement());

    /// <summary>A sub-shape of <see cref="Drawn"/>(<paramref name="shape"/>) where it is in <paramref name="shape"/> itself.</summary>
    internal static Shape Back(in Shape sub, in Shape shape) =>
        sub.IsDefault || shape.Placement.IsIdentity || !IsMove(shape.Placement.Transform) ? sub : sub.MovedAsPlacement(shape.Placement);

    private static bool IsMove(in Transform3D t) => !t.IsNegative && Math.Abs(t.ScaleFactor - 1.0) <= Placement.ScalePrec();

    /// <summary>The error for <paramref name="shape"/> if it isn't valid (what it's called in <paramref name="what"/>), or null.</summary>
    public static Diagnostic? Problem(Shape shape, string what)
    {
        if (shape.IsDefault)
        {
            return null;
        }
        try
        {
            // The report is only worth building for a fault. A check that finds none anywhere may skip the faces a whole check
            // found so before; one that finds something and skipped faces is made again in full (unit 13K)
            Shape drawn = Drawn(shape);
            var analyzer = Analyzer.Remembering(drawn, true);
            if (analyzer.IsClean)
            {
                return null;
            }

            if (analyzer.SkippedFaces > 0)
            {
                analyzer = new Analyzer(drawn, true, true);
            }

            return analyzer.IsValid() ? null : shape.Validate().ToDiagnostic(what);
        }
        catch (Exception e) when (Refusal.IsFailure(e))
        {
            return Diagnostic.Error(DiagnosticCode.InvalidResult, $"{what} couldn't be checked: {FailureDiagnostics.PublicText(e)}");
        }
    }

    /// <summary>
    /// The largest tolerance of a vertex or edge of <paramref name="shape"/>. A fillet's result with one past its radius is
    /// wrong though the check passes: a tolerance that large swallows the geometry (#1639, #1695, #1701; decision 1833).
    /// </summary>
    public static double LargestTolerance(Shape shape)
    {
        double largest = 0.0;
        for (var edges = new Explorer(shape, ShapeKind.Edge); edges.More(); edges.Next())
        {
            largest = Math.Max(largest, Tool.Tolerance(ShapeCasts.Edge(edges.Current())));
        }

        for (var vertices = new Explorer(shape, ShapeKind.Vertex); vertices.More(); vertices.Next())
        {
            largest = Math.Max(largest, Tool.Tolerance(ShapeCasts.Vertex(vertices.Current())));
        }

        return largest;
    }

    /// <summary>The error if a tolerance of <paramref name="shape"/> is past <paramref name="limit"/>, or null.</summary>
    public static Diagnostic? ToleranceProblem(Shape shape, double limit, string what)
    {
        double largest = shape.IsDefault ? 0.0 : LargestTolerance(shape);
        return largest > limit
            ? Diagnostic.Error(DiagnosticCode.InvalidResult,
                               FormattableString.Invariant($"{what} isn't reliable: it has a tolerance of {largest:G4}, past the {limit:G4} that the operation could need."))
            : null;
    }

    /// <summary><paramref name="made"/>, if it's a success that isn't valid as a failure carrying it.</summary>
    public static Result<T> Checked<T>(Result<T> made, bool check, string what)
        where T : struct, IShape<T> =>
        check && made.TryGetValue(out T value) && Problem(value.AsShape(), what) is { } problem
            ? Result<T>.Invalid(value, problem, made.Diagnostics)
            : made;
}
