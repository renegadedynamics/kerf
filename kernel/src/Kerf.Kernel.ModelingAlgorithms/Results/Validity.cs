// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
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
    /// A compound's shapes are often what is placed, as a part's solids are: where they are far off, all of them are
    /// checked in their local frame (decision 87706).
    /// </summary>
    internal static DrawnShape Drawn(in Shape shape)
    {
        if (shape.IsDefault)
        {
            return new DrawnShape(shape, Placement.Identity, null, false);
        }
        bool own = !shape.Placement.IsIdentity && IsMove(shape.Placement.Transform);
        Shape drawn = own ? shape.Located(new Placement()) : shape;
        Placement back = own ? shape.Placement : Placement.Identity;
        return LocalFrame.For([drawn]) is { } frame
            ? new DrawnShape(drawn.MovedAsPlacement(frame.Into), back * frame.Back, frame, own)
            : new DrawnShape(drawn, back, null, own);
    }

    /// <summary>What is checked of a shape.</summary>
    /// <param name="Shape">The shape as it is checked.</param>
    /// <param name="ToGiven">What moves it back to where it is.</param>
    /// <param name="Frame">The frame it is checked in, or null.</param>
    /// <param name="WithoutOwn">Whether its own placement is left out.</param>
    internal readonly record struct DrawnShape(Shape Shape, Placement ToGiven, LocalFrame? Frame, bool WithoutOwn)
    {
        /// <summary>A sub-shape of <see cref="Shape"/> where it is in the shape given.</summary>
        internal Shape Back(in Shape sub) => sub.IsDefault || ToGiven.IsIdentity ? sub : sub.MovedAsPlacement(ToGiven);
    }

    private static bool IsMove(in Transform3D t) => !t.IsNegative && Math.Abs(t.ScaleFactor - 1.0) <= Placement.ScalePrec();

    // The loosest edge or corner a result may have, as a share of its size and against its inputs' loosest (decision 88202): on
    // the right results tried none came near either, and the faults it is for were 20 to 1,000 times past both
    private const double LooseShare = 1e-3;
    private const double LooseGrowth = 10;

    /// <summary>Whether a result's edges and corners meet its faces much less closely than its inputs', and loosely for its size; null where its size can't be measured.</summary>
    /// <param name="result">The result.</param>
    /// <param name="inputs">What it was made from.</param>
    /// <param name="loosest">The largest tolerance of the result's edges and corners.</param>
    /// <param name="inputsLoosest">The inputs' largest, or the least that counts. Only measured for a loose result.</param>
    internal static bool? IsLoose(Shape result, Shape[] inputs, double loosest, out double inputsLoosest)
    {
        inputsLoosest = Tolerances.Linear;
        if (loosest <= LooseGrowth * inputsLoosest)
        {
            return false;
        }
        inputsLoosest = inputs.Select(LargestTolerance).Append(inputsLoosest).Max();
        // The box of the corners is no larger than the shape's, and costs next to nothing where a fitted surface's box doesn't
        if (loosest <= LooseGrowth * inputsLoosest || loosest <= LooseShare * CornerSpan(result))
        {
            return false;
        }
        try
        {
            // The loose box, which is never measured from a mesh: one a little large only lets a little more pass
            BoundingBox box = result.BoundsOrThrow(optimal: false);
            return !box.IsEmpty && loosest > LooseShare * box.Minimum.DistanceTo(box.Maximum);
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e))
        {
            return null;
        }
    }

    private static double CornerSpan(Shape shape)
    {
        BoundingBox box = BoundingBox.Empty;
        for (var corners = new Explorer(shape, ShapeKind.Vertex); corners.More(); corners.Next())
        {
            box = box.Including(Tool.Pnt((Vertex)corners.Current()));
        }
        return box.IsEmpty ? 0 : box.Minimum.DistanceTo(box.Maximum);
    }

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
            DrawnShape drawn = Drawn(shape);
            using var inUse = drawn.Frame?.Use();
            var analyzer = Analyzer.Remembering(drawn.Shape, true);
            if (analyzer.IsClean)
            {
                return null;
            }

            if (analyzer.SkippedFaces > 0)
            {
                analyzer = new Analyzer(drawn.Shape, true, true);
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
