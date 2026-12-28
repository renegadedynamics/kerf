// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Globalization;
using Kerf.Construction;
using Kerf.Engine.Booleans.Tools;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Healing;

/// <summary>What became of one general check of a result (<see cref="GeneralCheck"/>).</summary>
/// <remarks>Not 0: <c>default</c> is no outcome.</remarks>
public enum CheckOutcome
{
    /// <summary>The check was made and found nothing wrong.</summary>
    Passed = 1,

    /// <summary>The check found the fault it looks for: <see cref="GeneralCheck.Diagnostic"/> says what.</summary>
    Failed = 2,

    /// <summary>The check was started and couldn't tell: <see cref="GeneralCheck.Reason"/> says why.</summary>
    Undecided = 3,

    /// <summary>The check wasn't made: <see cref="GeneralCheck.Reason"/> says why.</summary>
    NotRun = 4,
}

/// <summary>One general check of a result, and what became of it (<see cref="ResultChecks.CheckResult"/>).</summary>
/// <param name="Code">The check, as the code of what it says when it fails (<c>kerf.tolerance-grown</c>).</param>
/// <param name="Outcome">What became of it.</param>
/// <param name="Basis">How it was decided, where it was: exact from the shape's own data, proved, or looked for at places
/// (<see cref="FigureBasis.AtLeast"/>), so that a fault between them can be missed. Null where it wasn't.</param>
/// <param name="Reason">Why it wasn't made or couldn't tell, in plain English; empty for one that passed or failed.</param>
public sealed record GeneralCheck(DiagnosticCode Code, CheckOutcome Outcome, FigureBasis? Basis, string Reason)
{
    /// <summary>
    /// What to report: an error where the result is proved wrong, a warning where it is only likely, or where the check
    /// couldn't tell; null where there is nothing to say.
    /// </summary>
    public Diagnostic? Diagnostic { get; init; }
}

/// <summary>
/// The checks that suit the result of any operation, whatever made it (decisions 88201 to 88203): each looks for a fault the
/// validity check (<c>Validate</c>) can't see. Kerf.Modeling makes them on what each of its operations returns; a caller of the kernel's
/// operations can make the same ones here.
/// </summary>
/// <remarks>
/// <para><b>An outline is open</b> (<see cref="DiagnosticCode.InvalidResult"/>): a face whose boundary doesn't close, or a face of a solid with
/// an edge lying inside it, dividing nothing, where another face goes through it. An error.</para>
/// <para><b>Tolerance grown</b> (<see cref="DiagnosticCode.ToleranceGrown"/>): the loosest edge or corner is looser than a thousandth of the
/// result's size and than ten times the loosest of what it was made from. A warning.</para>
/// <para><b>Faces cross</b> (<see cref="DiagnosticCode.FacesCross"/>): two faces of one solid go through each other, at least one of them
/// not among those it was made from. An error; a warning in a sheet that is in no solid, which may be meant to cross itself. Where it couldn't be told,
/// a warning, <see cref="DiagnosticCode.CrossingUndecided"/>.</para>
/// </remarks>
public static class ResultChecks
{
    // The loosest edge or corner a result may have, as a share of its size and against its inputs' loosest (decision 88202): on
    // the right results tried none came near either, and the faults it is for were 20 to 1,000 times past both
    private const double LooseShare = 1e-3;
    private const double LooseGrowth = 10;

    /// <summary>Makes the general checks of <paramref name="result"/>.</summary>
    /// <param name="result">What an operation made.</param>
    /// <param name="inputs">What it was made from: a fault one of them already had is reported as a warning, not as the operation's
    /// error, and tolerances are compared with theirs. Empty where it was made from numbers alone.</param>
    /// <param name="cancellationToken">Stops the checks.</param>
    /// <returns>Each check, with what became of it. A shape without faces has nothing to check, and gives none.</returns>
    public static ImmutableArray<GeneralCheck> CheckResult(Shape result, IReadOnlyList<Shape> inputs, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(inputs);
        if (!HasFaces(result))
        {
            return [];
        }
        Shape[] given = [.. inputs.Where(static s => !s.IsDefault)];
        GeneralCheck outlines = Outlines(result, given, out double loosest);
        cancellationToken.ThrowIfCancellationRequested();
        return [outlines, Tolerance(result, given, loosest), Crossing(result, given, cancellationToken)];
    }

    /// <summary>Whether a shape has a face, and so anything for these checks to look at.</summary>
    internal static bool HasFaces(Shape shape) => !shape.IsDefault && new Explorer(shape, ShapeKind.Face).More();

    // Every face's outlines close, and the loosest edge or corner of the faces, met on the way
    private static GeneralCheck Outlines(Shape result, Shape[] inputs, out double loosest)
    {
        (Shape[] Faces, Point3D At, string What, FigureBasis Basis) found;
        if (OpenOutline(result, out loosest, out bool inside) is { } open)
        {
            found = ([open.Face], open.At, "the outline of a face doesn't close, at", FigureBasis.Exact);
        }
        else if (inside && Undivided(result) is { } crossed)
        {
            found = ([crossed.Face, crossed.Through], crossed.At, "two faces go through each other along an edge that doesn't divide them, at", FigureBasis.AtLeast);
        }
        else
        {
            return new GeneralCheck(DiagnosticCode.InvalidResult, CheckOutcome.Passed, inside ? FigureBasis.AtLeast : FigureBasis.Exact, "");
        }
        // One of the inputs came with such a fault: the operation isn't refused for it, but what it made is still said to be damaged
        string said = $"{found.What} {LocalFrame.Said(found.At, "G6")}.";
        Diagnostic diagnostic = inputs.Any(static i => OpenOutline(i, out _, out bool within) is not null || within && Undivided(i) is not null)
            ? Diagnostic.Warning(DiagnosticCode.InvalidResult, $"The shape isn't valid: {said} What it was made from already had such a fault.")
            : Diagnostic.Error(DiagnosticCode.InvalidResult, $"What the operation made isn't valid: {said}");
        return new GeneralCheck(DiagnosticCode.InvalidResult, CheckOutcome.Failed, found.Basis, "") { Diagnostic = diagnostic.WithShapes(found.Faces) };
    }

    /// <summary>
    /// The first face with an outline that doesn't close, and the corner where, or null: a corner an outline's edges end at an odd
    /// number of times, each edge as often as the outline lists it, so that a slit, passed along both ways, counts twice.
    /// </summary>
    /// <remarks>
    /// An edge of no length counts only where it joins two corners; those that only lie in the face (its internal ones,
    /// <paramref name="inside"/>) bound nothing and are passed over; an outline with an edge that has no end somewhere (an endless plane's) isn't asked. The validity check asks the same, of
    /// the results it is run on.
    /// </remarks>
    internal static (Shape Face, Point3D At)? OpenOutline(Shape shape, out double loosest, out bool inside)
    {
        loosest = 0;
        inside = false;
        if (shape.IsDefault)
        {
            return null;
        }
        var seen = new HashSet<TShape>(ReferenceEqualityComparer.Instance);
        var ends = new Dictionary<Shape, int>(ShapeComparer.Same);
        (Shape, Point3D)? open = null;
        for (var faces = new Explorer(shape, ShapeKind.Face); faces.More(); faces.Next())
        {
            Shape face = faces.Current();
            if (!seen.Add(face.TShape()!))
            {
                continue;
            }
            for (var wires = new Iterator(face); wires.More(); wires.Next())
            {
                Shape wire = wires.Value();
                if (wire.Type != ShapeKind.Wire)
                {
                    continue;
                }
                ends.Clear();
                bool endless = false;
                for (var edges = new Iterator(wire); edges.More(); edges.Next())
                {
                    Shape edge = edges.Value();
                    if (edge.Type != ShapeKind.Edge)
                    {
                        continue;
                    }
                    if (Tool.Degenerated((Edge)edge))
                    {
                        // At a cone's tip it may join two corners that lie at one place, and then the outline goes on from the other
                        if (edge.Orientation is Orientation.Forward or Orientation.Reversed)
                        {
                            Shape[] tips = [.. Corners(edge)];
                            if (tips.Length == 2 && !tips[0].IsSame(tips[1]))
                            {
                                Count(tips[0]);
                                Count(tips[1]);
                            }
                        }
                        continue;
                    }
                    loosest = Math.Max(loosest, Tool.Tolerance((Edge)edge));
                    int met = 0;
                    bool bounds = edge.Orientation is Orientation.Forward or Orientation.Reversed;
                    inside |= !bounds;
                    for (var corners = new Iterator(edge); corners.More(); corners.Next())
                    {
                        Shape corner = corners.Value();
                        if (corner.Type != ShapeKind.Vertex)
                        {
                            continue;
                        }
                        loosest = Math.Max(loosest, Tool.Tolerance((Vertex)corner));
                        if (bounds && corner.Orientation is Orientation.Forward or Orientation.Reversed)
                        {
                            Count(corner);
                            met++;
                        }
                    }
                    endless |= bounds && met < 2;
                }
                if (open is not null || endless)
                {
                    continue;
                }
                foreach ((Shape corner, int times) in ends)
                {
                    if (times % 2 != 0)
                    {
                        open = (face, Tool.Pnt((Vertex)corner));
                        break;
                    }
                }
            }
        }
        return open;

        void Count(Shape corner) => ends[corner] = ends.GetValueOrDefault(corner) + 1;

        static IEnumerable<Shape> Corners(Shape edge)
        {
            for (var corners = new Iterator(edge); corners.More(); corners.Next())
            {
                if (corners.Value() is { Type: ShapeKind.Vertex, Orientation: Orientation.Forward or Orientation.Reversed } corner)
                {
                    yield return corner;
                }
            }
        }
    }

    // The least sine of the angle two faces are taken to cross at: two that only touch along a line come to within a few ten-thousandths
    // of parallel where their edge was found
    private const double LeastCrossing = 1e-2;

    /// <summary>
    /// The first face of a solid with an edge lying inside it, not dividing it, along which another face goes through it, or null: a
    /// Boolean that lost part of a crossing leaves both faces whole there (issues 207 and 236), and the validity check passes them.
    /// </summary>
    /// <remarks>
    /// An edge inside a face is right where two faces touch: a cylinder lying on a plane, a box standing on its edge. Neither goes
    /// through the other. One does where the edge lies inside it too and the two aren't parallel there, or where it bounds
    /// faces that leave it to both sides. Only faces that bound a solid are asked: a sheet cut partly into a solid rightly ends in it.
    /// </remarks>
    internal static (Shape Face, Shape Through, Point3D At)? Undivided(Shape shape)
    {
        // Each edge that lies inside a face, with every use of it by the solids' faces
        var uses = new Dictionary<Shape, List<(Face Face, Edge Edge)>>(ShapeComparer.Same);
        foreach (bool lying in new[] { true, false })
        {
            var seen = new HashSet<Shape>(ShapeComparer.Same);
            for (var solids = new Explorer(shape, ShapeKind.Solid); solids.More(); solids.Next())
            {
                for (var faces = new Explorer(solids.Current(), ShapeKind.Face); faces.More(); faces.Next())
                {
                    Shape face = faces.Current();
                    if (face.Orientation is not (Orientation.Forward or Orientation.Reversed) || !seen.Add(face))
                    {
                        continue;
                    }
                    for (var edges = new Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
                    {
                        Shape edge = edges.Current();
                        if (Bounds(edge) == lying || Tool.Degenerated((Edge)edge))
                        {
                            continue;
                        }
                        if (lying)
                        {
                            uses.TryAdd(edge, []);
                        }
                        if (uses.TryGetValue(edge, out List<(Face Face, Edge Edge)>? its))
                        {
                            its.Add(((Face)face, (Edge)edge));
                        }
                    }
                }
            }
        }
        foreach (List<(Face Face, Edge Edge)> its in uses.Values)
        {
            foreach ((Face face, Edge edge) in its)
            {
                if (!Bounds(edge) && Through(face, edge, its) is { } through)
                {
                    return (face, through.Face, through.At);
                }
            }
        }
        return null;

        static bool Bounds(Shape edge) => edge.Orientation is Orientation.Forward or Orientation.Reversed;

        // Which of the faces at an edge inside a face goes through it there
        static (Shape Face, Point3D At)? Through(Face face, Edge edge, List<(Face Face, Edge Edge)> its)
        {
            try
            {
                var curve = new EdgeCurveAdaptor((Edge)edge.Oriented(Orientation.Forward));
                double middle = AlgoTools2D.IntermediatePoint(curve.FirstParameter(), curve.LastParameter());
                curve.D1(middle, out Point3D at, out Vector3D along);
                AlgoTools3D.GetNormalToFaceOnEdge(edge, face, middle, out Direction3D square);
                var normal = new Vector3D(square);
                Shape above = default, below = default;
                foreach ((Face other, Edge side) in its)
                {
                    if (other.IsSame(face))
                    {
                        continue;
                    }
                    AlgoTools3D.GetNormalToFaceOnEdge(side, other, middle, out Direction3D own);
                    // Into the other face from the edge: to the left of it, seen from outside
                    Vector3D inward = new Vector3D(own).Cross(along.Normalized());
                    double rises = inward.Dot(normal);
                    if (Math.Abs(rises) < LeastCrossing)
                    {
                        continue;
                    }
                    if (!Bounds(side))
                    {
                        return (other, at);
                    }
                    if ((side.Orientation == Orientation.Reversed) != (other.Orientation == Orientation.Reversed))
                    {
                        rises = -rises;
                    }
                    if (rises > 0)
                    {
                        above = other;
                    }
                    else
                    {
                        below = other;
                    }
                    if (!above.IsDefault && !below.IsDefault)
                    {
                        return (other, at);
                    }
                }
                return null;
            }
            catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e))
            {
                // No direction there to tell by
                return null;
            }
        }
    }

    // Two faces that go through each other, one of them the operation's
    private static GeneralCheck Crossing(Shape result, Shape[] inputs, CancellationToken cancellationToken)
    {
        var unchanged = new HashSet<Shape>(ShapeComparer.Same);
        foreach (Shape input in inputs)
        {
            for (var faces = new Explorer(input, ShapeKind.Face); faces.More(); faces.Next())
            {
                unchanged.Add(faces.Current());
            }
        }
        CrossingFaces.Found found = CrossingFaces.Check(result, unchanged, cancellationToken);
        var check = new GeneralCheck(DiagnosticCode.FacesCross, found.Outcome, found.Basis, found.Reason);
        if (found.Outcome == CheckOutcome.Undecided)
        {
            return check with { Diagnostic = Diagnostic.Warning(DiagnosticCode.CrossingUndecided, $"Whether faces of the result pass through each other couldn't be told: {found.Reason}.") };
        }
        if (found.Outcome != CheckOutcome.Failed)
        {
            return check;
        }
        // An input that crossed itself already may have given the result its crossing, a face of it cut or carried on
        bool theirs = inputs.Any(i => CrossingFaces.Check(i, new HashSet<Shape>(ShapeComparer.Same), cancellationToken).Outcome is CheckOutcome.Failed or CheckOutcome.Undecided);
        string said = $"Two faces of the result pass through each other near {LocalFrame.Said(found.At, "G6")}{(found.InSolid ? ", so it isn't a proper solid" : "")}{(theirs ? "; what it was made from may have been so already" : "")}.";
        return check with
        {
            // A sheet may be meant to cross itself: a wire that does, extruded
            Diagnostic = (found.InSolid && !theirs ? Diagnostic.Error(DiagnosticCode.FacesCross, said) : Diagnostic.Warning(DiagnosticCode.FacesCross, said))
                .WithShapes([found.A, found.B]),
        };
    }

    // The loosest edge or corner against the size and the inputs'. The size and the inputs are only measured for a loose one
    private static GeneralCheck Tolerance(Shape result, Shape[] inputs, double loosest)
    {
        for (var edges = new Explorer(result, ShapeKind.Edge, ShapeKind.Face); edges.More(); edges.Next())
        {
            loosest = Math.Max(loosest, Tool.Tolerance((Edge)edges.Current()));
        }
        GeneralCheck passed = new(DiagnosticCode.ToleranceGrown, CheckOutcome.Passed, FigureBasis.Exact, "");
        double inputsLoosest = Tolerances.Linear;
        if (loosest <= LooseGrowth * inputsLoosest)
        {
            return passed;
        }
        inputsLoosest = inputs.Select(Validity.LargestTolerance).Append(inputsLoosest).Max();
        // The box of the corners is no larger than the shape's, and costs next to nothing where a fitted surface's box doesn't
        if (loosest <= LooseGrowth * inputsLoosest || loosest <= LooseShare * CornerSpan(result))
        {
            return passed;
        }
        BoundingBox box;
        try
        {
            // The loose box, which is never measured from a mesh: one a little large only lets a little more pass
            box = result.BoundsOrThrow(optimal: false);
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e))
        {
            return new GeneralCheck(DiagnosticCode.ToleranceGrown, CheckOutcome.Undecided, null, "the result's size couldn't be measured");
        }
        if (box.IsEmpty || loosest <= LooseShare * box.Minimum.DistanceTo(box.Maximum))
        {
            return passed;
        }
        return new GeneralCheck(DiagnosticCode.ToleranceGrown, CheckOutcome.Failed, FigureBasis.Exact, "")
        {
            Diagnostic = Diagnostic.Warning(DiagnosticCode.ToleranceGrown, string.Create(CultureInfo.InvariantCulture,
                    $"The result's edges and corners meet its faces only to within {loosest:G3}, where those of what it was made from do to {inputsLoosest:G3}: a Boolean or a measure of it is sure only to that, and it may be wrong there."))
                .WithValue("largest", loosest).WithValue("inputs", inputsLoosest),
        };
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
}
