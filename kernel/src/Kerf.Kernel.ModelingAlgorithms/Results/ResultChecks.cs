// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Globalization;
using Kerf.Construction;
using Kerf.Engine.Foundation;
using Kerf.Engine.Topology;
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
/// <param name="Reason">Why it wasn't made or couldn't tell, in plain English, or what one that passed didn't ask; empty for one that failed.</param>
public sealed record GeneralCheck(DiagnosticCode Code, CheckOutcome Outcome, FigureBasis? Basis, string Reason)
{
    /// <summary>
    /// What to report: an error where the result is proved wrong, a warning where it is only likely, or where the check
    /// couldn't tell; null where there is nothing to say.
    /// </summary>
    public Diagnostic? Diagnostic { get; init; }

    /// <summary>Whether the fault found was in what the result was made from already, at that very place: whoever has said it of that needn't say it again.</summary>
    public bool AlreadyInInput { get; init; }
}

/// <summary>
/// The checks that suit the result of any operation, whatever made it (decisions 88201 to 88203): each looks for a fault the
/// validity check (<c>Validate</c>) can't see. Kerf.Modeling makes them on what each of its operations returns; a caller of the kernel's
/// operations can make the same ones here.
/// </summary>
/// <remarks>
/// <para><b>An outline is open</b> (<see cref="DiagnosticCode.OutlineOpen"/>): a face whose boundary doesn't close. An error.</para>
/// <para><b>Tolerance grown</b> (<see cref="DiagnosticCode.ToleranceGrown"/>): the loosest edge or corner is looser than a thousandth of the
/// result's size and than ten times the loosest of what it was made from. A warning.</para>
/// <para><b>Faces cross</b> (<see cref="DiagnosticCode.FacesCross"/>): two faces of one solid go through each other, unless both came as they were
/// from one body it was made from, or do so along an edge that divides neither. An error; a warning in a sheet that is in no solid, which may be meant to
/// cross itself. Where it couldn't be told, a warning, <see cref="DiagnosticCode.CrossingUndecided"/>. Each solid is asked by
/// itself, and two faces that share a corner aren't asked of each other.</para>
/// <para>A fault the result was given is a warning, never an error: a crossing where what it was made from had one, at that place or
/// near it.</para>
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
    /// <param name="cannotCross">Whether how the result was made can't have given two faces that cross, so that they needn't be looked for: for a caller that can
    /// prove it, not one that has only never seen it. That check is then given as not run.</param>
    /// <param name="cancellationToken">Stops the checks.</param>
    /// <returns>Each check, with what became of it. A shape without faces has nothing to check, and gives none.</returns>
    public static ImmutableArray<GeneralCheck> CheckResult(Shape result, IReadOnlyList<Shape> inputs, bool cannotCross = false, CancellationToken cancellationToken = default)
    {
        KernelArgumentNullException.ThrowIfNull(inputs);
        if (!HasFaces(result))
        {
            return [];
        }
        // Heard by what they call on too (the mesher)
        using Cancellation.Scope? heard = cancellationToken.CanBeCanceled && cancellationToken != Cancellation.Current ? Cancellation.Use(cancellationToken) : null;
        Shape[] given = [.. inputs.Where(static s => !s.IsDefault)];
        GeneralCheck outlines = Outlines(result, given, out double loosest, out bool inside);
        cancellationToken.ThrowIfCancellationRequested();
        return [outlines, Tolerance(result, given, loosest),
                cannotCross ? NotRun(DiagnosticCode.FacesCross, "how it was made can't have given two that do") : Crossing(result, given, inside, cancellationToken)];
    }

    private static GeneralCheck NotRun(DiagnosticCode code, string why) => new(code, CheckOutcome.NotRun, null, why);

    /// <summary>Whether a shape has a face, and so anything for these checks to look at.</summary>
    internal static bool HasFaces(Shape shape) => !shape.IsDefault && new Explorer(shape, ShapeKind.Face).More();

    // Every face's outlines close, and the loosest edge or corner of the faces, met on the way, and whether an edge lies inside one
    private static GeneralCheck Outlines(Shape result, Shape[] inputs, out double loosest, out bool inside)
    {
        List<(Shape Face, Shape Corner)> open = OpenOutlines(result, out loosest, out inside, out bool any);
        if (!any)
        {
            return NotRun(DiagnosticCode.OutlineOpen, "none of its faces has an outline");
        }
        if (open.Count == 0)
        {
            return new GeneralCheck(DiagnosticCode.OutlineOpen, CheckOutcome.Passed, FigureBasis.Exact, "");
        }
        // One of the inputs came with such a fault: the operation isn't refused for it, but what it made is still said to be damaged.
        // One that is none of theirs is named before one that is
        List<(Shape Face, Shape Corner)> theirs = [.. inputs.SelectMany(static i => OpenOutlines(i, out _, out _, out _))];
        var faces = new HashSet<TShape>(theirs.Select(static t => t.Face.TShape()!), ReferenceEqualityComparer.Instance);
        var corners = new HashSet<TShape>(theirs.Select(static t => t.Corner.TShape()!), ReferenceEqualityComparer.Instance);
        int own = theirs.Count == 0 ? 0 : open.FindIndex(o => !faces.Contains(o.Face.TShape()!) && !corners.Contains(o.Corner.TShape()!));
        (Shape face, Shape corner) = open[Math.Max(own, 0)];
        string said = $"the outline of a face doesn't close, at {LocalFrame.Said(Tool.Pnt((Vertex)corner), "G6")}.";
        Diagnostic diagnostic = theirs.Count > 0
            ? Diagnostic.Warning(DiagnosticCode.OutlineOpen, $"The shape isn't valid: {said} What it was made from {(own < 0 ? "already had" : "had")} such a fault{(own < 0 ? "" : " too")}.")
            : Diagnostic.Error(DiagnosticCode.OutlineOpen, $"What the operation made isn't valid: {said}");
        return new GeneralCheck(DiagnosticCode.OutlineOpen, CheckOutcome.Failed, FigureBasis.Exact, "")
        {
            Diagnostic = diagnostic.WithShapes([face]),
            AlreadyInInput = theirs.Count > 0 && own < 0,
        };
    }

    /// <summary>
    /// Each face with an outline that doesn't close, and the corner where: a corner an outline's edges end at an odd
    /// number of times, each edge as often as the outline lists it, so that a slit, passed along both ways, counts twice.
    /// </summary>
    /// <remarks>
    /// An edge of no length counts only where it joins two corners; those that only lie in the face (its internal ones,
    /// <paramref name="inside"/>) bound nothing and are passed over; an outline with an edge that has no end somewhere (an endless plane's) isn't asked. The validity check asks the same, of
    /// the results it is run on. <paramref name="any"/> is whether there was an outline to ask: a mesh's face has none.
    /// </remarks>
    private static List<(Shape Face, Shape Corner)> OpenOutlines(Shape shape, out double loosest, out bool inside, out bool any)
    {
        loosest = 0;
        inside = any = false;
        var open = new List<(Shape, Shape)>();
        var seen = new HashSet<TShape>(ReferenceEqualityComparer.Instance);
        var ends = new Dictionary<Shape, int>(ShapeComparer.Same);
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
                    any = true;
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
                if (endless)
                {
                    continue;
                }
                foreach ((Shape corner, int times) in ends)
                {
                    if (times % 2 != 0)
                    {
                        open.Add((face, corner));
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

    // Two faces that go through each other, one of them the operation's
    private static GeneralCheck Crossing(Shape result, Shape[] inputs, bool inside, CancellationToken cancellationToken)
    {
        if (!HasSurface(result))
        {
            return NotRun(DiagnosticCode.FacesCross, "none of its faces has a surface");
        }
        CrossingFaces.Found found = default;
        try
        {
            var inherited = new InheritedCrossings(result, inputs, cancellationToken);
            found = AlongEdges(result, inside, inherited);
            if (found is not { Outcome: CheckOutcome.Failed, From: CrossingFrom.Operation })
            {
                CrossingFaces.Found elsewhere = CrossingFaces.Check(result, inherited, cancellationToken);
                // The worse of the two: a crossing before a doubt, and one the operation made before one it was given
                if (Worse(elsewhere) >= Worse(found))
                {
                    found = elsewhere;
                }
            }
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e))
        {
            // A crossing found before it is still said
            if (found.Outcome != CheckOutcome.Failed)
            {
                found = new CrossingFaces.Found(CheckOutcome.Undecided, null, "one of its faces couldn't be measured", default, default, default);
            }
        }
        var check = new GeneralCheck(DiagnosticCode.FacesCross, found.Outcome, found.Basis, found.Reason);
        if (found.Outcome == CheckOutcome.Undecided)
        {
            return check with { Diagnostic = Diagnostic.Warning(DiagnosticCode.CrossingUndecided, $"Whether faces of the result pass through each other couldn't be told: {found.Reason}.") };
        }
        if (found.Outcome != CheckOutcome.Failed)
        {
            return check;
        }
        string theirs = found.From switch
        {
            // Asked of a shape by itself, as a file is
            _ when inputs.Any(i => i.IsSame(result)) => "",
            CrossingFrom.Input => "; what it was made from was so already",
            CrossingFrom.NearInput => "; what it was made from may have been so already",
            _ => "",
        };
        string said = $"Two faces of the result pass through each other near {LocalFrame.Said(found.At, "G6")}{(found.InSolid ? ", so it isn't a proper solid" : "")}{theirs}.";
        return check with
        {
            // A sheet may be meant to cross itself: a wire that does, extruded
            Diagnostic = (found.InSolid && found.From == CrossingFrom.Operation ? Diagnostic.Error(DiagnosticCode.FacesCross, said) : Diagnostic.Warning(DiagnosticCode.FacesCross, said))
                .WithShapes([found.A, found.B]),
            AlreadyInInput = found.From == CrossingFrom.Input,
        };

        static int Worse(in CrossingFaces.Found found) => found.Outcome switch
        {
            CheckOutcome.Failed => found.From switch { CrossingFrom.Operation => 4, CrossingFrom.NearInput => 3, _ => 2 },
            CheckOutcome.Undecided => 1,
            _ => 0,
        };
    }

    // The same along an edge that lies inside a face and divides nothing. The faces at it share its corners, so nothing else asks them
    private static CrossingFaces.Found AlongEdges(Shape result, bool inside, InheritedCrossings inherited)
    {
        var worst = new CrossingFaces.Found(CheckOutcome.Passed, null, "", default, default, default);
        if (!inside)
        {
            return worst;
        }
        double size = -1;
        foreach (EdgeCrossings.Fault fault in EdgeCrossings.Of(result))
        {
            if (size < 0)
            {
                BoundingBox box = result.BoundsOrThrow(optimal: false);
                size = box.Minimum.DistanceTo(box.Maximum);
            }
            CrossingFrom from = inherited.Of(fault, size);
            if (fault.Proved)
            {
                if (worst.Outcome != CheckOutcome.Failed || from < worst.From)
                {
                    worst = new CrossingFaces.Found(CheckOutcome.Failed, FigureBasis.AtLeast, "", fault.Face, fault.Through, fault.At, true, from);
                }
                if (from == CrossingFrom.Operation)
                {
                    break;
                }
            }
            else if (worst.Outcome == CheckOutcome.Passed && from != CrossingFrom.Input)
            {
                worst = new CrossingFaces.Found(CheckOutcome.Undecided, null,
                    $"two of its faces seem to go through each other along part of an edge near {LocalFrame.Said(fault.At, "G6")}", default, default, default);
            }
        }
        return worst;
    }

    private static bool HasSurface(Shape shape)
    {
        for (var faces = new Explorer(shape, ShapeKind.Face); faces.More(); faces.Next())
        {
            if (Tool.Surface((Face)faces.Current()) is not null)
            {
                return true;
            }
        }
        return false;
    }

    /// <summary>What the general check of the tolerance says of a result, made from the input: null where it passes.</summary>
    internal static Diagnostic? GrownTolerance(Shape result, Shape input) => Tolerance(result, [input], Validity.LargestTolerance(result)).Diagnostic;

    // The loosest edge or corner against the size and the inputs'. The size and the inputs are only measured for a loose one
    private static GeneralCheck Tolerance(Shape result, Shape[] inputs, double loosest)
    {
        bool any = false;
        for (var edges = new Explorer(result, ShapeKind.Edge, ShapeKind.Face); edges.More(); edges.Next())
        {
            any = true;
            loosest = Math.Max(loosest, Tool.Tolerance((Edge)edges.Current()));
        }
        GeneralCheck passed = new(DiagnosticCode.ToleranceGrown, CheckOutcome.Passed, FigureBasis.Exact, "");
        if (!any && !new Explorer(result, ShapeKind.Edge).More())
        {
            return NotRun(DiagnosticCode.ToleranceGrown, "it has no edges");
        }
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
