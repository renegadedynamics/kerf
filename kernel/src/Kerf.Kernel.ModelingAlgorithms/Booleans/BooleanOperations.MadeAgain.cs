// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Measurement;
using Kerf.Topology;
using EngineCut = Kerf.Engine.Booleans.Api.Cut;
using EngineFuse = Kerf.Engine.Booleans.Api.Fuse;

namespace Kerf.Booleans;

// The last ways of making again a Boolean proved wrong: its tools one after another, and its inputs' seams moved (decisions
// 87401 to 87403)
public static partial class BooleanOperations
{
    // A Boolean of several tools made with half of them, then with the other half on what that made, each a checked Boolean of its
    // own, made again its own ways where it is wrong: a crossing lost with one tool then costs only that tool's Boolean the other
    // ways, not all of them at once (decision 87402). Halves, not one by one, so that a hundred tools with one bad among them
    // cost seven failures. A common keeps what lies in any of its tools, so it isn't made of parts
    private static Result<ShapeWithHistory<Shape>>? InTurn(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools,
                                                BooleanOptions? options, CancellationToken cancellationToken)
    {
        if (rule == BooleanKind.Intersect || tools.Count < 2)
        {
            return null;
        }
        options = (options ?? BooleanOptions.Default) with { Simplify = false, CheckResult = true };
        int half = (tools.Count + 1) / 2;
        Result<ShapeWithHistory<Shape>> first = Part(arguments, [.. tools.Take(half)]);
        if (!first.TryGetValue(out ShapeWithHistory<Shape>? begun) || begun is null || !begun.Shape.Children.Any())
        {
            return null;
        }
        Result<ShapeWithHistory<Shape>> second = Part([begun.Shape], [.. tools.Skip(half)]);
        if (!second.TryGetValue(out ShapeWithHistory<Shape>? ended) || ended is null || !ended.Shape.Children.Any()
            || BooleanVolumes.CheckAgain(rule, arguments, tools, ended.Shape, options.FuzzyTolerance) is not null
            || Unproved(rule, arguments, tools, ended.Shape))
        {
            return null;
        }
        return Result<ShapeWithHistory<Shape>>.Success(new ShapeWithHistory<Shape>(ended.Shape, begun.History.Then(ended.History)),
            [.. first.Diagnostics, .. second.Diagnostics,
             Diagnostic.Warning(BooleanDiagnostics.RetriedOneAfterAnother, "The first attempt at this Boolean was wrong, and this one was made with its tools one group after another.")]);

        Result<ShapeWithHistory<Shape>> Part(IReadOnlyList<Shape> on, IReadOnlyList<Shape> with) =>
            RunSolids(rule == BooleanKind.Fuse ? new EngineFuse() : new EngineCut(), on, with, options, null, cancellationToken);
    }

    // A Boolean made with the seams of the inputs' curved faces, and the poles of their spheres, away from the other side, in one
    // place and then another (decision 87401). As with the spheres of decision 86703, the Boolean it is compared with has the
    // same crossings, so it is kept only on a proof by points of these very inputs
    private static Result<ShapeWithHistory<Shape>>? WithSeamsTurned(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools,
                                                         BooleanOptions? options, CancellationToken cancellationToken)
    {
        if (!PointProof.Covers(arguments, tools))
        {
            return null;
        }
        // The input a way leaves alone has a seam to leave, or the way is the first again
        bool seamed = arguments.Any(TurnedSeams.HasSeams) && tools.Any(TurnedSeams.HasSeams);
        foreach (var way in TurnedSeams.Ways)
        {
            if (!seamed && way.Arguments != way.Tools)
            {
                continue;
            }
            var seamsTurned = TurnedSeams.TurnAnywhere(arguments, tools, options?.FuzzyTolerance ?? 0, way, out Diagnostic? fault);
            if (fault is not null)
            {
                return Result<ShapeWithHistory<Shape>>.Failure(fault);
            }
            // Nothing near the crossing to move that way; another may have
            if (seamsTurned is not { } turned)
            {
                continue;
            }
            if (MadeTurned(rule, arguments, tools, turned, options, cancellationToken, null, null, proved: true, SeamsTurned, out bool tooThin) is { } made)
            {
                return made;
            }
            // Right at every point asked, and the parts too thin to ask enough: no other way would be proved
            if (tooThin)
            {
                return null;
            }
        }
        return null;
    }

    // How large a part of a result's size the tolerance of one of its edges or vertices may be before the result is made again,
    // though it passed the check (decision 87403)
    private const double LooseOfSize = 1e-3;

    // A result that passed the check with an edge or a vertex whose tolerance the Boolean grew past 300 times its inputs' and past a
    // thousandth of its size is made again with the inputs' poles and seams moved, and that one is given where it's proved right
    // without the growth (decision 87403): the check asks nothing within a tolerance of the result's boundary, so it can't see
    // what such an edge or vertex hides. A ball whose pole was 5e-5 from the seam of a tube was cut from it along an edge of 0.39,
    // 8% of what it takes missing, and a cone's tip in a ring was lost whole under a vertex of 1.98. Null where the result is as tight as it
    // should be, or nothing better was made; invalid where nothing was and points say it is wrong, which the caller refuses. Only the tolerances are read of an ordinary result
    private static Result<ShapeWithHistory<Shape>>? Tighter(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result,
                                                 BooleanOptions? options, CancellationToken cancellationToken) =>
        !IsLoose(arguments, tools, result) ? null
        : WithSpheresTurned(rule, arguments, tools, options, cancellationToken, first: result, reach: TurnedSpheres.Nearby)
          ?? WithSeamsTurned(rule, arguments, tools, options, cancellationToken)
          ?? (Hides(rule, arguments, tools, result, LooseOfSize * Smallest(arguments.Concat(tools)))
              ? InTurn(rule, arguments, tools, options, cancellationToken) ?? Result<ShapeWithHistory<Shape>>.Invalid(new ShapeWithHistory<Shape>(result, ShapeHistory.Empty), HiddenByTolerance) : (Result<ShapeWithHistory<Shape>>?)null);

    // Whether points say a loose result is wrong. They are classified in a copy of it with no tolerance past the slack, as one within
    // the tolerance of a vertex is on the boundary: all the cone's tip took lay so near the vertex of 1.98. Unlike a proof, this needs no side's solids to
    // lie clear of each other: a cone inside two rods that overlap was kept beside them, its vertex 9.75 loose (decision 87406)
    private static bool Hides(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result, double slack)
    {
        var copies = new Kerf.Engine.Construction.Api.Copy(result, false);
        Shape tight = copies.InternalModifiedShape(result);
        new Kerf.Engine.Healing.Fixes.ShapeToleranceFixer().LimitTolerance(tight, 0, slack);
        return PointProof.Contradicted(rule, arguments, tools, tight, slack);
    }

    private static Diagnostic HiddenByTolerance => Diagnostic.Error(DiagnosticCode.InvalidResult,
        "The Boolean's result is wrong: points clear of the inputs' faces are in it where they shouldn't be, or aren't where they should, by an edge or a vertex whose tolerance grew so large that it hid where the inputs cross. Moving one of them a little may help.");

    // The size of the smallest of some shapes, by their boxes
    private static double Smallest(IEnumerable<Shape> shapes) =>
        shapes.Min(static s => s.BoundsOrThrow(optimal: false) is { IsEmpty: false } box ? box.Minimum.DistanceTo(box.Maximum) : 0);

    private static bool IsLoose(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result)
    {
        if (result.IsDefault || !result.Children.Any())
        {
            return false;
        }
        double largest = Math.Max(EdgesTolerance(result), Vertices(result));
        if (largest <= Approximated * Kerf.Geometry.Tolerances.Linear || largest <= Approximated * BooleanVolumes.LargestTolerance(arguments, tools, null))
        {
            return false;
        }
        Kerf.Geometry.BoundingBox box = result.BoundsOrThrow(optimal: false);
        return !box.IsEmpty && largest > LooseOfSize * box.Minimum.DistanceTo(box.Maximum);
    }

    // Whether a result proved by points still has an edge or a vertex too loose to keep: past 300 times its inputs' tolerance and a
    // thousandth of the smallest input's size, never looser than IsLoose allows a first attempt's (decision 87403). The strict limit
    // of the ways nothing proves, 300 times alone, refused a ball in a bar's side, right to 1e-6, for sections fitted to 4.2e-5
    private static bool TooLoose(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result)
    {
        double largest = Math.Max(EdgesTolerance(result), Vertices(result));
        return largest > Approximated * Math.Max(Kerf.Geometry.Tolerances.Linear, BooleanVolumes.LargestTolerance(arguments, tools, null))
               && largest > LooseOfSize * Smallest(arguments.Concat(tools).Append(result));
    }

    private static readonly Diagnostic SeamsTurned =
        Diagnostic.Warning(BooleanDiagnostics.RetriedWithSeamsTurned, "This Boolean was made with the seams of its inputs' curved faces moved, away from where the inputs cross: made as given, it was wrong. Those faces have new seams, so edges and vertices on them differ from the inputs': an edge may be split where a new seam crosses it.");
}
