// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Booleans.Api;
using Kerf.Healing;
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
        bool tip = TurnedSeams.TipOnOther(arguments, tools, options?.FuzzyTolerance ?? 0);
        foreach (var way in tip ? TurnedSeams.Ways.AsSpan(0, TurnedSeams.WaysAtATip) : TurnedSeams.Ways)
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

    // The least volume wrong that counts, of the smallest input's: what the check itself calls wrong of a body that size
    private const double LeastWrong = 1e-4;

    // The volume wrong past which a result isn't given: this much of what the operation shares between the two sides, or, where
    // that is much, of the smallest input
    private const double WrongOfShared = 1e-3, WrongOfSmallest = 1e-2;

    // A result that passed the check with an edge or a vertex whose tolerance the Boolean grew past 300 times its inputs' and past a
    // thousandth of the smallest input's size, or of a face's beside it, is asked about at points round it (decisions 87403 and
    // 87407): the check asks nothing within a tolerance of the result's boundary, so it can't see what such an edge or vertex
    // hides. A ball whose pole was 5e-5 from the seam of a tube was cut from it along an edge of 0.39, 8% of what it takes missing,
    // and a cone's tip in a ring was lost whole under a vertex of 1.98. Where the points say so, the Boolean is made again with the
    // inputs' poles and seams moved, or its tools in turn, and that one is given where it's proved right without the growth;
    // where none is, it is invalid, which the caller refuses. Null where the result is as tight as it should be, or the points say
    // nothing against it: a right result isn't made again. One wrong by little beside what the operation does stands, and is a
    // failure carrying the warning that says by how much (KeptSaying). Only the tolerances are read of an ordinary result
    private static Result<ShapeWithHistory<Shape>>? Tighter(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result,
                                                 BooleanOptions? options, CancellationToken cancellationToken)
    {
        if (LooseSpots(arguments, tools, result) is not { Count: > 0 } spots)
        {
            return null;
        }
        double wrong = HiddenVolume(rule, arguments, tools, result, spots, options, cancellationToken, out bool counts, out bool sure);
        if (wrong == 0)
        {
            return null;
        }
        if (!counts)
        {
            return Kept($"The Boolean's result is wrong by a volume of about {wrong:G1}, beside an edge or a vertex whose tolerance grew to {spots[0].Tolerance:G3} where the inputs cross. That is little beside what the operation changes, so the result is given.");
        }
        return WithSpheresTurned(rule, arguments, tools, options, cancellationToken, first: result, reach: TurnedSpheres.Nearby)
               // Where only a gap is in doubt, and nothing says the result is wrong, one other way is the bound: more took minutes
               ?? (sure ? WithSeamsTurned(rule, arguments, tools, options, cancellationToken) ?? InTurn(rule, arguments, tools, options, cancellationToken) : null)
               ?? (sure ? Result<ShapeWithHistory<Shape>>.Invalid(new ShapeWithHistory<Shape>(result, ShapeHistory.Empty), HiddenByTolerance)
                   : Kept($"The Boolean's result may be wrong by a volume of up to about {wrong:G1}: its faces leave a gap that size beside an edge or a vertex whose tolerance grew to {spots[0].Tolerance:G3} where the inputs cross, and nothing else measured it."));

        static Result<ShapeWithHistory<Shape>> Kept(FormattableString said) =>
            Result<ShapeWithHistory<Shape>>.Failure(Failure, [Diagnostic.Warning(BooleanDiagnostics.ToleranceGrown, FormattableString.Invariant(said))]);
    }

    // The warning with which Tighter leaves a result standing, or null where it made another, refused it or failed
    private static Diagnostic? KeptSaying(Result<ShapeWithHistory<Shape>> tight) =>
        tight.IsFailure && !tight.TryGetInvalid(out _) ? tight.Diagnostics.FirstOrDefault(static d => d.Code == BooleanDiagnostics.ToleranceGrown) : null;

    // The volume a loose result is wrong by, as points say, and whether it is too much to give. They are classified in a copy of
    // it with no tolerance past the slack, as one within the tolerance of a vertex is on the boundary: all the cone's tip took lay
    // so near the vertex of 1.98. Unlike a proof, this needs no side's solids to lie clear of each other: a cone inside two rods
    // that overlap was kept beside them, its vertex 9.75 loose (decision 87406)
    private static double HiddenVolume(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result, List<PointProof.Spot> spots,
                                       BooleanOptions? options, CancellationToken cancellationToken, out bool counts, out bool sure)
    {
        double a = arguments.Sum(BooleanVolumes.VolumeOf), b = tools.Sum(BooleanVolumes.VolumeOf), made = BooleanVolumes.VolumeOf(result);
        double smallest = arguments.Concat(tools).Min(static s => Math.Abs(BooleanVolumes.VolumeOf(s)));
        double shared = Math.Abs(rule switch { BooleanKind.Intersect => made, BooleanKind.Fuse => a + b - made, _ => a - made });
        double least = LeastWrong * smallest, most = Math.Max(least, Math.Min(WrongOfShared * shared, WrongOfSmallest * smallest));
        (counts, sure) = (false, true);
        if (!(least > 0) || !double.IsFinite(most))
        {
            return 0;
        }
        // A gap whose filling is large enough to count may be filled rightly or not, which the other Boolean's volume tells
        double filled = Filled(result, spots[0].Center, out double given), apart = 0;
        if (filled >= least)
        {
            double expected = Expected(rule, arguments, tools, options, cancellationToken, out sure);
            apart = double.IsNaN(expected) ? filled : Math.Abs(given - expected);
            if (apart >= most)
            {
                counts = true;
                return apart;
            }
            sure = true;
        }
        var copies = new Kerf.Engine.Construction.Api.Copy(result, false);
        Shape tight = copies.InternalModifiedShape(result);
        double slack = LooseOfSize * Smallest(arguments.Concat(tools));
        new Kerf.Engine.Healing.Fixes.ShapeToleranceFixer().LimitTolerance(tight, 0, Math.Min(slack, spots.Min(static s => s.Slack)));
        double wrong = PointProof.WrongVolume(rule, arguments, tools, tight, slack, spots, least, most);
        counts = wrong >= most;
        return Math.Max(wrong, apart >= least ? apart : 0);
    }

    // The volume a Boolean should have by the other one of the same inputs, made once: a cut's or a union's by their common, a
    // common's by the cut; NaN where that isn't valid and right by the check, or a side's solids may overlap. Tight is whether that
    // other is as tight as it should be, so that where the two disagree it is the one to believe
    private static double Expected(BooleanKind rule, IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, BooleanOptions? options, CancellationToken cancellationToken, out bool tight)
    {
        tight = false;
        if (!PointProof.Covers(arguments, tools))
        {
            return double.NaN;
        }
        BooleanOperation other = rule == BooleanKind.Intersect ? new EngineCut() : new Common();
        other.SetTools(List(tools, nameof(tools)));
        if (!Run((BuilderAlgo)other, arguments, (options ?? BooleanOptions.Default) with { CheckResult = false }, null, cancellationToken).TryGetValue(out ShapeWithHistory<Shape>? made)
            || made is null || !made.Shape.Children.Any() || !made.Shape.Validate().IsValid
            || BooleanVolumes.Check(rule == BooleanKind.Intersect ? BooleanKind.Cut : BooleanKind.Intersect, arguments, tools, made.Shape, options?.FuzzyTolerance ?? 0) is not null)
        {
            return double.NaN;
        }
        tight = !IsLoose(arguments, tools, made.Shape);
        double o = made.Shape.IntegrateVolume(Finely).TryGetValue(out double measured) ? measured : double.NaN;
        double a = arguments.Sum(static s => MeasureOperations.VolumeOrNaN(s, Finely));
        return rule == BooleanKind.Fuse ? a + tools.Sum(static s => MeasureOperations.VolumeOrNaN(s, Finely)) - o : a - o;
    }

    // The precision the volume is measured to for how far a result is from closed, and the part of the volume that is noise there
    private static readonly MassOptions Finely = new() { Tolerance = 1e-9 };
    private const double Noise = 1e-9;

    // How much of the volume a result gives is what fills the gaps its faces leave at its loosest place (decision 87407): the
    // faces' own volume about a point there leaves the gaps out, and the public measure closes them across the edges' tolerance
    // (decision 3407), rightly for most. The points see nothing of it: the ball of 0.46 cut from a tube on a plate of 600 was
    // right at all of them but 0.0004, and its volume 0.07 out of the 0.19 it takes
    private static double Filled(Shape result, Kerf.Geometry.Point3D at, out double given)
    {
        if (!result.IntegrateVolume(Finely).TryGetValue(out given))
        {
            return 0;
        }
        var builder = new Kerf.Engine.Topology.Brep.BrepBuilder();
        var about = new Compound();
        builder.MakeCompound(ref about);
        builder.Add(about, result.Moved(new Placement(Kerf.Geometry.Transform3D.Translation(new Kerf.Geometry.Vector3D(-at.X, -at.Y, -at.Z)))));
        double apart = Math.Abs(MeasureOperations.VolumeOrNaN(about, Finely) - given);
        return apart > Noise * Math.Abs(given) ? apart : 0;
    }

    private static Diagnostic HiddenByTolerance => Diagnostic.Error(DiagnosticCode.InvalidResult,
        "The Boolean's result is wrong: points clear of the inputs' faces are in it where they shouldn't be, or aren't where they should, by an edge or a vertex whose tolerance grew so large that it hid where the inputs cross. Moving one of them a little may help.");

    // The size of the smallest of some shapes, by their boxes
    private static double Smallest(IEnumerable<Shape> shapes) =>
        shapes.Min(static s => s.BoundsOrThrow(optimal: false) is { IsEmpty: false } box ? box.Minimum.DistanceTo(box.Maximum) : 0);

    // Whether a result has such an edge or vertex
    private static bool IsLoose(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result) => LooseSpots(arguments, tools, result).Count > 0;

    // The most places asked about, and the most along one edge
    private const int MostSpots = 64, AlongEdge = 8;

    // The least a place's slack may be, of its tolerance: a curve fitted to a section is off it by some of that
    private const double SlackOfTolerance = 0.02;

    // The places of a result that a tolerance may hide a part of it at, the loosest first. How loose is too loose is by the size
    // of what the tolerance could hide, the smallest input's or that of a face beside the edge or vertex, never the result's: a ball of 0.46 cut
    // from a tube 1000 high lost 60% of what it takes under an edge of 0.12, a ten-thousandth of the tube's size (decision 87407)
    private static List<PointProof.Spot> LooseSpots(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, Shape result)
    {
        var spots = new List<PointProof.Spot>();
        if (result.IsDefault || !result.Children.Any())
        {
            return spots;
        }
        double largest = Math.Max(EdgesTolerance(result), Vertices(result)), least = Approximated * Kerf.Geometry.Tolerances.Linear;
        if (largest <= least || largest <= (least = Math.Max(least, Approximated * BooleanVolumes.LargestTolerance(arguments, tools, null))))
        {
            return spots;
        }
        double smallest = Smallest(arguments.Concat(tools).Append(result));
        var sizes = new Dictionary<Shape, (double Tolerance, double Size)>(Kerf.Engine.Topology.ShapeHasher.Instance);
        foreach (Face face in result.SubShapes<Face>())
        {
            double size = double.NaN;
            foreach (Shape part in face.SubShapes<Edge>().Select(static e => (Shape)e).Concat(face.SubShapes<Vertex>().Select(static v => (Shape)v)))
            {
                double tolerance = part.Type == ShapeKind.Edge ? Kerf.Engine.Topology.Brep.Tool.Tolerance(Kerf.Engine.Topology.ShapeCasts.Edge(part))
                    : Kerf.Engine.Topology.Brep.Tool.Tolerance(Kerf.Engine.Topology.ShapeCasts.Vertex(part));
                if (tolerance <= least)
                {
                    continue;
                }
                if (double.IsNaN(size))
                {
                    size = Smallest([face]);
                }
                sizes[part] = (tolerance, Math.Min(size, sizes.TryGetValue(part, out var known) ? known.Size : smallest));
            }
        }
        foreach ((Shape part, (double tolerance, double size)) in sizes.Where(static p => p.Value.Tolerance > LooseOfSize * p.Value.Size).OrderByDescending(static p => p.Value.Tolerance))
        {
            double slack = Math.Max(LooseOfSize * size, SlackOfTolerance * tolerance);
            if (part.Type == ShapeKind.Vertex)
            {
                spots.Add(new(Kerf.Engine.Topology.Brep.Tool.Pnt(Kerf.Engine.Topology.ShapeCasts.Vertex(part)), tolerance, slack, 4 * Math.PI / 3 * tolerance * tolerance * tolerance));
                continue;
            }
            Edge edge = Kerf.Engine.Topology.ShapeCasts.Edge(part);
            if (Kerf.Engine.Topology.Brep.Tool.Degenerated(edge) || Kerf.Engine.Topology.Brep.Tool.Curve(edge, out double start, out double end) is not { } curve)
            {
                continue;
            }
            Kerf.Geometry.Point3D[] on = [.. Enumerable.Range(0, 2 * AlongEdge + 1).Select(i => curve.Value(start + (end - start) * i / (2 * AlongEdge)))];
            double length = on.Zip(on.Skip(1), static (a, b) => a.DistanceTo(b)).Sum();
            int along = length < 2 * tolerance ? 1 : length < 8 * tolerance ? AlongEdge / 2 : AlongEdge;
            for (int i = 0; i < along; i++)
            {
                spots.Add(new(on[(2 * i + 1) * AlongEdge / along], tolerance, slack, Math.PI * tolerance * tolerance * length / along));
            }
        }
        return spots.Count > MostSpots ? spots[..MostSpots] : spots;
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
