// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Engine.Foundation;
using Kerf.Engine.Measurement.Distance;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;
using BooleanVolumes = Kerf.Booleans.BooleanVolumes;
using EngineCommon = Kerf.Engine.Booleans.Api.Common;
using EngineCut = Kerf.Engine.Booleans.Api.Cut;
using EngineFuse = Kerf.Engine.Booleans.Api.Fuse;

namespace Kerf.Fillets;

// Features the round or chamfer reaches (lane PIN; decisions 86101 and 86102; GitHub issue 219). A feature is what stands on a face
// or is sunk in it inside its outline: the faces that hang on one or more inner wires of the shape's other faces, a pin, a boss, a
// pocket, a hole from face to face. ChFi3d's reconstruction drops an inner wire that lies where the blend took its face away, and with it
// everything that hangs on the wire (BOPReconstruction.SplitFace and KeptWholeFaces, as OCCT's builder does): a pin on a top whose
// whole rim is rounded was gone from a valid result. The answer is held here to the blend of the part without the feature, which
// is exact to make: the wire off its face and the feature's faces off the shell.
//  - Something sunk in a part whose edges are all convex, or standing on one whose edges are all concave, and the blend commute: material
//    taken by both, or added by both, whichever is first. The part's blend with the feature cut from it, or added to it, is the answer.
//  - Anything else stands only where its foot is wholly on what the blend left of its face. Where it isn't, there's no answer: a
//    failure that says so, with the size that keeps clear of it where the geometry gives it.
internal static partial class FilletLimits
{
    /// <summary>What the fillet or chamfer is, for <see cref="WithFeatures"/>: how to build it on the shape without the features,
    /// and how to check a result built here.</summary>
    /// <param name="Edges">The edges asked.</param>
    /// <param name="ReachesOf">Every edge of the shape blended, with how far its contacts can be (loosely).</param>
    /// <param name="Size">The one radius or length, if there's one on every edge and both faces.</param>
    /// <param name="Largest">The largest radius or length, for messages.</param>
    /// <param name="What">"fillet" or "chamfer".</param>
    /// <param name="OnPart">The blend on another shape with the same edges, some of its faces in others' places.</param>
    /// <param name="Finish">An outcome made here through the operation's own checks.</param>
    internal sealed record Asked(Edge[] Edges, Kind ReachesOf, double? Size, double Largest, string What,
                                 Func<Shape, Func<Face, Face>, Result<ShapeWithHistory<Shape>>> OnPart,
                                 Func<EngineOutcome, Result<ShapeWithHistory<Shape>>> Finish)
    {
        private IReadOnlyList<(Edge Edge, double Reach)>? _reaches;

        // Worked out where first wanted, inside WithFeatures' own checks: it measures, and can fail
        public IReadOnlyList<(Edge Edge, double Reach)> Reaches => _reaches ??= ReachesOf.Reaches();
    }

    /// <summary>A fillet's or a chamfer's edges and options, for how far its contacts reach.</summary>
    internal abstract record Kind(Shape Shape)
    {
        public abstract IReadOnlyList<(Edge Edge, double Reach)> Reaches();
    }

    internal sealed record RoundKind(Shape Shape, EdgeFillet[] Edges, FilletOptions Options) : Kind(Shape)
    {
        public override IReadOnlyList<(Edge Edge, double Reach)> Reaches() => [.. FilletReaches(Shape, Edges, Options)];
    }

    internal sealed record ChamferKind(Shape Shape, EdgeChamfer[] Edges, ChamferOptions Options) : Kind(Shape)
    {
        public override IReadOnlyList<(Edge Edge, double Reach)> Reaches() => [.. ChamferReaches(Shape, Edges, Options)];
    }

    // A feature: the faces hanging on the feet, each foot an inner wire of a face that isn't the feature's
    private sealed record Feature(HashSet<Shape> Faces, List<(Face Support, Wire Foot)> Feet)
    {
        // The solid the feature adds (a boss) or leaves empty (a pocket or a hole), and its volume, positive for a boss
        public Shape Solid { get; set; }

        public double Volume { get; set; }

        // Both, as a tube standing over a hole, or a post out of a pocket: neither a solid to add nor one to cut
        public bool Mixed { get; set; }

        public bool Stands => Mixed || Volume > 0;

        public IEnumerable<Shape> FootEdges => Feet.SelectMany(static f => f.Foot.AllEdges()).Select(static e => (Shape)e);
    }

    // The times the features found reached are added to: what's reached on the part without the first ones is found with them
    private const int MostRounds = 4;

    // Faces that lie in one surface stay as they are, as the blend's own reconstruction leaves them
    private static readonly Kerf.Booleans.BooleanOptions AsItIs = new() { Simplify = false };

    // How near two volumes are that should be the same: the part's own rounding, and a hundredth of a per cent of the features', which
    // is as good as a small one's own volume is on a curved face
    private static double Near(double whole, IEnumerable<Feature> features) => 1e-7 * whole + 1e-4 * features.Sum(static f => Math.Abs(f.Volume));

    /// <summary>
    /// The result of a fillet or chamfer with the features beside its edges it reached held to the part's blend without them (decisions
    /// 86101 and 86102): as it is where it's right or nothing was reached, at the cost of looking up the faces with inner wires; the answer
    /// built from the part's blend where that is known and it differs, or the algorithm failed; else a failure naming the feature.
    /// </summary>
    // cut: the result is the blend's own region cut from the shape (RoundCut and its like), which goes with whatever is beside the edge:
    // where the part's blend with the features isn't known, held only to having left their own vertices where they were, or taken them away
    public static Result<ShapeWithHistory<Shape>> WithFeatures(Shape shape, Result<ShapeWithHistory<Shape>> done, Asked blend, bool cut)
    {
        // Out of work budget, or an edge that nothing was made of: neither is a feature's doing
        if (done.IsFailure && done.Diagnostics.Any(static d => d.Code == FilletDiagnostics.WorkLimitReached || d.Code == FilletDiagnostics.NotRounded))
        {
            return done;
        }
        // Measures made on the side, theirs to judge: an inexact fit under one isn't the result's to warn of. What is built here brings its
        // own operations' warnings
        using InexactFits.Scope fits = InexactFits.WatchIsolated();
        try
        {
            if (shape.AllFaces().Any(static f => InnerWires(f).Any()) && HeldToFeatures(shape, done, blend, cut) is { } held)
            {
                return held;
            }
            return done.IsSuccess && !cut && StoodAndGone(shape, done.Value, blend) is { } gone ? Result<ShapeWithHistory<Shape>>.Failure(gone) : done;
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            // A result that reached a feature and couldn't be checked isn't given
            return done.IsSuccess ? Result<ShapeWithHistory<Shape>>.Failure(Unchecked(blend)) : done;
        }
    }

    // Null where the result, or the failure, stands as it is
    private static Result<ShapeWithHistory<Shape>>? HeldToFeatures(Shape shape, Result<ShapeWithHistory<Shape>> done, Asked blend, bool cut)
    {
        var neighbours = new Neighbours(shape);
        List<Feature> features = done.IsSuccess ? Reached(shape, done.Value.Shape, neighbours, blend) : Near(shape, neighbours, blend);
        if (features.Count == 0)
        {
            return null;
        }
        double volume = BooleanVolumes.VolumeOf(shape);
        Shape plain = default;
        History history = new();
        ShapeWithHistory<Shape>? blended = null;
        ImmutableArray<Diagnostic> warnings = [];
        for (int round = 0; round < MostRounds; round++)
        {
            Cancellation.ThrowIfRequested();
            (plain, history, Dictionary<Shape, Face> bare) = Without(shape, features);

            // The feature's solid and the part without it make the part, or it isn't a feature this can take off
            double without = BooleanVolumes.VolumeOf(plain);
            if (!(Math.Abs(without + features.Sum(static f => f.Volume) - volume) <= Near(Math.Max(volume, without), features)))
            {
                break;
            }
            Result<ShapeWithHistory<Shape>> made = blend.OnPart(plain, f => bare.TryGetValue(f, out Face face) ? ShapeCasts.Face(face.Oriented(f.Orientation)) : f);
            if (!made.IsSuccess)
            {
                break;
            }
            List<Feature> more = Reached(plain, made.Value.Shape, new Neighbours(plain), blend);
            if (more.Count == 0)
            {
                blended = made.Value;
                warnings = [.. made.Diagnostics.Where(static d => !d.IsError)];
                history.Merge(blended.History.ToEngine(), keepsMakers: true);
                break;
            }

            // As the part itself has them: a face that lost a foot is another face here
            var feet = new HashSet<Shape>(more.SelectMany(static f => f.FootEdges), ShapeHasher.Instance);
            List<Feature> found = AllFeatures(shape, neighbours, blend, (_, foot) => foot.AllEdges().Any(e => feet.Contains(e)));
            int before = features.Count;
            features.AddRange(found.Where(f => !features.Any(g => g.Faces.Overlaps(f.Faces))));
            if (features.Count == before)
            {
                break;
            }
        }
        if (blended is null)
        {
            // No blend of the part without them: a failure is the blend's own; a result stands while it still has the features
            return done.IsFailure || Kept(features, done.Value.Shape) || (cut && LeftOrTaken(features, done.Value.Shape)) ? (Result<ShapeWithHistory<Shape>>?)null : Result<ShapeWithHistory<Shape>>.Failure(Reaches(shape, features, blend));
        }

        MarkMixed(plain, features, volume);
        (Shape Shape, History History)? right = Joined(blended.Shape, history, features, Ways(neighbours, blend), out List<Feature> blocked, out Shape? partly, out List<Diagnostic> kept);
        if (right is { } answer)
        {
            if (done.IsSuccess && Agrees(answer.Shape, done.Value.Shape, features))
            {
                return null;
            }
            Shape built = answer.Shape;
            Result<ShapeWithHistory<Shape>> finished = blend.Finish(new EngineOutcome(true, () => built, answer.History, Warnings: [.. warnings, .. kept]));
            if (finished.IsSuccess)
            {
                return finished;
            }
        }
        else if (cut && done.IsSuccess && LeftOrTaken(features, done.Value.Shape))
        {
            return null;
        }
        else if (done.IsSuccess && partly is { } rest && Kept(features, done.Value.Shape))
        {
            // Material standing beside a convex edge, or a pocket beside a concave one, that the algorithm's ball came to rest against:
            // its blend against it stands, as before (decision 3186), while no more is off the part's blend than the edge's
            // whole round over as much of it as the feature's foot is round: about half as much again as its width for a pin beside
            // the edge, all of it for a boss the edge goes round
            double expected = BooleanVolumes.VolumeOf(rest) + blocked.Sum(static f => f.Volume);
            double change = Math.Abs(BooleanVolumes.VolumeOf(blended.Shape) - BooleanVolumes.VolumeOf(plain));
            double length = blend.Reaches.Sum(static r => Kerf.Measurement.MeasureOperations.IntegrateLengthOrThrow(r.Edge));
            double wide = Math.Min(length, blocked.Sum(static f => f.Feet.Max(static x => x.Foot.AllEdges().Sum(static e => Kerf.Measurement.MeasureOperations.IntegrateLengthOrThrow(e)))));
            if (Math.Abs(BooleanVolumes.VolumeOf(done.Value.Shape) - expected) <= change * wide / length + 1e-7 * volume)
            {
                return null;
            }
        }
        Diagnostic reaches = Reaches(shape, blocked.Count > 0 ? blocked : features, blend);

        // One the size only just touches, or not even that, isn't in its way: the algorithm's own failure says more
        if (done.IsFailure && blend.Size is { } asked && reaches.TryGetValue(DiagnosticValue.Limit, out double clear) && clear >= asked * (1 - 1e-9))
        {
            return null;
        }
        return Result<ShapeWithHistory<Shape>>.Failure([reaches, .. done.IsFailure ? done.Diagnostics : []]);
    }

    // Whether every vertex of the features off their feet is on the result's boundary, or for a hollow outside the result, taken away
    private static bool LeftOrTaken(List<Feature> features, Shape made)
    {
        var classifier = new Kerf.Engine.Classification.SolidClassifier(made);
        return features.All(f => OffFeet([f]).All(v => State(classifier, v) is var state && (state == Containment.On || (!f.Stands && state == Containment.Out))));
    }

    /// <summary>
    /// A failure where a face that stood on a face beside the edges is gone from the result and from the space it was in, though it isn't
    /// beside an edge blended itself: what the features on inner wires don't cover, as a pin whose foot crosses a cylinder's seam, or a
    /// step (decision 86102). Material standing on a face is never in what a round takes from under that face. Null where nothing was removed,
    /// at the cost of a lookup a face.
    /// </summary>
    private static Diagnostic? StoodAndGone(Shape shape, ShapeWithHistory<Shape> made, Asked blend)
    {
        var left = new HashSet<Shape>(made.Shape.AllFaces().Select(static f => (Shape)f), ShapeHasher.Instance);
        List<Face> gone = [.. shape.AllFaces().Where(f => !left.Contains(f) && made.History.IsRemoved(f))];
        if (gone.Count == 0)
        {
            return null;
        }
        var neighbours = new Neighbours(shape);
        var beside = new HashSet<Shape>(blend.Reaches.SelectMany(r => neighbours.Faces(r.Edge)).Select(static f => (Shape)f), ShapeHasher.Instance);
        Kerf.Engine.Classification.SolidClassifier? classifier = null;
        foreach (Face face in gone.Where(f => !beside.Contains(f)))
        {
            Edge[] feet = [.. face.AllEdges().Where(e => neighbours.Faces(e).Any(f => beside.Contains(f)) && Turn(neighbours, e) == 1)];
            if (feet.Length == 0)
            {
                continue;
            }
            var foot = new HashSet<Shape>(feet.SelectMany(static e => e.AllVertices()).Select(static v => (Shape)v), ShapeHasher.Instance);
            classifier ??= new Kerf.Engine.Classification.SolidClassifier(made.Shape);
            if (face.AllVertices().Any(v => !foot.Contains(v) && State(classifier, v) == Containment.Out))
            {
                Point3D at = Tool.Pnt(feet[0].AllVertices()[0]);
                return Diagnostic.Error(FilletDiagnostics.ReachesFeature,
                    $"{Start(blend)}: the one standing on it at {At(at)} would be left with part or all of its foot gone. A smaller {SizeName(blend)} may keep clear of it.")
                    .WithShapes([.. blend.Edges.Select(static e => (Shape)e), face]);
            }
        }
        return null;
    }

    private static string SizeName(Asked blend) => blend.What == "fillet" ? "radius" : "length";

    private static string Start(Asked blend) =>
        $"The {blend.What} with a {SizeName(blend)} of {blend.Largest:G6} on {Edges(blend.Edges)} reaches a feature on a face beside {(blend.Edges.Length == 1 ? "the edge" : "them")}";

    // To six places, as the edges' own points are: a circle's start is often a rounding off nought
    private static string At(in Point3D p) => $"({Math.Round(p.X, 6) + 0.0:G6}, {Math.Round(p.Y, 6) + 0.0:G6}, {Math.Round(p.Z, 6) + 0.0:G6})";

    // The part's blend with the features put back: null where one stands or is sunk where no answer is known (blocked), with the blend
    // and the features that go with it whatever their place (partly)
    private static (Shape Shape, History History)? Joined(Shape blended, History history, List<Feature> features, int way, out List<Feature> blocked, out Shape? partly,
                                                             out List<Diagnostic> kept)
    {
        kept = [];
        // Pockets go with convex edges and bosses with concave ones, whatever the order
        Feature[] commuting = [.. features.Where(f => !f.Mixed && way != 0 && f.Stands == way > 0)];
        Feature[] others = [.. features.Where(f => !commuting.Contains(f))];
        blocked = [];
        partly = null;
        foreach (Feature feature in others)
        {
            if (feature.Mixed || !Clear(blended, feature))
            {
                blocked.Add(feature);
            }
        }
        Shape result = blended;
        foreach ((Feature[] some, bool stands) in new[] { (commuting, way > 0), (others.Where(static f => !f.Stands).ToArray(), false), (others.Where(static f => f.Stands).ToArray(), true) })
        {
            Feature[] now = [.. some.Except(blocked)];
            if (now.Length == 0)
            {
                continue;
            }
            // The Boolean with its own checks of its volumes: the algorithm alone, given a pocket whose mouth touches the blend's
            // border, cut the pocket's whole solid out, past the blend too, and had the same wrong solid in common with the part
            Shape[] solids = [.. now.Select(static f => f.Solid)];
            Result<ShapeWithHistory<Shape>> joined = stands
                ? Kerf.Booleans.BooleanOperations.Fuse([result], solids, AsItIs)
                : Kerf.Booleans.BooleanOperations.Cut([result], solids, AsItIs);
            if (!joined.TryGetValue(out ShapeWithHistory<Shape>? made) || made.Shape.AllSolids().Length != blended.AllSolids().Length)
            {
                return null;
            }
            kept.AddRange(joined.Diagnostics.Where(static d => d.Severity == Severity.Warning));
            result = made.Shape.AllSolids().Length == 1 ? made.Shape.AllSolids()[0] : made.Shape;
            history.Merge(made.History.ToEngine(), keepsMakers: true);
        }
        partly = result;
        return blocked.Count == 0 ? (result, history) : null;
    }

    // Which of the features aren't a solid that added to the part without them, or cut from it, gives the part back: together first, one
    // Boolean each way, and each alone only where that fails
    private static void MarkMixed(Shape plain, List<Feature> features, double volume)
    {
        if (!GivesBack(features, volume))
        {
            double without = BooleanVolumes.VolumeOf(plain);
            foreach (Feature feature in features)
            {
                feature.Mixed = !GivesBack([feature], without + feature.Volume);
            }
        }

        bool GivesBack(List<Feature> some, double whole)
        {
            Shape result = plain;
            foreach (bool stands in new[] { false, true })
            {
                Shape[] solids = [.. some.Where(f => f.Volume > 0 == stands).Select(static f => f.Solid)];
                if (solids.Length > 0)
                {
                    if (Boolean(stands ? new EngineFuse() : new EngineCut(), result, solids, out _) is not { } made)
                    {
                        return false;
                    }
                    result = made;
                }
            }
            if (!(Math.Abs(BooleanVolumes.VolumeOf(result) - whole) <= Near(Math.Max(whole, BooleanVolumes.VolumeOf(plain)), some)))
            {
                return false;
            }
            var on = new Kerf.Engine.Classification.SolidClassifier(result);
            return OffFeet(some).All(v => IsOn(on, v));
        }
    }

    // Whether the feature's feet are wholly on what the blend left of their faces: each foot's own face, the piece of the support
    // inside it, is in common with the blended part's faces over its whole area
    private static bool Clear(Shape blended, Feature feature)
    {
        foreach ((Face support, Wire foot) in feature.Feet)
        {
            Face cap = Cap(support, foot);
            var faces = new Compound();
            var builder = new BrepBuilder();
            builder.MakeCompound(ref faces);
            Surface? surface = Tool.Surface(support, out _);
            foreach (Face face in blended.AllFaces())
            {
                // What the blend left of the support: a face on its surface, or on one ChFi3d extended from it
                if (ReferenceEquals(Tool.Surface(face, out _), surface) || new FaceSurfaceAdaptor(face).GetType() == new FaceSurfaceAdaptor(support).GetType())
                {
                    builder.Add(faces, face);
                }
            }
            Shape? common = Boolean(new EngineCommon(), faces, [cap], out _);
            double area = Integral.Area(cap);
            if (common is null || !(Math.Abs(Integral.Area(common.Value) - area) <= 1e-6 * area))
            {
                return false;
            }
        }
        return true;
    }

    // Whether two results are the same as far as the features go: their volume, to well under the least feature's, and every
    // vertex of the features off their feet on both or neither
    private static bool Agrees(Shape right, Shape made, List<Feature> features)
    {
        double volume = BooleanVolumes.VolumeOf(right);
        double slack = Math.Max(1e-7 * volume, Math.Min(1e-6 * volume, 1e-2 * features.Min(static f => Math.Abs(f.Volume))));
        if (!(Math.Abs(BooleanVolumes.VolumeOf(made) - volume) <= slack))
        {
            return false;
        }
        var onRight = new Kerf.Engine.Classification.SolidClassifier(right);
        var onMade = new Kerf.Engine.Classification.SolidClassifier(made);
        return OffFeet(features).All(v => IsOn(onRight, v) == IsOn(onMade, v));
    }

    // Whether every vertex of the features off their feet is still on the result's boundary
    private static bool Kept(List<Feature> features, Shape made)
    {
        var on = new Kerf.Engine.Classification.SolidClassifier(made);
        return OffFeet(features).All(v => IsOn(on, v));
    }

    private static bool IsOn(Kerf.Engine.Classification.SolidClassifier classifier, Vertex vertex) => State(classifier, vertex) == Containment.On;

    private static Containment State(Kerf.Engine.Classification.SolidClassifier classifier, Vertex vertex)
    {
        classifier.Perform(Tool.Pnt(vertex), Math.Max(Tolerance, Tool.Tolerance(vertex)));
        return classifier.State();
    }

    private static IEnumerable<Vertex> OffFeet(List<Feature> features)
    {
        var seen = new HashSet<Shape>(ShapeHasher.Instance);
        foreach (Feature feature in features)
        {
            foreach ((_, Wire foot) in feature.Feet)
            {
                seen.UnionWith(foot.AllVertices().Select(static v => (Shape)v));
            }
        }
        foreach (Vertex vertex in features.SelectMany(static f => f.Faces).SelectMany(static f => f.AllVertices()))
        {
            if (seen.Add(vertex))
            {
                yield return vertex;
            }
        }
    }

    // 1 where every edge blended is concave, −1 where every one is convex, else 0
    private static int Ways(Neighbours neighbours, Asked blend)
    {
        int way = 0;
        foreach ((Edge edge, _) in blend.Reaches)
        {
            int turn = Turn(neighbours, edge);
            if (turn == 0 || (way != 0 && turn != way))
            {
                return 0;
            }
            way = turn;
        }
        return way;
    }

    // The face's wires but its outer one, as they lie in the face taken forward
    private static IEnumerable<Wire> InnerWires(Face given)
    {
        Face face = ShapeCasts.Face(given.Oriented(Orientation.Forward));
        int count = 0;
        for (Iterator it = new(face); it.More(); it.Next())
        {
            count += it.Value().Type == ShapeKind.Wire ? 1 : 0;
        }
        if (count < 2)
        {
            yield break;
        }
        Wire outer = BrepTools.OuterWire(face);
        for (Iterator it = new(face); it.More(); it.Next())
        {
            if (it.Value().Type == ShapeKind.Wire && !it.Value().IsSame(outer))
            {
                yield return ShapeCasts.Wire(it.Value());
            }
        }
    }

    // The features a result didn't keep whole: a face the result hasn't got has an inner wire with an edge, or a face beside
    // it, that the result hasn't either. What the blend didn't touch is the same face, edge and vertex in the result
    private static List<Feature> Reached(Shape shape, Shape made, Neighbours neighbours, Asked blend)
    {
        if (made.AllFaces().Length == 0)
        {
            return [];
        }
        var left = new HashSet<Shape>(ShapeHasher.Instance);
        left.UnionWith(made.AllFaces().Select(static f => (Shape)f));
        left.UnionWith(made.AllEdges().Select(static e => (Shape)e));
        return AllFeatures(shape, neighbours, blend, (support, foot) => !left.Contains(support)
            && foot.AllEdges().Any(e => !left.Contains(e) || neighbours.Faces(e).Any(f => !f.IsSame(support) && !left.Contains(f))));
    }

    // The features whose feet the blend's contacts reach or touch, or could, where only the loose reach is known
    private static List<Feature> Near(Shape shape, Neighbours neighbours, Asked blend)
    {
        var reaches = new List<(Edge Edge, double Reach, IReadOnlyList<Face> Faces)>();
        foreach ((Edge edge, double reach) in blend.Reaches)
        {
            IReadOnlyList<Face> faces = neighbours.Faces(edge);
            reaches.Add((edge, blend.Size is { } size && Contact(neighbours, edge, blend) is { } contact ? contact * size : reach, faces));
        }
        return AllFeatures(shape, neighbours, blend, (support, foot) => reaches.Any(r =>
            (r.Faces.Any(f => f.IsSame(support)) || !double.IsFinite(r.Reach)) && FootDistance(foot, r.Edge) <= r.Reach * (1 + 1e-9) + 10 * Tolerance));
    }

    private static double FootDistance(Wire foot, Edge edge)
    {
        var distance = new DistanceShapeShape(foot, edge);
        return distance.IsDone ? distance.Value() : 0;
    }

    // How far the blend's contact is from an edge on both its faces for each unit of its size, where that's plain: between planes, or
    // a plane and a wall square to it all along the edge. Null elsewhere
    private static double? Contact(Neighbours neighbours, Edge edge, Asked blend)
    {
        IReadOnlyList<Face> faces = neighbours.Faces(edge);
        if (faces.Count != 2 || !faces.Any(f => neighbours.Normal(f) is not null))
        {
            return null;
        }
        double[] cosines = [.. Openings(neighbours, edge)];
        bool planes = faces.All(f => neighbours.Normal(f) is not null);
        if (cosines.Length == 0 || (!planes && cosines.Any(static c => Math.Abs(c) > 1e-9)))
        {
            return null;
        }
        double c = planes ? cosines[0] : 0;
        return blend.What == "chamfer" ? 1 : c <= -1 + 1e-9 ? null : Math.Sqrt((1 - c) / (1 + c));
    }

    // The features on the inner wires chosen, each once: the faces hanging on the wire, on to every inner wire of a face that isn't
    // reached otherwise. None where they run on to an edge blended, or to the support itself
    private static List<Feature> AllFeatures(Shape shape, Neighbours neighbours, Asked blend, Func<Face, Wire, bool> chosen)
    {
        var asked = new HashSet<Shape>(blend.Edges.Select(static e => (Shape)e), ShapeHasher.Instance);
        var inner = new Dictionary<Shape, List<(Shape Edge, Wire Foot)>>(ShapeHasher.Instance);
        List<(Shape Edge, Wire Foot)> InnerEdges(Face face)
        {
            if (!inner.TryGetValue(face, out List<(Shape, Wire)>? own))
            {
                inner[face] = own = [.. InnerWires(face).SelectMany(static w => w.AllEdges().Select(e => ((Shape)e, w)))];
            }
            return own;
        }
        var features = new List<Feature>();
        foreach (Face support in shape.AllFaces())
        {
            foreach (Wire foot in InnerWires(support))
            {
                if (foot.AllEdges().Any(e => asked.Contains(e)) || features.Any(f => f.Feet.Any(x => x.Foot.IsSame(foot))) || !chosen(support, foot))
                {
                    continue;
                }
                Cancellation.ThrowIfRequested();
                if (Hanging(support, foot) is { } feature && MakeSolid(feature))
                {
                    features.Add(feature);
                }
            }
        }
        return features;

        Feature? Hanging(Face support, Wire foot)
        {
            var faces = new HashSet<Shape>(ShapeHasher.Instance);
            var feet = new List<(Face Support, Wire Foot)> { (support, foot) };
            var next = new Queue<Face>();
            foreach (Edge edge in foot.AllEdges())
            {
                foreach (Face face in neighbours.Faces(edge))
                {
                    if (!face.IsSame(support) && faces.Add(face))
                    {
                        next.Enqueue(face);
                    }
                }
            }
            while (next.TryDequeue(out Face face))
            {
                foreach (Edge edge in face.AllEdges())
                {
                    if (feet.Any(f => f.Foot.AllEdges().Any(e => e.IsSame(edge))))
                    {
                        continue;
                    }
                    if (asked.Contains(edge))
                    {
                        return null;
                    }
                    foreach (Face other in neighbours.Faces(edge))
                    {
                        if (faces.Contains(other))
                        {
                            continue;
                        }
                        if (InnerEdges(other).Where(x => x.Edge.IsSame(edge)).Select(static x => (Wire?)x.Foot).FirstOrDefault() is { } end)
                        {
                            feet.Add((other, end));
                        }
                        else
                        {
                            faces.Add(other);
                            next.Enqueue(other);
                        }
                    }
                }
            }
            // A support that is one of the feature's own faces, reached round another way: nothing hangs
            return feet.Any(f => faces.Contains(f.Support)) ? null : new Feature(faces, feet);
        }
    }

    // The piece of the support inside the foot, facing as the support does
    private static Face Cap(Face support, Wire foot)
    {
        Face cap = ShapeCasts.Face(support.EmptyCopied().Oriented(Orientation.Forward));
        new BrepBuilder().Add(cap, foot.Reversed());
        return ShapeCasts.Face(cap.Oriented(support.Orientation));
    }

    // The feature's faces and its feet's caps as a solid. False where they don't close one
    private static bool MakeSolid(Feature feature)
    {
        var builder = new BrepBuilder();
        Shell shell = default;
        builder.MakeShell(ref shell);
        foreach (Shape face in feature.Faces)
        {
            builder.Add(shell, face);
        }
        foreach ((Face support, Wire foot) in feature.Feet)
        {
            builder.Add(shell, Cap(support, foot).Reversed());
        }
        shell.Closed(true);
        if (!Tool.IsClosed(shell))
        {
            return false;
        }
        Solid solid = default;
        builder.MakeSolid(ref solid);
        builder.Add(solid, shell);
        feature.Volume = Integral.Volume(solid);
        if (feature.Volume < 0)
        {
            // A hollow: its faces look into it, so as a solid they're turned about
            solid = default;
            builder.MakeSolid(ref solid);
            builder.Add(solid, shell.Reversed());
        }
        feature.Solid = solid;
        return feature.Volume != 0 && new Kerf.Engine.Healing.Checks.Analyzer(solid).IsValid();
    }

    // The shape with the features taken off, their feet's faces whole there, and those faces by what they were
    private static (Shape Plain, History History, Dictionary<Shape, Face> Bare) Without(Shape shape, List<Feature> features)
    {
        var builder = new BrepBuilder();
        var reshape = new ReShape();
        var history = new History();
        var bare = new Dictionary<Shape, Face>(ShapeHasher.Instance);
        foreach (Shape support in features.SelectMany(static f => f.Feet).Select(static f => (Shape)f.Support).Distinct(ShapeHasher.Instance).ToArray())
        {
            Shape forward = support.Oriented(Orientation.Forward);
            Face whole = ShapeCasts.Face(forward.EmptyCopied());
            for (Iterator it = new(forward); it.More(); it.Next())
            {
                if (!features.Any(f => f.Feet.Any(x => x.Foot.IsSame(it.Value()))))
                {
                    builder.Add(whole, it.Value());
                }
            }
            bare[support] = whole;
            reshape.Replace(forward, whole);
            history.AddModified(support, whole);
        }
        foreach (Shape face in features.SelectMany(static f => f.Faces))
        {
            reshape.Remove(face);
        }
        return (reshape.Apply(shape), history, bare);
    }

    // The failure where the check itself failed: nothing measured, so nothing here can fail too
    private static Diagnostic Unchecked(Asked blend) =>
        Diagnostic.Error(FilletDiagnostics.ReachesFeature, Start(blend) + ", and what it left of it couldn't be checked.")
            .WithShapes(blend.Edges.Select(static e => (Shape)e));

    // The failure: which feature, and the size that keeps clear of it, where every edge beside its foot gives that
    private static Diagnostic Reaches(Shape shape, List<Feature> features, Asked blend)
    {
        string size = SizeName(blend), start = Start(blend);
        var neighbours = new Neighbours(shape);
        double? limit = blend.Size is null ? null : double.PositiveInfinity;
        Feature nearest = features[0];
        foreach (Feature feature in features)
        {
            foreach ((Face support, Wire foot) in feature.Feet)
            {
                foreach ((Edge edge, _) in blend.Reaches)
                {
                    if (!neighbours.Faces(edge).Any(f => f.IsSame(support)))
                    {
                        continue;
                    }
                    if (limit is not { } least || neighbours.Normal(support) is null || Contact(neighbours, edge, blend) is not { } contact)
                    {
                        limit = null;
                        continue;
                    }
                    double fits = FootDistance(foot, edge) / contact;
                    if (fits < least)
                    {
                        (limit, nearest) = (fits, feature);
                    }
                }
            }
        }
        Point3D at = Tool.Pnt(nearest.Feet[0].Foot.AllVertices()[0]);
        string what = nearest.Stands ? "standing on" : "sunk in";
        string said = $"{start}: the one {what} it at {At(at)} would be left with part or all of its foot gone";
        bool known = limit is { } l && double.IsFinite(l) && l > Tolerance;
        said += known ? $". A {size} under {limit:G6} keeps clear of it." : $". A smaller {size} may keep clear of it.";
        Diagnostic failure = Diagnostic.Error(FilletDiagnostics.ReachesFeature, said)
            .WithShapes([.. blend.Edges.Select(static e => (Shape)e), .. features.SelectMany(static f => f.Faces)]);
        return known ? failure.WithValue(DiagnosticValue.Limit, limit!.Value) : failure;
    }
}
