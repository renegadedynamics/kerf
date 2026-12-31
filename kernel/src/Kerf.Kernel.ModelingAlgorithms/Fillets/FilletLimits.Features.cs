// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using Kerf.Construction;
using Kerf.Engine.Booleans.Tools;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Measurement.Distance;
using Kerf.Engine.Meshing.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;
using BooleanVolumes = Kerf.Booleans.BooleanVolumes;
using EngineCommon = Kerf.Engine.Booleans.Api.Common;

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
    /// <param name="By">How strictly what it lost is judged.</param>
    /// <param name="OnPart">The blend on another shape with the same edges, some of its faces in others' places, and that shape's volume.</param>
    /// <param name="Finish">An outcome made here through the operation's own checks.</param>
    internal sealed record Asked(Edge[] Edges, Kind ReachesOf, double? Size, double Largest, string What, Judged By,
                                 Func<Shape, Func<Face, Face>, double, Result<ShapeWithHistory<Shape>>> OnPart,
                                 Func<EngineOutcome, Result<ShapeWithHistory<Shape>>> Finish)
    {
        private IReadOnlyList<(Edge Edge, double Reach)>? _reaches;

        // Whether it was made one kind of edge after the other (decision 88712), each of them asked what it took from the shape it was made on
        public bool InTurn { get; init; }

        // Whether the region of its arcs was looked for first, and isn't the answer (ArcsFirst)
        public bool ArcsTried { get; init; }

        // The faces of hollows that are as if made after the blend, whatever it takes of them past an end (HollowsBeside)
        public HashSet<Shape>? Hollowed { get; init; }

        // Worked out where first wanted, inside WithFeatures' own checks: it measures, and can fail
        public IReadOnlyList<(Edge Edge, double Reach)> Reaches => _reaches ??= ReachesOf.Reaches();
    }

    /// <summary>How strictly what a blend lost is judged (decisions 81116 and 88401).</summary>
    internal enum Judged
    {
        /// <summary>A constant radius, or a chamfer: refused where it took what isn't a blend's, or the whole of a thing past its edge's end.</summary>
        Constant,

        /// <summary>A radius to an end radius, which was built before the laws: as a constant one, and what else seems lost is said.</summary>
        TwoRadii,

        /// <summary>A law: refused where it changed a face that isn't beside its edges or next to one that is.</summary>
        Law,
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

        // The points it is known by; null where a face has none
        public List<Spot>? Spots { get; set; }

        // Its faces that lean away from their support at the foot, or run on smoothly from it: a foot round, a chamfer, a low dome.
        // A ball that comes to rest against one rests on the face, not at the foot, and takes what is below that
        public HashSet<Shape> Leaning { get; } = new(ShapeHasher.Instance);

        public IEnumerable<Shape> FootEdges => Feet.SelectMany(static f => f.Foot.AllEdges()).Select(static e => (Shape)e);
    }

    // A point on a face, off the feet, and how near counts as on it
    private readonly record struct Spot(Shape Face, Point3D At, double Tolerance);

    // A result to look the features' points up in. What the blend didn't touch is the same face there, and needs no search
    private sealed class Made(Shape shape)
    {
        private readonly HashSet<Shape> _faces = new(shape.AllFaces().Select(static f => (Shape)f), ShapeHasher.Instance);
        private Kerf.Engine.Classification.SolidClassifier? _classifier;
        private Dictionary<Surface, List<(Face Face, Placement At, Lazy<FClass2d> Inside)>>? _bySurface;

        public bool Has(Shape face) => _faces.Contains(face);

        private readonly Dictionary<(Point3D At, double Tolerance), Containment> _known = [];
        private readonly Dictionary<Shape, FaceSurfaceAdaptor> _surfaces = new(ShapeHasher.Instance);

        // Asked for the same point more than once, it's looked for once
        public Containment State(in Spot spot)
        {
            if (!_known.TryGetValue((spot.At, spot.Tolerance), out Containment known))
            {
                _known[(spot.At, spot.Tolerance)] = known = Look(spot);
            }
            return known;
        }

        private Containment Look(in Spot spot)
        {
            if (Has(spot.Face))
            {
                return Containment.On;
            }
            Cancellation.ThrowIfRequested();
            if (spot.Face.Type == ShapeKind.Face && OnOwnSurface(ShapeCasts.Face(spot.Face), spot.At))
            {
                return Containment.On;
            }
            _classifier ??= new Kerf.Engine.Classification.SolidClassifier(shape);
            _classifier.Perform(spot.At, spot.Tolerance);
            return _classifier.State();
        }

        // Whether the point is on what is left of its face: a face here in the same surface, looked up by the surface's parameters, as the
        // classifier takes 10 ms a point on a part of many spline faces. False says nothing
        private bool OnOwnSurface(Face face, in Point3D at)
        {
            if (!_surfaces.TryGetValue(face, out FaceSurfaceAdaptor? surface))
            {
                _surfaces[face] = surface = SurfaceOf(face);
            }
            return IsElementary(surface) && Foot(surface, at, out Point2D uv, out _, out _) && OnSurface(face, uv);
        }

        // The same by the surface's parameters
        public bool OnSurface(Face face, in Point2D uv)
        {
            foreach (var (_, at, inside) in Under(face, out Placement place))
            {
                if (at.Equals(place) && inside.Value.Perform(uv) != Containment.Out)
                {
                    return true;
                }
            }
            return false;
        }

        // Whether the result has a face as it was but made again: with edges of the same ends and middles, and its surface through the same points
        public bool Again(Face face)
        {
            _again ??= [.. shape.AllFaces().Select(static f => (f, Marks(f), SurfaceOf(f)))];
            Point3D[] marks = Marks(face);
            foreach ((Face own, Point3D[] others, FaceSurfaceAdaptor surface) in _again)
            {
                if (others.Length == marks.Length && marks.All(m => others.Any(o => Near(m, o)))
                    && SpotsOn(face, new HashSet<Shape>(ShapeHasher.Instance)) is { Count: > 0 } spots && spots.All(s => Foot(surface, s.At, out Point2D uv, out Point3D foot, out _) && Near(s.At, foot)))
                {
                    return true;
                }
            }
            return false;

            static bool Near(in Point3D a, in Point3D b) => a.DistanceTo(b) <= 10 * Tolerance;

            static Point3D[] Marks(Face face) => [.. face.AllEdges().Where(static e => !Tool.Degenerated(e)).SelectMany(static e =>
            {
                Tool.Range(e, out double first, out double last);
                var curve = new EdgeCurveAdaptor(e);
                return new[] { curve.Value(first), curve.Value((first + last) / 2), curve.Value(last) };
            })];
        }

        private (Face Face, Point3D[] Marks, FaceSurfaceAdaptor Surface)[]? _again;

        // What the result has of a face
        public IReadOnlyList<Face> Left(Face face)
        {
            if (!_left.TryGetValue(face, out Face[]? left))
            {
                left = [.. Under(face, out Placement place).Where(f => f.At.Equals(place)).Select(static f => f.Face)];
                _left[face] = left = left.Length > 0 ? left : [.. Remade(face)];
            }
            return left;
        }

        private readonly Dictionary<Shape, Face[]> _left = new(ShapeHasher.Instance);

        // The same where a feature was put back with its surfaces made again: a face through the same points, some of it in the face as it was (decision 88406)
        private IEnumerable<Face> Remade(Face face)
        {
            FaceSurfaceAdaptor surface = SurfaceOf(face);
            Lazy<FClass2d> inside = new(() => new FClass2d(ShapeCasts.Face(face.Oriented(Orientation.Forward)), 1e-9), LazyThreadSafetyMode.None);
            _spots ??= [.. shape.AllFaces().Select(static f => (f, SurfaceOf(f).GetType(), new Lazy<List<Spot>?>(() => SpotsOn(f, new HashSet<Shape>(ShapeHasher.Instance)), LazyThreadSafetyMode.None)))];
            foreach ((Face own, SurfaceKind kind, Lazy<List<Spot>?> spots) in _spots)
            {
                if (kind == surface.GetType() && spots.Value is { Count: > 0 } on && Within(on))
                {
                    yield return own;
                }
            }

            // The first point off the surface settles most
            bool Within(List<Spot> on)
            {
                bool within = false;
                foreach (Spot spot in on)
                {
                    if (!Foot(surface, spot.At, out Point2D uv, out Point3D foot, out _) || foot.DistanceTo(spot.At) > 10 * Tolerance)
                    {
                        return false;
                    }
                    within = within || inside.Value.Perform(uv) == Containment.In;
                }
                return within;
            }
        }

        private (Face Face, SurfaceKind Kind, Lazy<List<Spot>?> Spots)[]? _spots;

        // The faces in the same surface
        private List<(Face Face, Placement At, Lazy<FClass2d> Inside)> Under(Face face, out Placement place)
        {
            if (Tool.Surface(face, out place) is not { } surface)
            {
                return [];
            }
            if (_bySurface is null)
            {
                _bySurface = new(ReferenceEqualityComparer.Instance);
                foreach (Face own in shape.AllFaces())
                {
                    if (Tool.Surface(own, out Placement at) is { } under)
                    {
                        if (!_bySurface.TryGetValue(under, out var same))
                        {
                            _bySurface[under] = same = [];
                        }
                        same.Add((own, at, new Lazy<FClass2d>(() => new FClass2d(ShapeCasts.Face(own.Oriented(Orientation.Forward)), 1e-9), LazyThreadSafetyMode.None)));
                    }
                }
            }
            return _bySurface.GetValueOrDefault(surface) ?? [];
        }

        // Whether the boundary passes within a distance of the point: it's on it, or a point that far off along an axis is on its other side
        public bool Beside(in Spot spot, double near)
        {
            Containment here = State(spot);
            if (here == Containment.On)
            {
                return true;
            }
            foreach (Vector3D way in new Vector3D[] { new(near, 0, 0), new(0, near, 0), new(0, 0, near) })
            {
                if (State(spot with { At = spot.At + way }) != here || State(spot with { At = spot.At - way }) != here)
                {
                    return true;
                }
            }
            return false;
        }
    }

    // The times the features found reached are added to: what's reached on the part without the first ones is found with them
    private const int MostRounds = 4;

    // Faces that lie in one surface stay as they are, as the blend's own reconstruction leaves them
    private static readonly Kerf.Booleans.BooleanOptions AsItIs = new() { Simplify = false };

    // How near two volumes are that should be the same: a hundredth of a per cent of the features', which is as good as a small one's own
    // volume is on a curved face, and a hundred thousandth of what the blend took, as the patches it fits are. Never the part's own size: on a
    // block of 200 or more, that let a ball at rest on a hole's rim pass for the round with the hole in it, 0.04 off (review 2)
    private static double Near(IEnumerable<Feature> features, double taken = 0) => 1e-4 * features.Sum(static f => Math.Abs(f.Volume)) + 1e-5 * Math.Abs(taken);

    /// <summary>
    /// The result of a fillet or chamfer with the features beside its edges it reached held to the part's blend without them (decisions
    /// 86101 and 86102): as it is where it's right or nothing was reached, at the cost of looking up the faces with inner wires; the answer
    /// built from the part's blend where that is known and it differs, or the algorithm failed; else a failure naming the feature.
    /// </summary>
    // cut: the result is the blend's own region cut from the shape (RoundCut and its like), which goes with whatever is beside the edge:
    // where the part's blend with the features isn't known, held only to having left their own faces where they were, or taken a hollow's away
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
        Result<ShapeWithHistory<Shape>>? passed = null;
        try
        {
            // What keeps two rounds whole that overlap is no result (decision 87102)
            if (done.IsSuccess && KeptTwice(shape, done.Value.Shape, blend.Edges) is { } crossed)
            {
                done = Result<ShapeWithHistory<Shape>>.Failure(Twice(blend, crossed));
            }

            // One way out: whatever part is given, as it came or built here, is looked over last. A part built here of the part without some
            // features had lost another, across a seam, that nothing looked for again (review 2)
            var proved = new HashSet<Shape>(ShapeHasher.Instance);
            var rests = new List<Diagnostic>();
            Result<ShapeWithHistory<Shape>>? held = shape.AllFaces().Any(static f => InnerWires(f).Any()) ? HeldToFeatures(shape, done, blend, cut, proved, rests) : null;
            Result<ShapeWithHistory<Shape>> given = held ?? done;
            if (!given.IsSuccess)
            {
                return given;
            }
            if (rests.Count > 0)
            {
                given = Result<ShapeWithHistory<Shape>>.Success(given.Value, [.. given.Diagnostics, .. rests]);
            }
            if (Wrong(shape, given.Value, blend, cut && held is null, held is not null, proved, out Diagnostic? over) is { } wrong)
            {
                return Result<ShapeWithHistory<Shape>>.Failure(wrong);
            }
            if (over is not null && !given.Diagnostics.Any(d => d.Code == over.Code))
            {
                given = Result<ShapeWithHistory<Shape>>.Success(given.Value, [.. given.Diagnostics, over]);
            }

            // This only says: a part that has passed stands if it can't be worked out
            passed = given;
            if (given.Diagnostics.Any(static d => d.Code == FilletDiagnostics.PastArcEnd) || PastArcEnd(shape, given.Value, blend) is not { } leaves)
            {
                return given;
            }

            // The rim's own region cut in its place, where cuts alone end the arc (decision 95502)
            return (blend.ArcsTried ? null : InItsPlace(shape, given.Value, blend)) ?? Result<ShapeWithHistory<Shape>>.Success(given.Value, [.. given.Diagnostics, leaves]);
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e) || ModelAlgo.IsCaughtFailure(e))
        {
            // A result that reached a feature and couldn't be checked isn't given
            return passed is { } stands ? stands : done.IsSuccess ? Result<ShapeWithHistory<Shape>>.Failure(Unchecked(blend)) : done;
        }
    }

    // What is wrong with a part about to be given, of what doesn't need the part's blend without its features to see. A region cut from the
    // shape leaves what it doesn't reach overhanging (decision 3188)
    private static Diagnostic? Wrong(Shape shape, ShapeWithHistory<Shape> made, Asked blend, bool region, bool rebuilt, HashSet<Shape> proved, out Diagnostic? over)
    {
        over = null;
        var there = new Made(made.Shape);
        var neighbours = new Neighbours(shape);
        Diagnostic? wrong = StoodAndGone(shape, made, there, neighbours, blend, rebuilt) ?? (blend.InTurn && !rebuilt ? null : NotTheBlends(shape, made, there, neighbours, blend, proved, out over))
            ?? (region ? null : Climbed(shape, made.Shape, blend)) ?? OpenAtFoot(shape, made.Shape, blend);
        if (wrong is null && over is null && TakesTheRest(shape, made.Shape, there, neighbours, blend) is { } rest)
        {
            if (rest.IsError)
            {
                return rest;
            }
            over = rest;
        }
        return wrong;
    }

    // Null where the result, or the failure, stands as it is. proved: the faces of the features the part given is shown to be right with. rests: what is
    // to be said of a round that stands and came to rest on a hollow's rim
    private static Result<ShapeWithHistory<Shape>>? HeldToFeatures(Shape shape, Result<ShapeWithHistory<Shape>> done, Asked blend, bool cut, HashSet<Shape> proved, List<Diagnostic> rests)
    {
        var neighbours = new Neighbours(shape);
        List<Feature> features = done.IsSuccess ? Reached(shape, done.Value.Shape, neighbours, blend) : Near(shape, neighbours, blend);
        if (features.Count == 0)
        {
            return null;
        }

        // Beside a round that goes with this one whichever is made first, as two bosses' feet, the answer is the union of the two, always: the
        // ball can roll on up the other round instead, for a while, and what it makes is less off the union than the checks here allow where
        // they only just overlap, so there it has to be the union to the tolerance (decision 87103)
        int way = Ways(neighbours, blend);
        if (SaysScale(done) && way != 0 && features.TrueForAll(f => f.Volume > 0 != way > 0))
        {
            return null; // none of them could be put back
        }
        bool rounds = blend.What == "fillet" && way != 0 && features.Any(f => f.Leaning.Count > 0 && f.Volume > 0 == way > 0);
        bool stands = done.IsSuccess && !(rounds && Roughly([shape], done.Value.Shape, blend.Largest));
        var hollows = new List<Feature>();
        if (stands && Rolled(shape, done.Value.Shape, features, neighbours, blend, rounds ? 10 * Tolerance : null, hollows))
        {
            rests.AddRange(hollows.Select(f => RestsOnRim(blend, f)));
            return Proved(null);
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

            // The feature's solid and the part without it make the part, or it isn't a feature this can take off. Where the algorithm failed, the
            // whole volumes have to say so: on a part all of B-splines they're too rough to, and it stays the failure it was, where the
            // Boolean that puts the feature back took 1 to 31 s
            if (!(done.IsSuccess && Math.Abs(Unmatched(features, bare)) <= Near(features))
                && !(BooleanVolumes.VolumeOf(plain) is var without
                    && Math.Abs(without + features.Sum(static f => f.Volume) - volume) <= 1e-7 * Math.Max(volume, without) + Near(features)))
            {
                break;
            }
            Result<ShapeWithHistory<Shape>> made = blend.OnPart(plain, f => bare.TryGetValue(f, out Face face) ? ShapeCasts.Face(face.Oriented(f.Orientation)) : f, volume - features.Sum(static f => f.Volume));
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
            // No blend of the part without them: a failure is the blend's own; a result stands while it still has the features, but for a ball gone
            // on up another round, as the union can't be made (decision 87103)
            if (rounds && done.IsSuccess && !AllButUnion())
            {
                return Result<ShapeWithHistory<Shape>>.Failure(Reaches(shape, features, blend, overlaps: true));
            }
            return done.IsFailure || Kept(features, done.Value.Shape) || (cut && LeftOrTaken(features, done.Value.Shape)) ? (Result<ShapeWithHistory<Shape>>?)null : Result<ShapeWithHistory<Shape>>.Failure(Reaches(shape, features, blend));
        }

        var onBlend = new Made(blended.Shape);
        MarkMixed(plain, onBlend, way, features);
        if (rounds && features.Any(static f => f.Mixed) && Unbored(shape, features, neighbours, way, volume, blend) is { } filled)
        {
            return Proved(filled);
        }

        if (stands && features.All(f => f.Mixed ? OnlyItsOwn(done.Value.Shape, neighbours, f, way, blend) : (way != 0 && f.Stands == way > 0) || Clear(blended.Shape, f, way == 0))
            && MadeOf(shape, done.Value.Shape, blended.Shape, onBlend, plain, features, way, rounds || features.Any(static f => f.Mixed) ? 0 : blend.Largest))
        {
            return Proved(null);
        }
        (Shape Shape, History History)? right = Joined(blended.Shape, history, features, way, shape, blend.Edges, rounds ? blend.Largest : 0, out List<Feature> blocked, out Shape? partly, out List<Diagnostic> kept);
        if (right is { } answer)
        {
            if (done.IsSuccess && !rounds && Agrees(answer.Shape, done.Value.Shape, plain, features))
            {
                return Proved(null);
            }
            Shape built = answer.Shape;
            Result<ShapeWithHistory<Shape>> finished = blend.Finish(new EngineOutcome(true, () => built, answer.History, Warnings: [.. warnings, .. kept]));
            if (finished.IsSuccess)
            {
                return Proved(finished);
            }
        }
        else if (cut && done.IsSuccess && LeftOrTaken(features, done.Value.Shape))
        {
            // What stands is left whole, so with all of it the volume is the part's blend's and theirs
            if (partly is not { } others || !blocked.All(static f => f.Volume > 0)
                || Math.Abs(Apart(done.Value.Shape, others) - blocked.Sum(static f => f.Volume)) <= Near(blocked, Apart(plain, blended.Shape)))
            {
                return Proved(null);
            }
        }
        else if (done.IsSuccess && blend.What == "fillet" && partly is { } rest && Kept(features, done.Value.Shape))
        {
            // A chamfer has no ball to come to rest: one that ran up a foot's round left most of its own cut undone (decision 86105)

            // Material standing beside a convex edge, or a pocket beside a concave one, that the algorithm's ball came to rest against:
            // its blend against it stands, as before (decision 3186), while no more is off the part's blend than the edge's
            // whole round over as much of it as the feature's foot is round: about half as much again as its width for a pin beside
            // the edge, all of it for a boss the edge goes round
            double change = Math.Abs(Apart(blended.Shape, plain));
            double length = blend.Reaches.Sum(static r => Kerf.Measurement.MeasureOperations.IntegrateLengthOrThrow(r.Edge));
            double wide = Math.Min(length, blocked.Sum(static f => f.Feet.Max(static x => x.Foot.AllEdges().Sum(static e => Kerf.Measurement.MeasureOperations.IntegrateLengthOrThrow(e)))));
            double off = Math.Abs(Apart(done.Value.Shape, rest) - blocked.Sum(static f => f.Volume));
            if (Meets(shape, done.Value.Shape, blend) && off <= change * wide / length + Near(blocked, change))
            {
                // Right, but not what rounding first and then cutting the hollow gives (decision 95007). One it only grazes makes no difference that shows
                if (off > Near(blocked, change) && blocked.Find(static f => !f.Stands) is { } hollow)
                {
                    rests.Add(RestsOnRim(blend, hollow));
                }
                return Proved(null);
            }
        }
        // The ball only so far up the other round that no one could tell it from the union, which can't be made
        if (rounds && AllButUnion())
        {
            return Proved(null);
        }

        // A radius that varies has no one size to keep under: its own refusal says where it doesn't fit and at what scale it does
        if (SaysScale(done))
        {
            return null;
        }
        Diagnostic reaches = Reaches(shape, blocked.Count > 0 ? blocked : features, blend, overlaps: rounds && blocked.Count == 0);

        // One the size only just touches, or not even that, isn't in its way: the algorithm's own failure says more
        if (done.IsFailure && blend.Size is { } asked && reaches.TryGetValue(DiagnosticValue.Limit, out double clear) && clear >= asked * (1 - 1e-9))
        {
            return null;
        }
        return Result<ShapeWithHistory<Shape>>.Failure([reaches, .. done.IsFailure ? done.Diagnostics : []]);

        Result<ShapeWithHistory<Shape>>? Proved(Result<ShapeWithHistory<Shape>>? it)
        {
            proved.UnionWith(features.SelectMany(static f => f.Faces));
            return it;
        }

        bool AllButUnion() => stands && Rolled(shape, done.Value.Shape, features, neighbours, blend, Math.Min(1e-5, 1e-4 * blend.Largest));
    }

    /// <summary>Whether a fillet was refused as a radius law too large, which says the scale at which it isn't.</summary>
    internal static bool SaysScale(Result<ShapeWithHistory<Shape>> done) =>
        done.IsFailure && done.Diagnostics.Any(static d => d.Code == FilletDiagnostics.TooLarge && d.TryGetValue("scale", out double _));

    // Whether the features are on the result's boundary, or for a hollow outside the result, taken away
    private static bool LeftOrTaken(List<Feature> features, Shape made)
    {
        var there = new Made(made);
        return features.All(f => f.Stands ? Whole(f, there)
            : f.Spots is { Count: > 0 } spots && spots.All(s => there.State(s) is Containment.On or Containment.Out));
    }

    /// <summary>
    /// A failure where a face that isn't beside an edge blended itself is gone from the result, and not by the blend: what the features
    /// on inner wires don't cover, as a pin or a hole whose foot crosses a cylinder's seam, or a step (decision 86102). Three ways it can't be
    /// the blend's doing: the face is inside the result with no concave edge blended in reach, whose fill would bury it; it's outside the
    /// result with no convex one in reach; or it stood on a face beside the edges, as material standing on a face is never in what a
    /// round takes from under that face; or on any other face, as the end of a chain, with a part of it outside the corner each edge blended takes
    /// (<see cref="StandsOut"/>, decision 81116). Null where nothing was removed, at the cost of a lookup a face.
    /// </summary>
    private static Diagnostic? StoodAndGone(Shape shape, ShapeWithHistory<Shape> result, Made made, Neighbours neighbours, Asked blend, bool rebuilt)
    {
        var gone = new HashSet<Shape>(shape.AllFaces().Where(f => !made.Has(f) && (result.History.IsRemoved(f) || (rebuilt && result.History.Modified(f).Count == 0))).Select(static f => (Shape)f), ShapeHasher.Instance);
        if (gone.Count == 0)
        {
            return null;
        }
        var beside = new HashSet<Shape>(blend.Reaches.SelectMany(r => neighbours.Faces(r.Edge)).Select(static f => (Shape)f), ShapeHasher.Instance);
        (Edge Edge, double Reach, int Turn)[]? turns = null;
        foreach (Face face in shape.AllFaces().Where(f => gone.Contains(f) && !beside.Contains(f)))
        {
            Cancellation.ThrowIfRequested();
            if (SpotsOn(face, new HashSet<Shape>(ShapeHasher.Instance)) is not { } spots)
            {
                return Unchecked(blend);
            }
            bool asked = false; // of the face as a whole, whichever of its spots is outside
            foreach (Spot spot in spots)
            {
                Containment state = made.State(spot);
                if (state is not (Containment.In or Containment.Out))
                {
                    continue;
                }
                turns ??= [.. blend.Reaches.Select(r => (r.Edge, r.Reach, Turn(neighbours, r.Edge)))];
                bool buried = state == Containment.In;
                if (!turns.Any(t => t.Turn != (buried ? -1 : 1) && (!double.IsFinite(t.Reach) || Distance(spot.At, t.Edge) <= t.Reach)))
                {
                    return Gone(face, spot.At, buried ? "the hollow in it" : "the one on it");
                }
                if (buried || asked)
                {
                    continue;
                }
                asked = true;
                if (StoodOn(face) is { } foot)
                {
                    return Gone(face, foot, "the one standing on it");
                }
                if (StandsOut(neighbours, beside, gone, face, blend) is { } on)
                {
                    return Gone(face, on, "the one standing on a face by them");
                }
            }
        }
        return null;

        Diagnostic Gone(Face face, in Point3D at, string what) =>
            Diagnostic.Error(FilletDiagnostics.ReachesFeature,
                $"{Start(blend)}: {what} at {At(at)} would be left with part or all of its foot gone.{KeepsClear(blend, at)}")
                .WithShapes([.. blend.Edges.Select(static e => (Shape)e), face]);

        // Where the face stood on one beside the edges, if it did: at a concave edge, or as part of something that stands there
        Point3D? StoodOn(Face face)
        {
            foreach (Edge edge in face.AllEdges())
            {
                if (neighbours.Faces(edge).Any(f => beside.Contains(f)) && Turn(neighbours, edge) == 1)
                {
                    return Tool.Pnt(edge.AllVertices()[0]);
                }
            }
            return Stands(neighbours, beside, face);
        }
    }

    // Where what the face is part of stands on faces beside the edges, a point of its foot; null where it isn't something standing on
    // them. All that can be reached from the face without crossing one of those faces meets them only at concave edges, or at smooth ones it
    // rises from: a pin with a rounded foot, whether its foot is a hole in the face or crosses its seam. The rest of a part
    // meets them at convex ones too, or at a hollow so slight that a blend rolls on over it, where that is asked about (rollsOver)
    private static Point3D? Stands(Neighbours neighbours, HashSet<Shape> beside, Face from, Func<Edge, bool>? rollsOver = null)
    {
        var seen = new HashSet<Shape>(ShapeHasher.Instance) { from };
        var next = new Queue<Face>([from]);
        Point3D? foot = null;
        while (next.TryDequeue(out Face face))
        {
            Cancellation.ThrowIfRequested();
            foreach (Edge edge in face.AllEdges())
            {
                foreach (Face other in neighbours.Faces(edge))
                {
                    if (!beside.Contains(other))
                    {
                        if (seen.Add(other))
                        {
                            next.Enqueue(other);
                        }
                        continue;
                    }
                    int turn = Turn(neighbours, edge);
                    if (turn == -1 || (turn == 1 && rollsOver?.Invoke(edge) == true) || (turn == 0 && !(SpotsOn(face, new HashSet<Shape>(ShapeHasher.Instance)) is { } spots && spots.Any(s => Above(other, edge, s.At)))))
                    {
                        return null;
                    }
                    foot ??= Tool.Pnt(edge.AllVertices()[0]);
                }
            }
        }
        return foot;
    }

    /// <summary>
    /// A failure where a chamfer took part of the foot of something standing on a face beside its edges, which is still there: the foot is
    /// rounded or slopes, and the chamfer ran up it, leaving most of its own cut undone (decision 86105). For what isn't a feature
    /// that can be taken off, with an edge of its own asked or a foot across a seam; the rest were held to the part's blend.
    /// </summary>
    private static Diagnostic? Climbed(Shape shape, Shape result, Asked blend)
    {
        if (blend.What != "chamfer")
        {
            return null;
        }
        var left = new HashSet<Shape>(result.AllEdges().Select(static e => (Shape)e), ShapeHasher.Instance);
        var asked = new HashSet<Shape>(blend.Reaches.Select(static r => (Shape)r.Edge), ShapeHasher.Instance);
        var neighbours = new Neighbours(shape);
        Made? made = null;
        var beside = new HashSet<Shape>(blend.Reaches.SelectMany(r => neighbours.Faces(r.Edge)).Select(static f => (Shape)f), ShapeHasher.Instance);
        foreach (Face support in beside.Select(static f => ShapeCasts.Face(f)))
        {
            foreach (Edge edge in support.AllEdges().Where(e => !left.Contains(e) && !asked.Contains(e)))
            {
                Cancellation.ThrowIfRequested();
                if (!neighbours.Faces(edge).Any(f => !beside.Contains(f) && LeansOver(f, edge)))
                {
                    continue;
                }
                made ??= new Made(result);
                Tool.Range(edge, out double first, out double last);
                var curve = new EdgeCurveAdaptor(edge);
                for (int i = 0; i < 16; i++)
                {
                    Point3D at = curve.Value(first + (last - first) * (i + 0.5) / 16);
                    if (made.State(new Spot(edge, at, Math.Max(Tolerance, Tool.Tolerance(edge)))) == Containment.Out)
                    {
                        return Diagnostic.Error(FilletDiagnostics.ReachesFeature,
                            $"{Start(blend)}: the one standing on it at {At(at)} would be left with part or all of its foot gone.{KeepsClear(blend, at)}")
                            .WithShapes([.. blend.Edges.Select(static e => (Shape)e), support]);
                    }
                }
            }
        }
        return null;

        bool LeansOver(Face face, Edge foot) => Turn(neighbours, foot) is var turn && turn != -1
            && (turn == 0 || Openings(neighbours, foot).Any(static c => c > Leans)) && Stands(neighbours, beside, face) is not null;
    }

    // Whether a point is above the face at the point of the edge nearest it
    private static bool Above(Face support, Edge edge, Point3D at)
    {
        if (Tool.CurveOnSurface(edge, support, out double first, out double last) is not { } onSupport)
        {
            return false;
        }
        var surface = new FaceSurfaceAdaptor(support);
        var curve = new EdgeCurveAdaptor(edge);
        double t = Enumerable.Range(0, 17).Select(i => first + (last - first) * i / 16).MinBy(t => (curve.Value(t) - at).Magnitude);
        Vector3D up = OutwardAt(support, onSupport, surface, t);
        return up.Magnitude > 0 && (at - curve.Value(t)).Dot(up) / up.Magnitude > 10 * Tolerance;
    }

    private static double Distance(in Point3D at, in Shape edge)
    {
        // Asked at every spot of every face gone: a line and an arc in closed form
        if (edge.Type == ShapeKind.Edge && !Tool.Degenerated(ShapeCasts.Edge(edge)) && new EdgeCurveAdaptor(ShapeCasts.Edge(edge)) is var curve && curve.GetType() is CurveKind.Line or CurveKind.Circle)
        {
            double first = curve.FirstParameter(), last = curve.LastParameter(), t;
            if (curve.GetType() == CurveKind.Line)
            {
                t = Math.Clamp(ElCLib.Parameter(curve.Line(), at), first, last);
                return curve.Value(t).DistanceTo(at);
            }
            t = ElCLib.InPeriod(ElCLib.Parameter(curve.Circle(), at), first, first + 2 * Math.PI);
            double ends = Math.Min(curve.Value(first).DistanceTo(at), curve.Value(last).DistanceTo(at));
            return t <= last ? Math.Min(ends, curve.Value(t).DistanceTo(at)) : ends;
        }
        Vertex vertex = default;
        new BrepBuilder().MakeVertex(ref vertex, at, Tolerance);
        var distance = new DistanceShapeShape(vertex, edge);
        return distance.IsDone ? distance.Value() : 0;
    }

    // Nothing keeps clear of what comes to the edge itself
    private static string KeepsClear(Asked blend, in Point3D at)
    {
        foreach ((Edge edge, _) in blend.Reaches)
        {
            if (Distance(at, edge) <= 10 * Tolerance)
            {
                return "";
            }
        }
        return $" A smaller {SizeName(blend)} may keep clear of it.";
    }

    private static string SizeName(Asked blend) => blend.What == "fillet" ? "radius" : "length";

    private static string Start(Asked blend) =>
        $"The {blend.What} with a {SizeName(blend)} of {blend.Largest:G6} on {Edges(blend.Edges)} reaches a feature on a face beside {(blend.Edges.Length == 1 ? "the edge" : "them")}";

    // To six places, as the edges' own points are: a circle's start is often a rounding off nought
    internal static string At(in Point3D p) => LocalFrame.Said(p, static c => $"{Math.Round(c, 6) + 0.0:G6}");

    // The part's blend with the features put back: null where one stands or is sunk where no answer is known (blocked), with the blend
    // and the features that go with it whatever their place (partly)
    private static (Shape Shape, History History)? Joined(Shape blended, History history, List<Feature> features, int way, Shape part, Edge[] edges, double round, out List<Feature> blocked, out Shape? partly,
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
            if (feature.Mixed || !Clear(blended, feature, way == 0))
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
            // Two rounds that overlap, each kept whole: valid, and wrong (decision 87102)
            // Or joined along an edge that is only roughly where they cross: a chord of it, 0.014 off, on a hole beside a square one
            if (KeptTwice(part, made.Shape, edges) is not null || (round > 0 && Roughly([result, .. solids], made.Shape, round)))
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

    // Which of the features aren't a solid that added to the part without them, or cut from it, gives the part back. A hollow's walls are all
    // inside that part, and what stands is all outside it; one with some of each is neither
    // Where the blend only takes material (way), what is inside it was inside the part, and where it only adds, what is outside was
    private static void MarkMixed(Shape plain, Made onBlend, int way, List<Feature> features)
    {
        var without = new Made(plain);
        foreach (Feature feature in features)
        {
            Containment[] states = [.. (feature.Spots ?? []).Select(Without).Where(static s => s != Containment.On)];
            feature.Mixed = states.Length == 0 || states.Any(s => s != (feature.Volume > 0 ? Containment.Out : Containment.In));
        }

        Containment Without(Spot spot) => way != 0 && onBlend.State(spot) is var after && after == (way < 0 ? Containment.In : Containment.Out) ? after : without.State(spot);
    }

    // Whether the feature goes on the blended part as it went on the part: its feet's own faces, the pieces of the supports inside them,
    // wholly on what the blend left of the supports; or, where edges of both kinds are blended (either), no more than taken away by it
    // under a hollow, which the cut then goes on through, and no more than buried under what stands (decision 86104)
    private static bool Clear(Shape blended, Feature feature, bool either)
    {
        foreach ((Face support, Wire foot) in feature.Feet)
        {
            Cancellation.ThrowIfRequested();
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
            double area = Integral.Area(cap);
            if (Boolean(new EngineCommon(), faces, [cap], out _) is not { } common)
            {
                return false;
            }
            double on = Integral.Area(common);
            if (Math.Abs(on - area) <= 1e-6 * area)
            {
                continue;
            }
            if (!either || Boolean(new EngineCommon(), blended, [cap], out _) is not { } within)
            {
                return false;
            }
            double held = Integral.Area(within);
            if (!(feature.Stands ? Math.Abs(held - area) <= 1e-6 * area : Math.Abs(held - on) <= 1e-6 * area))
            {
                return false;
            }
        }
        return true;
    }

    // Whether a blend took or buried nothing of a mixed feature that it may not: each edge of its feet that turns the other way from the edges
    // blended, or isn't known to turn, is in the result as the same edge, on what is left of the same two surfaces, or is no nearer to an edge
    // blended than the contact, to the linear tolerance, where it touches that and was made again in pieces. The rest of its feet are the mouths of
    // holes beside a convex edge, or the feet of what stands beside a concave one, and the blend and those go through each other (decision 189608)
    private static bool OnlyItsOwn(Shape made, Neighbours neighbours, Feature feature, int way, Asked blend)
    {
        if (way == 0)
        {
            return false;
        }
        var left = new Neighbours(made);
        return feature.Feet.TrueForAll(f => f.Foot.AllEdges().All(e => Turn(neighbours, e) == way || Stayed(e) || JustClear(f.Support, e)));

        bool Stayed(Edge edge)
        {
            IReadOnlyList<Face> were = neighbours.Faces(edge), are = left.Faces(edge);
            return were.Count == 2 && are.Count == 2 && (Same(were[0], are[0]) ? Same(were[1], are[1]) : Same(were[0], are[1]) && Same(were[1], are[0]));
        }

        static bool Same(Face one, Face other) => ReferenceEquals(Tool.Surface(one, out _), Tool.Surface(other, out _));

        bool JustClear(Face support, Edge edge) => blend.Reaches.All(r => !neighbours.Faces(r.Edge).Any(f => f.IsSame(support))
            || (ContactOn(support, neighbours, r.Edge, blend) is { } contact && new DistanceShapeShape(edge, r.Edge) is { IsDone: true } apart && apart.Value() >= contact - Tolerance));
    }

    // How far two results may differ and be the same: well under the least feature's volume, and what the fit of the patches comes to
    private static double Slack(List<Feature> features, double taken) => 1e-4 * features.Min(static f => Math.Abs(f.Volume)) + 1e-6 * Math.Abs(taken);

    // How much more one shape holds than another made of the same part: the faces they share count for nothing, so it's as exact as the rest are,
    // however large the part. About a point beside them, where what they add is least
    private static double Apart(Shape one, Shape other)
    {
        var ones = new HashSet<Shape>(one.AllFaces().Select(static f => (Shape)f), ShapeHasher.Instance);
        var others = new HashSet<Shape>(other.AllFaces().Select(static f => (Shape)f), ShapeHasher.Instance);
        return Bound([.. one.AllFaces().Where(f => !others.Contains(f)), .. other.AllFaces().Where(f => !ones.Contains(f)).Select(static f => ShapeCasts.Face(f.Reversed()))]);
    }

    // What faces that close bound
    private static double Bound(Face[] faces)
    {
        if (faces.Length == 0)
        {
            return 0;
        }
        var builder = new BrepBuilder();
        Compound all = default;
        builder.MakeCompound(ref all);
        foreach (Face face in faces)
        {
            builder.Add(all, face);
        }
        return Kerf.Engine.Measurement.MassPropertiesBuilder.VolumeAbout(all, Tool.Pnt(faces.MinBy(static f => f.BoundsOrThrow(optimal: false).Size.Magnitude).AllVertices()[0]), 1e-7);
    }

    // Whether two results are the same as far as the features go: their volume, to well under the least feature's, and every
    // point the features are known by on both or neither
    private static bool Agrees(Shape right, Shape made, Shape plain, List<Feature> features)
    {
        if (!(Math.Abs(Apart(made, right)) <= Slack(features, Apart(right, plain))))
        {
            return false;
        }
        var onRight = new Made(right);
        var onMade = new Made(made);
        return features.All(f => f.Spots is { Count: > 0 } spots && spots.All(s => (onRight.State(s) == Containment.On) == (onMade.State(s) == Containment.On)));
    }

    // Whether a result is the part's blend with the features cut from it, or added to it, by points alone, as the Boolean takes several times as
    // long as the blend on a large part, and most results are right: every face the blend made lies on that blend's boundary,
    // and each feature's own points are on the result where they are inside the blend (a hollow's) or outside it (what
    // stands), and nowhere else. A ball that came to rest on a hollow's rim made a face that does not. The patches a
    // blend fits come out up to 2e-4 of its size apart from one part to the next, so a face may be off by as much as keeps the volume over
    // all such faces within what Agrees allows; not at all where the largest radius is given as nought
    private static bool MadeOf(Shape shape, Shape made, Shape blended, Made plain, Shape without, List<Feature> features, int way, double largest)
    {
        var there = new Made(made);
        Made? bare = null;
        foreach (Feature feature in features)
        {
            if (feature.Spots is not { Count: > 0 } spots)
            {
                return false;
            }
            foreach (Spot spot in spots)
            {
                Containment state = plain.State(spot);
                if (state != Containment.On && Stays(feature, spot, state) != (there.State(spot) == Containment.On))
                {
                    return false;
                }
            }
        }

        // One of a mixed feature is gone where the blend took it from the part without the feature, or buried it, and nowhere else
        bool Stays(Feature feature, Spot spot, Containment state) => !feature.Mixed ? state == (feature.Stands ? Containment.Out : Containment.In)
            : state != (way < 0 ? Containment.Out : Containment.In) || (bare ??= new Made(without)).State(spot) == state;

        // The blend's own faces: any other lies in a surface of the shape's, and ends where these do. Not their vertices, which may be
        // well off where a hollow's mouth only just crosses the blend's border
        var before = new HashSet<Surface?>(shape.AllFaces().Select(static f => Tool.Surface(f, out _)), ReferenceEqualityComparer.Instance);
        // A point on one of that blend's own faces is found there; the others need the point-in-solid test
        (FaceSurfaceAdaptor Surface, BoundingBox Box, Lazy<FClass2d> Inside)[] fresh = [.. blended.AllFaces().Where(f => !before.Contains(Tool.Surface(f, out _)))
            .Select(static f => (new FaceSurfaceAdaptor(f), f.BoundsOrThrow(optimal: false).Enlarged(Tolerance),
                                 new Lazy<FClass2d>(() => new FClass2d(ShapeCasts.Face(f.Oriented(Orientation.Forward)), 1e-9), LazyThreadSafetyMode.None)))];
        bool OnFresh(Spot s) => fresh.Any(f => f.Box.Contains(s.At) && Foot(f.Surface, s.At, out Point2D uv, out Point3D foot, out _)
            && (foot - s.At).Magnitude <= Tolerance && f.Inside.Value.Perform(uv) == Containment.In);
        var off = new List<Spot>();
        double area = 0;
        foreach (Face face in made.AllFaces().Where(f => !before.Contains(Tool.Surface(f, out _))))
        {
            var corners = new HashSet<Shape>(face.AllVertices().Select(static v => (Shape)v), ShapeHasher.Instance);
            if (SpotsOn(face, corners) is not { } spots)
            {
                return false;
            }
            int found = off.Count;
            off.AddRange(spots.Where(s => !OnFresh(s) && plain.State(s) != Containment.On));
            area += off.Count > found ? Integral.Area(face) : 0;
        }
        return off.Count == 0 || (largest > 0 && Math.Min(Slack(features, Apart(blended, without)) / area, FitOff * largest) is var near && off.All(s => plain.Beside(s, near)));
    }

    // Whether the features are still on the result's boundary
    private static bool Kept(List<Feature> features, Shape made)
    {
        var there = new Made(made);
        return features.All(f => Whole(f, there));
    }

    // Every point of its faces, but of one a ball can come to rest on only half: how much the ball took is the volume's to say. A feature
    // with no point to look for isn't known to be there (decision 86104)
    private static bool Whole(Feature feature, Made made) => feature.Spots is { Count: > 0 } spots
        && spots.GroupBy(static s => s.Face, ShapeHasher.Instance).All(own => feature.Leaning.Contains(own.Key)
            ? 2 * own.Count(s => made.State(s) == Containment.On) >= own.Count()
            : own.All(s => made.State(s) == Containment.On));

    // The points a feature is known by, on each of its faces: some inside it, and its vertices and the middles of its edges off the feet. A
    // dome or a half-round rib has none but on the foot, so those alone say nothing. Null where a face has no point inside it
    private static List<Spot>? SpotsOf(Feature feature)
    {
        var feet = new HashSet<Shape>(feature.FootEdges, ShapeHasher.Instance);
        feet.UnionWith(feature.Feet.SelectMany(static f => f.Foot.AllVertices()).Select(static v => (Shape)v));
        var spots = new List<Spot>();
        foreach (Shape face in feature.Faces)
        {
            if (SpotsOn(ShapeCasts.Face(face), feet) is not { } own)
            {
                return null;
            }
            spots.AddRange(own);
        }
        return spots;
    }

    // The cosine between a foot's face's outward normal and its support's past which it leans away from the edge
    private const double Leans = 0.01;

    // Points each way across a face
    private const int SpotsAcross = 3;

    private static List<Spot>? SpotsOn(Face given, HashSet<Shape> except)
    {
        Face face = ShapeCasts.Face(given.Oriented(Orientation.Forward));
        var spots = new List<Spot>();
        double tolerance = Math.Max(Tolerance, Tool.Tolerance(face));
        var surface = SurfaceOf(face);
        BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
        var inside = new Kerf.Engine.Topology.Adaptors.FClass2d(face, 1e-9);
        for (int i = 0; i < SpotsAcross; i++)
        {
            for (int j = 0; j < SpotsAcross; j++)
            {
                double u = u1 + (u2 - u1) * (i + 0.5) / SpotsAcross, v = v1 + (v2 - v1) * (j + 0.5) / SpotsAcross;
                if (inside.Perform(new Point2D(u, v)) == Containment.In)
                {
                    spots.Add(new Spot(given, surface.Value(u, v), tolerance));
                }
            }
        }
        if (spots.Count == 0)
        {
            Point3D at = default;
            Point2D uv = default;
            if (AlgoTools3D.PointInFace(face, ref at, ref uv, new IntersectionContext()) != 0)
            {
                return null;
            }
            spots.Add(new Spot(given, at, tolerance));
        }
        foreach (Edge edge in face.AllEdges())
        {
            if (!except.Contains(edge) && !Tool.Degenerated(edge))
            {
                Tool.Range(edge, out double first, out double last);
                spots.Add(new Spot(given, new EdgeCurveAdaptor(edge).Value((first + last) / 2), Math.Max(tolerance, Tool.Tolerance(edge))));
            }
        }
        foreach (Vertex vertex in face.AllVertices())
        {
            if (!except.Contains(vertex))
            {
                spots.Add(new Spot(given, Tool.Pnt(vertex), Math.Max(tolerance, Tool.Tolerance(vertex))));
            }
        }
        return spots;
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
            (r.Faces.Any(f => f.IsSame(support)) || !double.IsFinite(r.Reach)) && InReach(foot, r.Edge, r.Reach * (1 + 1e-9) + 10 * Tolerance)));
    }

    // Their boxes first: the distance of B-spline edges far apart took a second and more
    private static bool InReach(Wire foot, Edge edge, double reach) =>
        (!double.IsFinite(reach) || foot.BoundsOrThrow(optimal: false).Enlarged(reach).Intersects(edge.BoundsOrThrow(optimal: false))) && FootDistance(foot, edge) <= reach;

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

    // How far the blend's contact is from an edge on one of its two faces, where Contact is plain: by the one size, or of a chamfer by two lengths the one on
    // that face, whichever face it was given from. Null elsewhere, by a length and an angle, and for an edge a chain took with those asked for
    private static double? ContactOn(Face support, Neighbours neighbours, Edge edge, Asked blend)
    {
        if (Contact(neighbours, edge, blend) is not { } contact)
        {
            return null;
        }
        if (blend.Size is { } size)
        {
            return contact * size;
        }
        if (blend.ReachesOf is not ChamferKind { Options.Mode: ChamferMode.ByDistances } chamfers
            || chamfers.Edges.Where(e => e.Edge.IsSame(edge)).DistinctBy(static e => (e.Distance, e.SecondDistance, e.Angle, e.ReferenceFace)).ToArray() is not [{ Angle: null } given])
        {
            return null;
        }
        return support.IsSame(given.ReferenceFace ?? FilletOperations.FirstFaceOf(chamfers.Shape, edge)) ? given.Distance : given.SecondDistance ?? given.Distance;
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
                // One sunk in another's floor, or standing on its top, is part of it
                if (Hanging(support, foot) is { } feature && !features.Any(f => f.Faces.IsSupersetOf(feature.Faces)) && MakeSolid(feature))
                {
                    features.RemoveAll(f => f.Faces.IsSubsetOf(feature.Faces));
                    feature.Spots = SpotsOf(feature);
                    foreach ((Face under, Wire own) in feature.Feet)
                    {
                        foreach (Edge edge in own.AllEdges().Where(e => Openings(neighbours, e).Any(static c => c > Leans)))
                        {
                            feature.Leaning.UnionWith(neighbours.Faces(edge).Where(f => !f.IsSame(under)).Select(static f => (Shape)f));
                        }
                    }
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

    // How far the volumes of the part without the features and of theirs are from the part's: only the faces the features stand on or are
    // sunk in differ, whole there and in two pieces here, as the features' own faces count once each way. The volume of a whole part of 121 faces
    // took a third as long as its blend. By fixed points, near enough on most faces; where they aren't, the whole volumes say
    private static double Unmatched(List<Feature> features, Dictionary<Shape, Face> bare) => Bound([
        .. bare.Select(static b => ShapeCasts.Face(b.Value.Oriented(b.Key.Orientation))),
        .. bare.Select(static b => ShapeCasts.Face(b.Key.Reversed())),
        .. features.SelectMany(static f => f.Feet).Select(static f => ShapeCasts.Face(Cap(f.Support, f.Foot).Reversed()))]);

    // The failure where the check itself failed: nothing measured, so nothing here can fail too
    private static Diagnostic Unchecked(Asked blend) =>
        Diagnostic.Error(FilletDiagnostics.ReachesFeature, Start(blend) + ", and what it left of it couldn't be checked.")
            .WithShapes(blend.Edges.Select(static e => (Shape)e));

    // What is said of a round whose ball rests on a hollow's rim: right, and less than rounding before the hollow was cut gives
    private static Diagnostic RestsOnRim(Asked blend, Feature hollow) => Diagnostic.Info(FilletDiagnostics.RestsOnRim,
        $"The {blend.What} with a {SizeName(blend)} of {blend.Largest:G6} on {Edges(blend.Edges)} rests on the rim of the hollow at {At(Tool.Pnt(hollow.Feet[0].Foot.AllVertices()[0]))}, where the face beside the edge is open, and fills less there. Round the edge before cutting the hollow for the full round.")
        .WithShapes([.. hollow.FootEdges]);

    // The failure: which feature, and the size that keeps clear of it, where every edge beside its foot gives that
    private static Diagnostic Reaches(Shape shape, List<Feature> features, Asked blend, bool overlaps = false)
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
        // Of what is part hole and part boss, the part that is in the way, and where (decision 189608)
        (Edge Edge, Point3D At)? met = nearest.Mixed ? Met(nearest) : null;
        bool stands = met is { } part ? Turn(neighbours, part.Edge) != -1 : nearest.Stands;
        Point3D at = met?.At ?? Tool.Pnt(nearest.Feet[0].Foot.AllVertices()[0]);
        string what = stands ? "standing on" : "sunk in";
        string said = $"{start}: the one {what} it at {At(at)} " + (overlaps ? $"and the {blend.What} {Overlapping}"
            : met is not null && !stands ? $"runs into what stands there, and the {blend.What} couldn't be made with the two of them"
            : "would be left with part or all of its foot gone");
        bool known = limit is { } l && double.IsFinite(l) && l > Tolerance;
        // Above it a round can still build, its ball resting against the foot of what stands there (decisions 3186 and 86105)
        said += !known ? $".{(limit is not <= Tolerance ? KeepsClear(blend, at) : "")}"
            : overlaps ? $". A {size} under {limit:G6} keeps clear of it."
            : blend.What == "fillet" && stands ? $". A {size} under {limit:G6} keeps clear of it; one above that may still build where the round can rest against its foot."
            : $". A {size} under {limit:G6} keeps clear of it.";
        said += overlaps ? " " + Joins : "";
        Diagnostic failure = Diagnostic.Error(FilletDiagnostics.ReachesFeature, said)
            .WithShapes([.. blend.Edges.Select(static e => (Shape)e), .. features.SelectMany(static f => f.Faces)]);
        return known ? failure.WithValue(DiagnosticValue.Limit, limit!.Value) : failure;

        // The edge of its feet nearest to an edge blended beside it, and the point of it that is: of what stands there where the blend reaches that, as a
        // hole's mouth nearer to it is no bar
        (Edge Edge, Point3D At)? Met(Feature feature)
        {
            (Edge, Point3D)? first = null;
            (bool Hole, double Far) least = (true, double.PositiveInfinity);
            foreach ((Face support, Wire foot) in feature.Feet)
            {
                foreach ((Edge blended, double loosely) in blend.Reaches.Where(r => neighbours.Faces(r.Edge).Any(f => f.IsSame(support))))
                {
                    double reach = ContactOn(support, neighbours, blended, blend) is { } contact ? contact - Tolerance : loosely;
                    foreach (Edge edge in foot.AllEdges())
                    {
                        if (new DistanceShapeShape(edge, blended) is { IsDone: true } apart
                            && (Hole: Turn(neighbours, edge) == -1 || apart.Value() >= reach, Far: apart.Value()) is var far && far.CompareTo(least) < 0)
                        {
                            (least, first) = (far, (edge, apart.PointOnShape1(1)));
                        }
                    }
                }
            }
            return first;
        }
    }
}
