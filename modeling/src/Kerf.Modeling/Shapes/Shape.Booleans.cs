using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Healing;
using Kerf.Measurement;

namespace Kerf.Modeling;

public static partial class ShapeExtensions
{
    /// <summary>A boolean operation, its result one shape or, of a kind of shape less than a compound, a compound of its pieces.</summary>
    internal static Shape BoolOp(IEnumerable<Shape> args, IEnumerable<Shape> tools, BooleanKind operation, BooleanOptions? options = null) =>
        InFrame.Run(BoolOpNear, WarningLog.OpenIn, (IReadOnlyList<Shape>)[.. args], (IReadOnlyList<Shape>)[.. tools], operation, options);

    [NearOrigin]
    private static Shape BoolOpNear(IReadOnlyList<Shape> args, IReadOnlyList<Shape> tools, BooleanKind operation, BooleanOptions? options)
    {
        // Its checks, of the result as cleaned and as made and of each made again, share their faces' work (the kernel's
        // decision 3124)
        using var checks = BooleanChecks.Use();
        // A mesh takes part as the solid it bounds (Swarf's request 38), or the Boolean fails saying why it bounds none
        var argList = args.Select(Meshes.AsSolid).ToList();
        var toolList = tools.Select(Meshes.AsSolid).ToList();
        var highest = argList.Concat(toolList).Select(OrderOf).Max();

        var arg = argList.Where(o => !TopoUtil.IsNothing(o)).ToList();
        var tool = toolList.Where(o => !TopoUtil.IsNothing(o)).ToList();

        // Operations with zero shapes
        Shape? topoResult = null;
        switch (operation)
        {
            case BooleanKind.Cut:
                if (arg.Count == 0)   // nothing less anything is still nothing
                    return default;
                if (tool.Count == 0)
                    topoResult = arg.Count == 1 ? arg[0] : TopoUtil.MakeCompound(arg);
                break;
            case BooleanKind.Fuse:
                if (tool.Count == 0)
                    topoResult = arg.Count == 1 ? arg[0] : TopoUtil.MakeCompound(arg);
                else if (arg.Count == 0)
                    topoResult = tool.Count == 1 ? tool[0] : TopoUtil.MakeCompound(tool);
                break;
            case BooleanKind.Common:
                if (tool.Count == 0 || arg.Count == 0)
                    return default;
                break;
        }

        // The arguments were there before and the tools are brought in. An empty record means every input
        // sub-shape came through untouched, which is what the shortcuts above produce
        var history = new ModelHistory(arg, tool);
        // Whether the kernel gave the result only because it proved it, after an attempt met a curve that ran away: another made
        // in its place is kept only if the kernel says the same of it (kernel decisions 86705 and 87407)
        bool proved = false;
        if (topoResult is not { } result)
        {
            // Non-destructive: where an input needs a larger tolerance, OCCT copies it rather than changing it
            var engine = TopoUtil.Boolean(operation, arg, tool, options);
            var built = Failures.Get(engine, () => $"{TopoUtil.BooleanName(operation)} of {Names(argList)} with {Names(toolList)}");
            // The kernel made it again to close its faces' gaps, which is slow, and says why (kernel decision 3022)
            foreach (var diagnostic in engine.Diagnostics)
            {
                if (diagnostic.Code == BooleanDiagnostics.MadeAgainClosed || diagnostic.Code == BooleanDiagnostics.CurveRanAway)
                    WarningLog.Raise(diagnostic);
                proved |= diagnostic.Code == BooleanDiagnostics.CurveRanAway;
            }
            result = TopoUtil.Downcast(built.Shape);
            history = ModelHistory.FromHistory(built.History, arg, tool);
        }

        // A shortcut above made nothing, so has nothing new to check
        bool made = topoResult is null;
        Diagnostic? wrong = null;
        ModelingException? invalid = null;
        try
        {
            (result, history, wrong) = Finish(operation, arg, tool, options, result, history, made, proved: false);
        }
        catch (ModelingException failure) when (made && RuleOf(operation) is not null)
        {
            // An invalid result is made again as a wrong one is, and fails as it did if that doesn't mend it (decision 2366)
            invalid = failure;
        }
        if (wrong is not null || invalid is not null)
        {
            // Made again as the kernel's checked Booleans are, the other way round, then with a fuzzy value, then with its
            // crossings held apart (decisions 1937, 2103 and 2364), its warning passed on; what that makes is cleaned and
            // checked as the first was
            var retried = BooleanOperations.RetryWithVolumeCheck(RuleOf(operation)!.Value, arg, tool, (options ?? BooleanOptions.Default) with { Simplify = false, CheckResult = true });
            // A bug met turning the seams or spheres on the way (kerf.engine-fault carrying turning) is said as itself, not
            // as the first result's error; any other failure as before (the split lane's review 6, S1)
            if (!retried.TryGetValue(out var again))
                throw Failures.Faulted(retried, () => $"{TopoUtil.BooleanName(operation)} of {Names(argList)} with {Names(toolList)}")
                      ?? invalid ?? Failures.Wrong(result, wrong!);
            if (proved && !retried.Diagnostics.Any(static d => d.Code == BooleanDiagnostics.CurveRanAway))
                throw invalid ?? Failures.Wrong(result, wrong!);
            foreach (var diagnostic in retried.Diagnostics)
                if (!diagnostic.IsError)
                    WarningLog.Raise(diagnostic);
            (result, history, _) = Finish(operation, arg, tool, options, TopoUtil.Downcast(again.Shape),
                                          ModelHistory.FromHistory(again.History, arg, tool), made, proved: true);
        }

        // A result right only to a tolerance grown over a sphere's pole, where an input's pole lies on the other inputs, is made
        // again with the spheres turned, their poles away from where the inputs cross, and kept if that's checked right without
        // the growth (kernel decision 2820); cleaned and checked as the first was
        var turned = made && !proved && wrong is null && invalid is null && RuleOf(operation) is { } overPole
            ? BooleanOperations.RetryWithSpheresTurned(overPole, arg, tool, result, (options ?? BooleanOptions.Default) with { Simplify = false, CheckResult = true })
            : null;
        // Its warnings are raised whether or not it was made again: one not made carries a fit kept past its tolerance on the
        // way (kernel decision 3010)
        foreach (var diagnostic in turned?.Diagnostics ?? [])
            if (!diagnostic.IsError)
                WarningLog.Raise(diagnostic);
        // A bug met turning the spheres fails the Boolean: the first result, kept, would be unchecked over the poles (the
        // split lane's review 5, M1: spheres 1e-3 apart, the common the whole first sphere); only the turning's (review 6, S1)
        if (turned is { } faultedTurn && Failures.Faulted(faultedTurn, () => $"{TopoUtil.BooleanName(operation)} of {Names(argList)} with {Names(toolList)}") is { } fault)
            throw fault;
        // The first result couldn't be proved right after the retry met a curve that ran away (kernel decision 86705)
        if (turned is { } unproved && unproved.TryGetInvalid(out _))
            throw Failures.Wrong(result, unproved.Error!);
        if (turned is { } turnedResult && turnedResult.TryGetValue(out var turnedBuilt))
        {
            (result, history, _) = Finish(operation, arg, tool, options, TopoUtil.Downcast(turnedBuilt.Shape),
                                          ModelHistory.FromHistory(turnedBuilt.History, arg, tool), made, proved: true);
        }

        // Where the result's tolerance grew far past its inputs', it is said (kernel decision 2955)
        if (made && RuleOf(operation) is not null && BooleanOperations.CheckToleranceGrowth(arg, tool, result) is { } grown)
            WarningLog.Raise(grown);

        // Remove an unnecessary compound around a single shape
        if (result.IsCompound())
            result = TopoUtil.UnwrapCompound((Compound)result);

        if (result.IsCompound() && highest != 4)
        {
            var pieces = TopoUtil.TopLevelShapes(result);
            foreach (var piece in pieces)
                piece.MadeBy(history);
            return ((Shape)TopoUtil.MakeCompound(pieces)).MadeBy(history);
        }
        return result.MadeBy(history);
    }

    /// <summary>
    /// A Boolean's result cleaned and checked: the clean left out where it would spoil a good result, and the error if its volume
    /// proves it wrong. <paramref name="proved"/> says the kernel has already proved it right before the clean, so a clean that
    /// changes its volume is left out without checking it again.
    /// </summary>
    private static (Shape Result, ModelHistory History, Diagnostic? Wrong) Finish(BooleanKind operation, List<Shape> arg, List<Shape> tool,
        BooleanOptions? options, Shape result, ModelHistory history, bool made, bool proved)
    {
        string what = $"The {TopoUtil.BooleanName(operation)}'s result";
        var (uncleaned, uncleanedHistory) = (result, history);
        var simplified = result.Simplify(CleanOptions);
        if (simplified.TryGetValue(out var unified))
        {
            var cleaned = TopoUtil.Downcast(unified.Shape);
            var report = made ? cleaned.Validate() : null;
            // Cleaning is only tidying, so a clean that spoils a good result is left out (unit 11R: 8 of the 600 cases
            // of the Boolean suites)
            if (report is { IsValid: false } && result.Validate().IsValid)
                WarningLog.Raise(ModelingDiagnostics.NotCleaned, "Boolean operation unable to clean: that would make its result invalid");
            else
            {
                if (report is { IsValid: false })
                    throw Failures.Invalid(cleaned, report, what);
                result = cleaned;
                history = history.Merge(ModelHistory.FromHistory(unified.History, [uncleaned]));
                // The clean kept, its warnings are the step's (decision 3033)
                Failures.Keep(simplified);
            }
        }
        else
        {
            WarningLog.Raise(ModelingDiagnostics.NotCleaned, "Boolean operation unable to clean");
            if (made)
                result = Failures.Valid(result, what);
        }

        return Checked(operation, arg, tool, options, result, history, uncleaned, uncleanedHistory, made, proved);
    }

    /// <summary>
    /// The check of a Boolean's result after its clean: <paramref name="result"/> as cleaned and <paramref name="uncleaned"/> as
    /// made (the same shape where the clean was left out).
    /// </summary>
    internal static (Shape Result, ModelHistory History, Diagnostic? Wrong) Checked(BooleanKind operation, List<Shape> arg, List<Shape> tool,
        BooleanOptions? options, Shape result, ModelHistory history, Shape uncleaned, ModelHistory uncleanedHistory, bool made, bool proved)
    {
        // A valid shape can still be the wrong one, and its volume can prove it (decision 1860). As above, a clean that spoils
        // a good result is left out. One the kernel proved right isn't checked again unless the clean changed it
        if (made && !(proved && result.IsSame(uncleaned)) && RuleOf(operation) is { } rule
            && BooleanVolumes.Check(rule, arg, tool, result, options?.FuzzyTolerance ?? 0) is { } wrong)
        {
            // The result as made stands in only if it's valid too: a sphere less a box over half of it, as made, was invalid with a
            // vertex of 49.9, which no point of the check could see past, and was returned (kernel decision 2944)
            if (result.IsSame(uncleaned) || !proved && BooleanVolumes.Check(rule, arg, tool, uncleaned, options?.FuzzyTolerance ?? 0) is not null
                || !uncleaned.Validate().IsValid)
                return (result, history, wrong);
            WarningLog.Raise(ModelingDiagnostics.NotCleaned, "Boolean operation unable to clean: that would change its result's volume");
            return (uncleaned, uncleanedHistory, null);
        }

        // The check measures against the result's own tolerance, so a clean that raises it can pass what the result as made
        // wouldn't: equal cylinders of radius 50000, 2e-8 short of crossing, whose cut removed nothing and was wrong by the
        // check, cleaned into the whole cylinder with a vertex of tolerance 236, which passed, 74% out (decision 2277). A clean
        // is only tidying and can't make a wrong result right, so where it at least doubles the tolerance the result as made is
        // what's checked; and one the kernel proved right keeps its clean only if its volume is the same
        if (made && !result.IsSame(uncleaned) && RuleOf(operation) is { } asMade && LargestTolerance(result) > 2 * LargestTolerance(uncleaned))
        {
            if (!proved)
            {
                if (BooleanVolumes.Check(asMade, arg, tool, uncleaned, options?.FuzzyTolerance ?? 0) is { } wrongAsMade)
                    return (uncleaned, uncleanedHistory, wrongAsMade);
            }
            else
            {
                // A volume the kernel couldn't confirm is NaN here, which keeps the result as made (decision 2460)
                double cleanedVolume = Unconfirmed(result.IntegrateVolume()), asMadeVolume = Unconfirmed(uncleaned.IntegrateVolume());
                if (!(Math.Abs(cleanedVolume - asMadeVolume) <= 1e-6 * Math.Max(Math.Abs(cleanedVolume), Math.Abs(asMadeVolume))))
                {
                    WarningLog.Raise(ModelingDiagnostics.NotCleaned, "Boolean operation unable to clean: that would change its result's volume");
                    return (uncleaned, uncleanedHistory, null);
                }
            }
        }
        return (result, history, null);
    }

    private static double LargestTolerance(Shape shape)
    {
        double largest = 0;
        foreach (var vertex in shape.AllVertices())
            largest = Math.Max(largest, vertex.Tolerance);
        return largest;
    }

    private static global::Kerf.Booleans.BooleanKind? RuleOf(BooleanKind operation) => operation switch
    {
        BooleanKind.Common => global::Kerf.Booleans.BooleanKind.Intersect,
        BooleanKind.Cut => global::Kerf.Booleans.BooleanKind.Cut,
        BooleanKind.Fuse => global::Kerf.Booleans.BooleanKind.Fuse,
        _ => null,
    };

    /// <summary>A boolean operation whose pieces are returned as a list, empty for nothing.</summary>
    internal static ShapeList<Shape> BoolOpList(IEnumerable<Shape> args, IEnumerable<Shape> tools, BooleanKind operation)
    {
        var result = BoolOp(args, tools, operation);
        if (TopoUtil.IsNothing(result))
            return [];
        if (result.IsCompound())
        {
            // The same operation made them all
            var record = result.History;
            var pieces = result.TopLevelShapes();
            foreach (var piece in pieces)
                piece.MadeBy(record);
            return pieces;
        }
        return [result];
    }

    extension<TSelf>(TSelf self) where TSelf : IShape
    {
        /// <summary>This shape with <paramref name="toCut"/> removed. The result may be of another type.</summary>
        // Internal since unit ERR (decision 3032): a Boolean on kernel shapes has nowhere to carry its warnings; the
        // kernel's BooleanOperations, which return a Result, and the algebra's Part, Sketch and Curve are the public ones
        internal Shape Cut(params IEnumerable<Shape> toCut) => BoolOp([self.AsShape()], toCut, BooleanKind.Cut);

        /// <summary>As the other forms of <c>Cut</c>. <paramref name="parallelVolumes"/> integrates the volumes its check measures on several threads (true) or one (false), the
        /// result the same either way; null follows <see cref="ParallelVolumes"/>, off unless a scope turns it on (decision 2092).</summary>
        internal Shape Cut<T>(IEnumerable<T> toCut, bool? parallelVolumes = null) where T : IShape
        {
            using ParallelVolumes.Scope parallel = TopoUtil.ParallelVolumesFor(parallelVolumes);
            return BoolOp([self.AsShape()], toCut.Select(s => s.AsShape()), BooleanKind.Cut);
        }

        /// <summary>As the other forms of <c>Fuse</c>.</summary>
        internal Shape Fuse<T>(IEnumerable<T> toFuse, bool coincidentFaces = false, double? tolerance = null, bool? parallelVolumes = null) where T : IShape =>
            self.Fuse(toFuse.Select(s => s.AsShape()), coincidentFaces, tolerance, parallelVolumes);

        /// <summary>
        /// This shape fused with <paramref name="toFuse"/>. <paramref name="coincidentFaces"/> speeds up shapes that only touch;
        /// <paramref name="tolerance"/> sets a fuzzy value. The result may be of another type.
        /// <paramref name="parallelVolumes"/> integrates the volumes its check measures on several threads (true) or one (false), the
        /// result the same either way; null follows <see cref="ParallelVolumes"/>, off unless a scope turns it on (decision 2092).
        /// </summary>
        internal Shape Fuse(IEnumerable<Shape> toFuse, bool coincidentFaces = false, double? tolerance = null, bool? parallelVolumes = null)
        {
            using ParallelVolumes.Scope parallel = TopoUtil.ParallelVolumesFor(parallelVolumes);
            var options = new BooleanOptions
            {
                CoincidentFaces = coincidentFaces ? CoincidentFaces.Partial : CoincidentFaces.None,
                FuzzyTolerance = tolerance is { } tol && tol != 0 ? tol : 0,
            };
            return BoolOp([self.AsShape()], toFuse, BooleanKind.Fuse, options);
        }

        /// <summary>As the other forms of <c>Fuse</c>.</summary>
        internal Shape Fuse(params Shape[] toFuse) => self.Fuse((IEnumerable<Shape>)toFuse);

        /// <summary>
        /// Where this shape's body meets (overlaps or crosses) <paramref name="toIntersect"/>: shapes or geometry objects
        /// (<see cref="Point3D"/>, <see cref="Placement"/>, <see cref="Axis3D"/>, <see cref="Frame3D"/>), each of which converts to a <see cref="CurveExtent"/>.
        /// </summary>
        /// <remarks>
        /// Several arguments are chained: <c>c.Intersect(s1, s2)</c> is c ∩ s1 ∩ s2. A compound argument distributes:
        /// <c>c.Intersect(Compound([s1, s2]))</c> is (c ∩ s1) ∪ (c ∩ s2). <paramref name="includeTouched"/> adds contacts at the
        /// boundary without interior overlap (only where solids are involved). <paramref name="parallelVolumes"/> integrates the volumes its check measures on several threads (true) or one (false), the
        /// result the same either way; null follows <see cref="ParallelVolumes"/>, off unless a scope turns it on (decision 2092).
        /// </remarks>
        internal ShapeList<Shape> Intersect(IEnumerable<CurveExtent> toIntersect, double tolerance = 1e-6, bool includeTouched = false,
                                          bool? parallelVolumes = null)
        {
            using ParallelVolumes.Scope parallel = TopoUtil.ParallelVolumesFor(parallelVolumes);
            // A mesh, wherever it is held, takes part as the solid it bounds (the kernel's decision 2808), before the
            // compounds are taken apart below
            var list = toIntersect.Select(o => new PlaceOrShape(o.Held(nameof(toIntersect)) is Shape shape ? Meshes.AsSolid(shape) : o.Target)).ToList();
            if (list.Count == 0 || self.IsEmpty)
                return [];
            if (list.Any(o => o.Held is IShape { IsEmpty: true }))
                return [];
            return InFrame.Run(IntersectNear, WarningLog.OpenIn, Meshes.AsSolid(self.AsShape()), (IReadOnlyList<PlaceOrShape>)list, tolerance, includeTouched);
        }

        /// <summary>As the other forms of <c>Intersect</c>.</summary>
        internal ShapeList<Shape> Intersect(params CurveExtent[] toIntersect) => self.Intersect((IEnumerable<CurveExtent>)toIntersect);

        /// <summary>As the other forms of <c>Intersect</c>, with shapes alone.</summary>
        internal ShapeList<Shape> Intersect(IEnumerable<Shape> toIntersect, double tolerance = 1e-6, bool includeTouched = false,
                                          bool? parallelVolumes = null) =>
            self.Intersect(toIntersect.Select(s => (CurveExtent)s), tolerance, includeTouched, parallelVolumes);

        /// <summary>
        /// The vertices and edges where this shape and <paramref name="other"/> cross (<c>BRepAlgoAPI_Section</c>).
        /// </summary>
        internal (ShapeList<Vertex> Vertices, ShapeList<Edge> Edges) OcpSection(Shape other)
        {
            if (self.IsEmpty || other.IsEmpty)
                return ([], []);
            // Non-destructive, so the inputs' tolerances are left alone; approximated, with the edges' curves on the faces
            var result = Failures.Get(TopoUtil.Boolean(BooleanKind.Section, [self.AsShape()], [other], ShapeExtensions.ApproximatedSection),
                                      () => "section").Shape;

            var vertices = new List<Vertex>();
            foreach (var vertex in TopoUtil.Explore(result, ShapeKind.Vertex))
                vertices.Add((Vertex)(vertex));
            var edges = new List<Edge>();
            foreach (var edge in TopoUtil.Explore(result, ShapeKind.Edge))
                edges.Add((Edge)(edge));
            return (new ShapeList<Vertex>(vertices.Distinct(ShapeComparer<Vertex>.Same)), new ShapeList<Edge>(edges));
        }

        /// <summary>Splits this shape with a plane, keeping the pieces <paramref name="keep"/> says (not Both: see <c>SplitBoth</c>).</summary>
        public ShapeList<Shape> Split(Frame3D tool, Keep keep = Keep.Top) => self.SplitCore(tool, keep).Kept;

        /// <summary>Splits this shape with a face or shell, keeping the pieces <paramref name="keep"/> says.</summary>
        /// <remarks>
        /// A solid piece's side is read from its own faces on the splitter: on top where they face against the splitter's
        /// normal (decision 3358). One against the splitter from both sides is on neither, and one a curved
        /// splitter didn't reach has none: <see cref="Keep.Top"/>, <see cref="Keep.Bottom"/> and <see cref="Keep.Both"/> throw
        /// <see cref="ModelingException"/> (<see cref="ModelingDiagnostics.SplitNoSide"/>, <see cref="ModelingDiagnostics.NotSplit"/>),
        /// as does one against a splitter face whose way round couldn't be told (<see cref="ModelingDiagnostics.SplitSideUnknown"/>).
        /// A piece a planar splitter didn't reach is sorted by its plane; a face or edge a curved one didn't reach, by its
        /// half-space.
        /// </remarks>
        public ShapeList<Shape> Split(Shape tool, Keep keep = Keep.Top) => self.SplitCore(tool, keep).Kept;

        /// <summary>Splits this shape, returning the pieces on top of the tool and those beneath it.</summary>
        public (ShapeList<Shape> Top, ShapeList<Shape> Bottom) SplitBoth(Frame3D tool)
        {
            var (_, top, bottom) = self.SplitCore(tool, Keep.Both);
            return (top, bottom);
        }

        /// <summary>As the other forms of <c>SplitBoth</c>.</summary>
        public (ShapeList<Shape> Top, ShapeList<Shape> Bottom) SplitBoth(Shape tool)
        {
            var (_, top, bottom) = self.SplitCore(tool, Keep.Both);
            return (top, bottom);
        }

        /// <summary>
        /// The split: the pieces kept (all of them for <see cref="Keep.All"/>), and those on top of and beneath the tool.
        /// build123d returns one shape, a list or the zero of the class; here a side with nothing on it is an empty list.
        /// </summary>
        private (ShapeList<Shape> Kept, ShapeList<Shape> Top, ShapeList<Shape> Bottom) SplitCore(object tool, Keep keep)
        {
            if (keep is Keep.Inside or Keep.Outside)
                throw new LayerArgumentException($"{keep} is invalid: a split keeps Top, Bottom, Both or All.", nameof(keep));
            var sorted = self.SplitSorted(tool, sort: keep != Keep.All);
            sorted.ThrowIfWrong();
            if (keep == Keep.All)
                return (sorted.Pieces, [], []);
            // A piece with no side isn't put on one (decision 3358)
            if (sorted.Unsided.Count > 0)
                throw NoSide(sorted.Unsided[0], "the shape", (tool as IShape)?.AsShape());
            var (top, bottom) = (sorted.Top, sorted.Bottom);
            return keep switch
            {
                Keep.Top => (top, top, bottom),
                Keep.Bottom => (bottom, top, bottom),
                _ => ([.. top, .. bottom], top, bottom),
            };
        }

        /// <summary>
        /// The pieces of a split by a plane, face or shell, in the kernel's order, and (where <paramref name="sort"/>) sorted by
        /// side: those on top of the tool, those beneath it, and those on neither (decision 3358).
        /// </summary>
        /// <remarks>
        /// A plane sorts a piece by its centre of mass. A face or shell sorts a solid piece by the piece's own faces on it
        /// (<see cref="SplitSides"/>): a piece against it from both sides is on neither. A piece it didn't reach, and a piece
        /// that isn't a solid, is sorted by the splitter's plane where the splitter is planar (its faces' normals agreeing) and
        /// the plane doesn't pass through the piece; otherwise a solid is on neither side, and a face or edge is sorted by the
        /// splitter's half-space, as before.
        /// </remarks>
        internal SortedSplit SplitSorted(object tool, bool sort = true)
        {
            if (tool is IShape { IsEmpty: true })
                throw new LayerArgumentException("Can't split with an empty tool");
            if (self.IsEmpty)   // nothing to split; nothing on either side
                return new SortedSplit([], [], [], []);

            return InFrame.Run(SplitSortedNear, WarningLog.OpenIn, self.AsShape(), new PlaceOrShape(tool), sort);
        }
    }

    [NearOrigin]
    private static SortedSplit SplitSortedNear(Shape shape, PlaceOrShape splitter, bool sort)
    {
        object tool = splitter.Held;
        var trimTool = tool switch
        {
            Frame3D p => ShapeExtensions.MakePlaneFace(p),
            IShape s => s.AsShape(),
            _ => throw new LayerArgumentException($"Can't split with a {tool.GetType().Name}"),
        };
        // A mesh is split as the solid it bounds (the kernel's decision 2808)
        var whole = Meshes.AsSolid(shape);
        var split = Failures.Get(TopoUtil.Boolean(BooleanKind.Split, [whole], [trimTool]), () => TopoUtil.BooleanName(BooleanKind.Split));
        // The pieces are proved the solids divided, whatever is kept: a solid's pieces summing to its volume, none inside out,
        // and none across a plane face of the splitter that covers it, two pieces left as one, which a plane within a few
        // tolerances of a seam made, a success (kernel decision 3344). A plane's split fails here; a face's or
        // shell's carries the error, for Operations.Split to give after its own proof of the pieces (decision 3356)
        var wrong = BooleanOperations.CheckSplit([whole], [trimTool], split);
        var splitResult = TopoUtil.Downcast(split.Shape);
        if (splitResult.IsCompound())
            splitResult = TopoUtil.UnwrapCompound((Compound)splitResult);
        var pieces = TopoUtil.TopLevelShapes(splitResult);
        if (wrong is not null && tool is Frame3D)
        {
            // A solid given inside out fails as the input's fault first (decision 3410), as the face's split's WholeOf does
            // before its pieces' error: its pieces are inside out too, which the check calls a wrong split. Only on this
            // failing path, so a split that passes the check proves each piece once, below
            foreach (var piece in pieces)
            {
                if (TopoUtil.Dim(piece) == 3)
                    ThrowIfInsideOut(shape, piece, TopoUtil.Measuring("volume", () => TopoUtil.VolumeAtHome(piece)));
            }
            throw Failures.Wrong(split.Shape, wrong);
        }
        // Each piece noted with the split's record, for an operation that reads it back (an extrusion up to a face)
        if (HistoryLog.Current is not null)
        {
            var record = ModelHistory.FromHistory(split.History, [whole], [trimTool]);
            foreach (var piece in pieces)
                piece.MadeBy(record);
        }
        var all = new ShapeList<Shape>(pieces);
        // A plane split's pieces are proved as a Boolean's result is, whatever is kept (decision 3410): each
        // valid, or the kernel's validity error, and none inside out, which only a solid given inside out makes
        var centres = tool is Frame3D ? new Point3D[pieces.Count] : null;
        if (centres is not null)
        {
            for (int i = 0; i < pieces.Count; i++)
                centres[i] = ProvedPiece(shape, pieces[i], centre: sort);
        }
        if (!sort)
            return new SortedSplit(all, [], [], [], wrong);

        var tops = new List<Shape>();
        var bottoms = new List<Shape>();
        var unsided = new List<UnsidedPiece>();
        if (tool is Frame3D plane)
        {
            // A piece lies wholly on one side of the plane and so does its centre of mass. Its geometric centre
            // need not: that of a curved face is the middle of its surface, trimmed away or not.
            for (int i = 0; i < pieces.Count; i++)
                (plane.ToLocalCoordinates(centres![i]).Z >= 0 ? tops : bottoms).Add(pieces[i]);
            return new SortedSplit(all, new(tops), new(bottoms), unsided, wrong);
        }

        var sides = new SplitSides(trimTool, split.History);
        Shape? halfSpace = null;
        foreach (var part in pieces)
        {
            var (side, against) = part.Type == ShapeKind.Solid ? sides.SideOf(part) : (SplitSide.None, []);
            if (side == SplitSide.None)
            {
                if (PlaneSide(part, trimTool) is { } onTop)
                    side = onTop ? SplitSide.Top : SplitSide.Bottom;
                else if (part.Type != ShapeKind.Solid)
                    side = OnHalfSpace(part, halfSpace ??= SplitHalfSpace(trimTool)) ? SplitSide.Top : SplitSide.Bottom;
            }
            switch (side)
            {
                case SplitSide.Top: tops.Add(part); break;
                case SplitSide.Bottom: bottoms.Add(part); break;
                default: unsided.Add(new UnsidedPiece(part, against, side)); break;
            }
        }
        return new SortedSplit(all, new(tops), new(bottoms), unsided, wrong);
    }

    /// <summary>
    /// The pieces of a split: every one in the kernel's order; and, where sorted, those on top of the tool, those beneath it,
    /// and those on neither side; and, for a split by a face or shell, the error if the pieces aren't the solids divided
    /// (kernel decision 3344), raised by whoever returns them.
    /// </summary>
    internal readonly record struct SortedSplit(ShapeList<Shape> Pieces, ShapeList<Shape> Top, ShapeList<Shape> Bottom,
                                                IReadOnlyList<UnsidedPiece> Unsided, Diagnostic? Wrong = null)
    {
        /// <summary>The split moved by <paramref name="by"/>.</summary>
        internal SortedSplit Moved(Passage by)
        {
            ShapeList<Shape> All(ShapeList<Shape> pieces) => new(pieces.Select(p => Relocation.Of(p, by)));
            return new(All(Pieces), All(Top), All(Bottom),
                       [.. Unsided.Select(u => u with { Piece = Relocation.Of(u.Piece, by), Against = [.. u.Against.Select(f => Relocation.Of(f, by))] })], Wrong?.Relocated(by));
        }

        /// <summary>Throws <see cref="Wrong"/>, carrying the pieces, if there is one.</summary>
        internal void ThrowIfWrong()
        {
            if (Wrong is { } wrong)
                throw Failures.Wrong((Shape)TopoUtil.MakeCompound(Pieces), wrong);
        }
    }

    /// <summary>
    /// A piece of a split with no side, the splitter faces it lies against (none where the splitter didn't reach it), and
    /// why: <see cref="SplitSide.Unsided"/> against the splitter from both sides, <see cref="SplitSide.Unknown"/> against a
    /// face whose way round couldn't be told, <see cref="SplitSide.None"/> not reached.
    /// </summary>
    internal readonly record struct UnsidedPiece(Shape Piece, IReadOnlyList<Face> Against, SplitSide Why)
    {
        /// <summary>Its code: <see cref="ModelingDiagnostics.NotSplit"/> where the splitter didn't reach it,
        /// <see cref="ModelingDiagnostics.SplitSideUnknown"/> where a face's way round couldn't be told, otherwise
        /// <see cref="ModelingDiagnostics.SplitNoSide"/>.</summary>
        internal DiagnosticCode Code => Against.Count == 0 ? ModelingDiagnostics.NotSplit
            : Why == SplitSide.Unknown ? ModelingDiagnostics.SplitSideUnknown : ModelingDiagnostics.SplitNoSide;

        /// <summary>What it is told, of the piece of <paramref name="what"/>: where it is, and why it has no side.</summary>
        internal string Message(string what)
        {
            string at = $"the piece of {what} at {Point(Piece)}";
            string faces = $"{(Against.Count == 1 ? "its face" : $"{Against.Count} of its faces")} at {string.Join(", ", Against.Select(f => Point(f.AsShape())))}";
            return Against.Count == 0
                ? $"The face or shell to split by doesn't reach {at}, and can't say which side of it that lies on (a curved splitter, or a planar one whose faces' normals disagree), so there is no side of it to keep. Keep.All returns the pieces."
                : Why == SplitSide.Unknown
                    ? $"Which side of the face or shell to split by {at} lies on couldn't be told: no point inside the piece's face on the splitter ({faces}) was found to compare the two faces' normals at, so no side is given rather than a guess. Keep.All returns the pieces."
                    : $"{char.ToUpperInvariant(at[0])}{at[1..]} lies against the face or shell to split by from both sides ({faces}), so it is on neither side: a sheet twisted through the solid, or a shell whose faces' normals disagree, has no top there. Keep.All returns the pieces.";
        }

        /// <summary>Its shapes: the solid split where given, the piece, the splitter faces it lies against, the splitter.</summary>
        internal Shape[] Shapes(Shape? solid, Shape? by) =>
            [.. solid is { } s ? [s] : Array.Empty<Shape>(), Piece, .. Against.Select(f => f.AsShape()), .. by is { } b ? [b] : Array.Empty<Shape>()];
    }

    /// <summary>The failure for a piece of a split with no side, as <see cref="UnsidedPiece"/> gives its code and message.</summary>
    internal static Exception NoSide(UnsidedPiece unsided, string what, Shape? by, Shape? solid = null) =>
        Failures.Expected(unsided.Code, unsided.Message(what), shapes: unsided.Shapes(solid, by));

    [NearOrigin]
    private static ShapeList<Shape> IntersectNear(Shape shape, IReadOnlyList<PlaceOrShape> others, double tolerance, bool includeTouched)
    {
        var commonSet = new List<Shape> { shape };
        foreach (var other in others)
        {
            var nextSet = new List<Shape>();
            foreach (var obj in commonSet)
                if (IntersectOne(obj, other.Held, tolerance, includeTouched) is { Count: > 0 } result)
                    nextSet.AddRange(result.Expand());
            if (nextSet.Count == 0)
                return [];   // chained: if any step finds nothing, there is nothing
            commonSet = nextSet.Distinct(ShapeComparer.Same).ToList();
        }
        return new ShapeList<Shape>(commonSet);
    }

    // A shape named by the centre of its box, as a maker finds it
    private static string Point(Shape shape) => Formatting.Point(shape.BoxWithWarnings().Center);

    /// <summary>The one plane a planar face or shell lies in, or null for a curved splitter (or faces in several planes).</summary>
    internal static Frame3D? PlaneOf(Shape splitter)
    {
        var faces = splitter.Faces();
        if (faces.Count == 0 || faces.Any(f => !f.TryGetPlane(out _)))
            return null;
        var plane = Frame3D.Of(faces[0]);
        return faces.All(f => Math.Abs(plane.ToLocalCoordinates(f.Center()).Z) <= Constants.Tolerance && Frame3D.Of(f).ZDirection.ToVector().Cross(plane.ZDirection).Magnitude <= 1e-9)
            ? plane : null;
    }

    /// <summary>Whether a plane passes through a solid: its whole plane divides it (one only touching it, a line ending on it,
    /// lies on a side).</summary>
    internal static bool PlaneDivides(Shape piece, Frame3D plane)
    {
        var (top, bottom) = piece.SplitBoth(plane);
        return top.Count > 0 && bottom.Count > 0;
    }

    // The side of a planar splitter a piece lies on, by the splitter's plane, where the splitter is planar, its faces' normals
    // agree, and the plane doesn't pass through the piece: true on top (along the normal); otherwise null
    private static bool? PlaneSide(Shape piece, Shape splitter)
    {
        if (PlaneOf(splitter) is not { } plane)
            return null;
        Vector3D? normal = null;
        foreach (var face in splitter.SubShapes<Face>())
        {
            if (!face.UVBounds().TryGetValue(out var bounds))
                return null;
            var n = TopoUtil.FaceNormalVector(face, (bounds.U.Minimum + bounds.U.Maximum) / 2, (bounds.V.Minimum + bounds.V.Maximum) / 2);
            if (!(n.Magnitude > 0) || (normal is { } m && m.Dot(n) <= 0))
                return null;
            normal ??= n;
        }
        if (normal is not { } along || PlaneDivides(piece, plane))
            return null;
        double z = plane.ToLocalCoordinates(CentreOfMass(piece)).Z;
        return (along.Dot(plane.ZDirection.ToVector()) > 0 ? z : -z) >= 0;
    }

    /// <summary>
    /// The half-space on top of a face or shell a split is made by: the side its first face's normal points to. Used only to
    /// sort a face or edge a curved splitter didn't reach, as before (decision 3358).
    /// </summary>
    internal static Shape SplitHalfSpace(Shape trimTool)
    {
        // A reference point off the +ve side of the tool decides which side is up: a thousandth of the tool's size off it, not a
        // unit, which at a small scale put it past the tool's other folds and at a large one inside them (the review's S1)
        Face toolFace = trimTool.IsShell()
            ? trimTool.SubShapes<Face>().First()
            : (Face)trimTool;
        var (us, vs) = toolFace.UVBounds().ValueOrFailure();
        double u = (us.Minimum + us.Maximum) / 2, v = (vs.Minimum + vs.Maximum) / 2;
        var surfacePnt = toolFace.ToSurface().ValueOrFailure().Evaluate(u, v);
        var surfaceNormal = TopoUtil.FaceNormalVector(toolFace, u, v);
        double off = Math.Max(1e-3 * trimTool.BoxWithWarnings().Diagonal, 10 * Constants.Tolerance);
        var refPnt = surfacePnt + surfaceNormal.Normalized() * off;
        var halfSpace = trimTool.IsShell()
            ? Primitives.HalfSpace((Shell)trimTool, refPnt)
            : Primitives.HalfSpace((Face)trimTool, refPnt);
        return Failures.Get(halfSpace, () => "half-space").Shape;
    }

    /// <summary>Whether a face or edge a split made lies in the tool's half-space, by their common part.</summary>
    internal static bool OnHalfSpace(Shape part, Shape toolSolid)
    {
        // Intersect the piece and the thickened tool
        var isUpObj = TopoUtil.BoolOp([part], [toolSolid], BooleanKind.Common);
        // Mass is the total length for linear properties
        return isUpObj.IntegrateLength().ValueOrFailure() >= Constants.Tolerance;
    }

    /// <summary>Flattens boolean operands into their top-level shapes, dropping nulls.</summary>
    internal static List<Shape> Operands(IEnumerable<Shape>? others) =>
        others is null ? [] : others.OfType<Shape>().SelectMany(o => o.TopLevelShapes()).ToList();

    /// <summary>A boolean operation, its result cast to the highest-ranked class among the inputs.</summary>
    /// <summary>The inputs of a boolean as its error message names them: "a Solid", "2 Faces and a Shell".</summary>
    private static string Names(IEnumerable<Shape> shapes)
    {
        var groups = shapes.GroupBy(s => s.GetType().Name).Select(g => g.Count() == 1 ? $"a {g.Key}" : $"{g.Count()} {g.Key}s").ToList();
        return groups.Count switch
        {
            0 => "nothing",
            1 => groups[0],
            _ => string.Join(", ", groups[..^1]) + " and " + groups[^1],
        };
    }

    /// <summary>A face on the plane, unbounded as far as OCCT's defaults go.</summary>
    internal static Face MakePlaneFace(Frame3D plane)
    {
        var pln = new Plane3D(new CoordinateSystem(plane));
        return Failures.Get(Face.FromPlane(pln), () => "plane face");
    }

    // OCCT's BRepAlgoAPI_Section as build123d sets it up for a section between two shapes
    private static readonly BooleanOptions ApproximatedSection = new() { ApproximateSection = true, SectionCurvesOnFaces = true };

    /// <summary>The clean after a Boolean: UnifySameDomain on edges and faces, B-splines concatenated, no internal edges.</summary>
    internal static readonly SimplifyOptions CleanOptions = new() { MergeEdges = true, MergeFaces = true, ConcatBSplines = true, AllowInternalEdges = false, CheckResult = false };

    /// <summary>
    /// A piece of a plane split, proved (decision 3410): valid, else the kernel's validity error as
    /// <c>kerf.invalid-result</c>, as a Boolean's result and a face or shell split's pieces are; and, a solid, not inside out, else
    /// <c>kerf.invalid-input</c>: a solid whose faces face inwards (a shape reversed) bounds everything outside it, which a
    /// split can't divide into pieces, and its pieces came back with negative volumes as if they were right. Its centre of
    /// mass, by which it is sorted, where <paramref name="centre"/> asks for it; otherwise only its volume's sign is read
    /// (review 1's S2: the centre and moments cost Keep.All, which doesn't sort, 29% on a box), and the origin is returned.
    /// </summary>
    internal static Point3D ProvedPiece(Shape split, Shape piece, bool centre = true)
    {
        // Checked where its edges grew past ten times the kernel's precision (1e-6), as a split's that goes wrong do (CTC-05
        // across (1, 1, 1): 0.086); a plane's section through a clean part fits its edges to 1.5e-7, and checking every such
        // piece cost a plane split 12 to 24% (the owner's ruling, decision 3410)
        if (piece.AllEdges().Any(e => ((Kerf.Topology.Edge)e).Tolerance > 1e-6))
        {
            var report = piece.Validate();
            if (!report.IsValid)
                throw Failures.Invalid(piece, report, "The split's result",
                    "Splitting by a face or shell made of the plane may fare differently; or heal the shape first.");
        }
        int? dim = TopoUtil.Dim(piece);
        if (dim != 3)
            return centre ? CentreOfMass(piece) : default;
        // Its sign from the volume alone where no centre is wanted: the two figures are each within their tolerance of the
        // volume, so they differ in sign only for a piece that is nought within it, which neither tells the sign of
        MassProperties? mass = centre ? TopoUtil.Measuring("centre", () => TopoUtil.MassOf(piece, Dimension.Volume)) : null;
        ThrowIfInsideOut(split, piece, mass?.Mass ?? TopoUtil.Measuring("volume", () => TopoUtil.VolumeAtHome(piece)));
        return mass?.CenterOfMass ?? default;
    }

    // A solid piece of a plane split measuring less than nought came from a solid given inside out (decision 3410)
    private static void ThrowIfInsideOut(Shape split, Shape piece, double volume)
    {
        if (volume < 0)
            throw Failures.Expected(DiagnosticCode.InvalidInput, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"The shape to split is inside out: a piece of it at {Point(piece)} measures {volume:G6}, a negative volume, as only a solid whose faces face inwards gives. Reverse that solid (Reversed()) so its faces face outwards, then split it."),
                shapes: [split, piece]);
    }

    /// <summary>The centre of mass of a shape by its dimension: its length, area or volume.</summary>
    internal static Point3D CentreOfMass(Shape shape) =>
        TopoUtil.Measuring("centre", () => TopoUtil.MassOf(shape, TopoUtil.Dim(shape) switch
        {
            1 => Dimension.Length,
            2 => Dimension.Area,
            _ => Dimension.Volume,
        }).CenterOfMass);

    // A measure, or NaN where the kernel couldn't confirm it (decision 2460); any other failure is thrown as the kernel's
    private static double Unconfirmed(Result<double> measured) =>
        measured.Error?.Code == MeasurementDiagnostics.AccuracyUnconfirmed ? double.NaN : measured.ValueOrFailure();
}
