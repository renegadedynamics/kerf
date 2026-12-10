using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Healing;
using Kerf.Measurement;

namespace Kerf.Modeling;

public static partial class ShapeExtensions
{
    /// <summary>A boolean operation, its result one shape or, of a kind of shape less than a compound, a compound of its pieces.</summary>
    internal static Shape BoolOp(IEnumerable<Shape> args, IEnumerable<Shape> tools, BooleanKind operation, BooleanOptions? options = null)
    {
        // Its checks, of the result as cleaned and as made and of each made again, share their faces' work (the kernel's
        // decision 3124, placeholder)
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
        if (topoResult is not { } result)
        {
            // Non-destructive: where an input needs a larger tolerance, OCCT copies it rather than changing it
            var engine = TopoUtil.Boolean(operation, arg, tool, options);
            var built = Failures.Get(engine, () => $"{TopoUtil.BooleanName(operation)} of {Names(argList)} with {Names(toolList)}");
            // The kernel made it again to close its faces' gaps, which is slow, and says why (kernel decision 3022)
            foreach (var diagnostic in engine.Diagnostics)
                if (diagnostic.Code == BooleanDiagnostics.MadeAgainClosed)
                    WarningLog.Raise(diagnostic);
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
            if (!retried.TryGetValue(out var again))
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
        var turned = made && wrong is null && invalid is null && RuleOf(operation) is { } overPole
            ? BooleanOperations.RetryWithSpheresTurned(overPole, arg, tool, result, (options ?? BooleanOptions.Default) with { Simplify = false, CheckResult = true })
            : null;
        // Its warnings are raised whether or not it was made again: one not made carries a fit kept past its tolerance on the
        // way (kernel decision 3010)
        foreach (var diagnostic in turned?.Diagnostics ?? [])
            if (!diagnostic.IsError)
                WarningLog.Raise(diagnostic);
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
                history = history.Merge(ModelHistory.FromHistory(unified.History));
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
            var list = toIntersect.Select(o => o.Target is Shape shape ? Meshes.AsSolid(shape) : o.Target).ToList();
            if (list.Count == 0 || self.IsEmpty)
                return [];
            if (list.Any(o => o is IShape { IsEmpty: true }))
                return [];

            var commonSet = new List<Shape> { Meshes.AsSolid(self.AsShape()) };
            foreach (var other in list)
            {
                var nextSet = new List<Shape>();
                foreach (var obj in commonSet)
                    if (IntersectOne(obj, other, tolerance, includeTouched) is { Count: > 0 } result)
                        nextSet.AddRange(result.Expand());
                if (nextSet.Count == 0)
                    return [];   // chained: if any step finds nothing, there is nothing
                commonSet = nextSet.Distinct(ShapeComparer.Same).ToList();
            }
            return new ShapeList<Shape>(commonSet);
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
            if (tool is IShape { IsEmpty: true })
                throw new ArgumentException("Can't split with an empty tool");
            if (keep is Keep.Inside or Keep.Outside)
                throw new ArgumentException($"{keep} is invalid: a split keeps Top, Bottom, Both or All.", nameof(keep));
            if (self.IsEmpty)   // nothing to split; nothing on either side
                return ([], [], []);

            var trimTool = tool switch
            {
                Frame3D p => ShapeExtensions.MakePlaneFace(p),
                IShape s => s.AsShape(),
                _ => throw new ArgumentException($"Can't split with a {tool.GetType().Name}"),
            };
            // A mesh is split as the solid it bounds (the kernel's decision 2808)
            var whole = Meshes.AsSolid(self.AsShape());
            var split = Failures.Get(TopoUtil.Boolean(BooleanKind.Split, [whole], [trimTool]), () => TopoUtil.BooleanName(BooleanKind.Split));
            var splitResult = TopoUtil.Downcast(split.Shape);
            if (splitResult.IsCompound())
                splitResult = TopoUtil.UnwrapCompound((Compound)splitResult);
            var pieces = TopoUtil.TopLevelShapes(splitResult);
            // Each piece noted with the split's record, for an operation that reads it back (an extrusion up to a face)
            if (HistoryLog.Current is not null)
            {
                var record = ModelHistory.FromHistory(split.History, [whole], [trimTool]);
                foreach (var piece in pieces)
                    piece.MadeBy(record);
            }

            if (keep == Keep.All)
                return (new ShapeList<Shape>(pieces), [], []);

            Shape? toolSolid = null;
            // A face or shell's sides told cheaply where they can be told for certain, the half-space asked otherwise
            // (decision 82003, placeholder)
            SplitSides? sides = null;
            if (tool is not Frame3D)
            {
                sides = new SplitSides(trimTool);
                toolSolid = SplitHalfSpace(trimTool);
            }

            var tops = new List<Shape>();
            var bottoms = new List<Shape>();
            foreach (var part in pieces)
            {
                var subShape = (part);
                bool isUp;
                if (tool is Frame3D plane)
                {
                    // A piece lies wholly on one side of the plane and so does its centre of mass. Its geometric centre
                    // need not: that of a curved face is the middle of its surface, trimmed away or not.
                    isUp = plane.ToLocalCoordinates(ShapeExtensions.CentreOfMass(part)).Z >= 0;
                }
                else
                    isUp = sides!.SideOf(part) ?? OnHalfSpace(part, toolSolid!.Value);
                (isUp ? tops : bottoms).Add(subShape);
            }
            var top = new ShapeList<Shape>(tops);
            var bottom = new ShapeList<Shape>(bottoms);
            return keep switch
            {
                Keep.Top => (top, top, bottom),
                Keep.Bottom => (bottom, top, bottom),
                _ => ([.. top, .. bottom], top, bottom),
            };
        }
    }

    /// <summary>The half-space on top of a face or shell a split is made by: the side its first face's normal points to.</summary>
    internal static Shape SplitHalfSpace(Shape trimTool)
    {
        // A reference point off the +ve side of the tool decides which side is up
        Face toolFace = trimTool.IsShell()
            ? trimTool.SubShapes<Face>().First()
            : (Face)trimTool;
        var (us, vs) = toolFace.UVBounds().ValueOrFailure();
        double u = (us.Minimum + us.Maximum) / 2, v = (vs.Minimum + vs.Maximum) / 2;
        var surfacePnt = toolFace.ToSurface().ValueOrFailure().Evaluate(u, v);
        var surfaceNormal = TopoUtil.FaceNormalVector(toolFace, u, v);
        var refPoint = surfacePnt + surfaceNormal.Normalized();
        var refPnt = refPoint;
        var halfSpace = trimTool.IsShell()
            ? Primitives.HalfSpace((Shell)trimTool, refPnt)
            : Primitives.HalfSpace((Face)trimTool, refPnt);
        return Failures.Get(halfSpace, () => "half-space").Shape;
    }

    /// <summary>
    /// Whether a piece of a split lies in the tool's half-space, by their common part, as the split has always told its
    /// sides (and still does where <see cref="SplitSides"/> can't tell them for certain).
    /// </summary>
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
