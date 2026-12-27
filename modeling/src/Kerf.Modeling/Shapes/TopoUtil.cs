using Kerf.Booleans;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Offsets;
using System.Runtime.InteropServices;

namespace Kerf.Modeling;

/// <summary>Helpers over the kernel's shapes, shared by the topology classes (shape_core's module functions).</summary>
internal static partial class TopoUtil
{
    /// <summary>Whether a shape has nothing in it: a null shape, or a compound without children.</summary>
    internal static bool IsNothing(Shape shape) => shape.IsDefault || IsEmptyCompound(shape);

    /// <summary>A compound of the shapes that aren't empty.</summary>
    internal static Compound MakeCompoundOf(IEnumerable<Shape> shapes) => MakeCompound(shapes.Where(s => !IsNothing(s)));

    /// <summary>The name of a shape's kind, for messages.</summary>
    internal static string KindName(Shape shape) => shape.IsDefault ? "Shape" : shape.Type.ToString();

    /// <summary>The kind with its article: "an Edge", "a Wire".</summary>
    internal static string KindWithArticle(Shape shape) => (KindName(shape) is ['A' or 'E' or 'I' or 'O' or 'U', ..] ? "an " : "a ") + KindName(shape);

    /// <summary>
    /// A result of the type of <paramref name="original"/> moved rigidly by <paramref name="moved"/>: an object keeps its class
    /// and attributes, without a history, and the positions it keeps move with it (decision 3120).
    /// </summary>
    internal static T Rewrap<T>(T original, Shape result, in Transform3D moved) where T : IShape
    {
        if (original is ModelShape model)
            return (T)(object)model.Rewrapped(result, rigid: true).MovedSinceBuilt(moved);
        return Rewrap(original, result);
    }

    /// <summary>A result of the type of <paramref name="original"/>: an object keeps its class and attributes, without a history.</summary>
    internal static T Rewrap<T>(T original, Shape result) where T : IShape
    {
        if (original is ModelShape model)
            return (T)(object)model.Rewrapped(result);
        if (typeof(T) == typeof(Shape))
            return (T)(object)result;
        return (T)Typed(result);
    }

    /// <summary>An edge or wire as a wire.</summary>
    internal static Wire AsWire(IShape1D curve)
    {
        var shape = curve.AsShape();
        return shape.IsWire() ? (Wire)shape : shape.IsEdge() ? WireExtensions.MakeWire([(Edge)shape]) : WireExtensions.MakeWireOrEmpty(shape.Edges());
    }

    /// <summary>The shape as its one-dimensional type.</summary>
    internal static IShape1D As1D(Shape shape) => shape.IsWire() ? (Wire)shape : (Edge)shape;

    /// <summary>The shape as its two-dimensional type.</summary>
    internal static IShape2D As2D(Shape shape) => shape.IsShell() ? (Shell)shape : (Face)shape;

    /// <summary>The shape as a solid or compound.</summary>
    internal static IShape3D As3D(Shape shape) => shape.IsSolid() ? (Solid)shape : shape.IsCompound() ? (Compound)shape : (CompositeSolid)shape;

    /// <summary>The shape boxed as its own type, for code that matches on it.</summary>
    internal static object Typed(Shape shape)
    {
        if (shape.IsDefault)
            return shape;
        // Not a switch expression: its natural type would be Shape, and every arm would box as one
        switch (shape.Type)
        {
            case ShapeKind.Vertex: return (Vertex)shape;
            case ShapeKind.Edge: return (Edge)shape;
            case ShapeKind.Wire: return (Wire)shape;
            case ShapeKind.Face: return (Face)shape;
            case ShapeKind.Shell: return (Shell)shape;
            case ShapeKind.Solid: return (Solid)shape;
            case ShapeKind.Compound: return (Compound)shape;
            case ShapeKind.CompositeSolid: return (CompositeSolid)shape;
            default: return shape;
        }
    }

    /// <summary>The OCCT shape type of a Shapes name ("Edge" → TopAbs_EDGE).</summary>
    internal static ShapeKind ToTopAbs(ShapeKind type) => type switch
    {
        ShapeKind.Vertex => ShapeKind.Vertex,
        ShapeKind.Edge => ShapeKind.Edge,
        ShapeKind.Wire => ShapeKind.Wire,
        ShapeKind.Face => ShapeKind.Face,
        ShapeKind.Shell => ShapeKind.Shell,
        ShapeKind.Solid => ShapeKind.Solid,
        ShapeKind.CompositeSolid => ShapeKind.CompositeSolid,
        ShapeKind.Compound => ShapeKind.Compound,
        _ => throw new LayerFaultException($"No shape is of kind {type}."),
    };

    internal static ShapeKind FromTopAbs(ShapeKind type) => type switch
    {
        ShapeKind.Vertex => ShapeKind.Vertex,
        ShapeKind.Edge => ShapeKind.Edge,
        ShapeKind.Wire => ShapeKind.Wire,
        ShapeKind.Face => ShapeKind.Face,
        ShapeKind.Shell => ShapeKind.Shell,
        ShapeKind.Solid => ShapeKind.Solid,
        ShapeKind.CompositeSolid => ShapeKind.CompositeSolid,
        ShapeKind.Compound => ShapeKind.Compound,
        _ => throw new LayerFaultException($"No shape is of kind {type}."),
    };

    /// <summary>The shape's TopAbs type; a null shape has none.</summary>
    internal static ShapeKind ShapeTypeOf(Shape obj)
    {
        if (obj.IsDefault)
            throw new LayerArgumentException("The shape is null");
        return obj.Type;
    }

    /// <summary>What a message calls a shape: its type, or <c>null shape</c>.</summary>
    internal static string TypeName(Shape obj) => obj.IsDefault ? "null shape" : obj.Type.ToString();

    /// <summary>
    /// The shape itself, checked to be one: the native binding's wrapper of its own type once (<c>TopoDS_Edge</c> for an
    /// edge), which the kernel's shape structs don't need.
    /// </summary>
    internal static Shape Downcast(Shape obj)
    {
        _ = ShapeTypeOf(obj);
        return obj;
    }

    /// <summary>The sub-shapes of a type, in exploration order, with repeats (OCCT reaches a shared sub-shape more than once).</summary>
    internal static List<Shape> Explore(Shape shape, ShapeKind type,
                                                              ShapeKind? avoid = null) => type switch
    {
        ShapeKind.Vertex => [.. shape.SubShapes<Vertex>(avoid).Select(s => s.AsShape())],
        ShapeKind.Edge => [.. shape.SubShapes<Edge>(avoid).Select(s => s.AsShape())],
        ShapeKind.Wire => [.. shape.SubShapes<Wire>(avoid).Select(s => s.AsShape())],
        ShapeKind.Face => [.. shape.SubShapes<Face>(avoid).Select(s => s.AsShape())],
        ShapeKind.Shell => [.. shape.SubShapes<Shell>(avoid).Select(s => s.AsShape())],
        ShapeKind.Solid => [.. shape.SubShapes<Solid>(avoid).Select(s => s.AsShape())],
        ShapeKind.CompositeSolid => [.. shape.SubShapes<CompositeSolid>(avoid).Select(s => s.AsShape())],
        ShapeKind.Compound => [.. shape.SubShapes<Compound>(avoid).Select(s => s.AsShape())],
        _ => throw new LayerFaultException($"No shape is of kind {type}."),
    };

    /// <summary>The distinct sub-shapes of a type (by <c>IsSame</c>), in the order exploration first reaches them.</summary>
    internal static List<Shape> Unique(Shape shape, ShapeKind type) => type switch
    {
        ShapeKind.Vertex => [.. shape.AllVertices().Select(s => s.AsShape())],
        ShapeKind.Edge => [.. shape.AllEdges().Select(s => s.AsShape())],
        ShapeKind.Wire => [.. shape.AllWires().Select(s => s.AsShape())],
        ShapeKind.Face => [.. shape.AllFaces().Select(s => s.AsShape())],
        ShapeKind.Shell => [.. shape.AllShells().Select(s => s.AsShape())],
        ShapeKind.Solid => [.. shape.AllSolids().Select(s => s.AsShape())],
        _ => [.. Explore(shape, type).Distinct(ShapeComparer.Same)],
    };

    /// <summary>The shape fixed by ShapeFix_Shape, which leaves the shape it's given untouched.</summary>
    internal static Shape Fix(Shape obj) =>
        // ShapeFix edits in a working overlay (the kernel's unit 10H4): the result shares what it didn't change
        Failures.Get(obj.Fix(UncheckedFix), () => "fix").Shape;

    /// <summary>ShapeFix_Shape's defaults, without the check of the result the kernel adds (its warning isn't read here).</summary>
    internal static readonly FixOptions UncheckedFix = new() { CheckResult = false };

    /// <summary>
    /// A kernel result that failed because what it made isn't valid, with that fixed if fixing makes it valid and
    /// <paramref name="wrong"/> finds nothing wrong with the fix: the offsets, which ShapeFix can often put right, and whose
    /// size the kernel checks (decision 1918), as the fix must pass too. Any other result is left as it is, but for a fix
    /// that is valid yet left out the offset of a face (<c>offset.face-left-out</c>), which says more than that what was made
    /// isn't valid: that fails first, carrying the fix. A warning from <paramref name="wrong"/> (a fix that couldn't be checked,
    /// <c>offset.unverified</c>) is no error: the fix succeeds, carrying it.
    /// </summary>
    internal static Result<ShapeWithHistory<Shape>> Repaired(Result<ShapeWithHistory<Shape>> made, Func<Shape, Diagnostic?> wrong)
    {
        if (!made.TryGetInvalid(out var invalid))
            return made;
        var fix = Failures.Get(invalid.Shape.Fix(UncheckedFix), () => "fix");
        var repaired = fix.Shape;
        if (!repaired.IsValid)
            return made;
        // What the fix rebuilt is in the result as what it made of it: the first history alone goes on naming what isn't there
        // (kernel decision 74004)
        var history = invalid.History.Then(fix.History);
        return wrong(repaired) switch
        {
            null => Result<ShapeWithHistory<Shape>>.Success(new ShapeWithHistory<Shape>(repaired, history)),
            { IsError: false } unchecked_ => Result<ShapeWithHistory<Shape>>.Success(new ShapeWithHistory<Shape>(repaired, history), [unchecked_]),
            { } leftOut when leftOut.Code == OffsetDiagnostics.FaceLeftOut =>
                Result<ShapeWithHistory<Shape>>.Invalid(new ShapeWithHistory<Shape>(repaired, history), [leftOut, .. made.Diagnostics]),
            _ => made,
        };
    }

    /// <summary>A compound of the given shapes (the kernel's empty compound for none), frozen.</summary>
    internal static Compound MakeCompound(IEnumerable<Shape> shapes) =>
        Compound.Create(shapes);

    internal static Compound EmptyCompound() => MakeCompound([]);

    /// <summary>True for a compound with nothing in it: the zero of every shape class.</summary>
    internal static bool IsEmptyCompound(Shape shape) => shape.IsCompound() && shape.ChildCount == 0;

    /// <summary>
    /// The non-compound shapes at the first level of a shape: a compound's children, looking through nested
    /// compounds; any other shape is its own first level.
    /// </summary>
    internal static List<Shape> TopLevelShapes(Shape shape)
    {
        var firstLevel = new List<Shape>();
        var stack = new Stack<Shape>([shape]);
        while (stack.Count > 0)
        {
            var current = stack.Pop();
            if (current.IsCompound())
            {
                foreach (var child in current.Children)
                {
                    if (child.IsCompound())
                        stack.Push(child);
                    else
                        firstLevel.Add(child);
                }
            }
            else
                firstLevel.Add(current);
        }
        return firstLevel;
    }

    /// <summary>The dimension of a shape: 0 to 3, or null for a compound of mixed dimension.</summary>
    internal static int? Dim(Shape shape) => shape.IsDefault ? null : shape.Type switch
    {
        ShapeKind.Vertex => 0,
        ShapeKind.Edge or ShapeKind.Wire => 1,
        ShapeKind.Face or ShapeKind.Shell => 2,
        ShapeKind.Solid => 3,
        ShapeKind.Compound => CompoundDim(shape),
        _ => null,
    };

    // The one dimension of a compound's shapes below its compounds, as TopLevelShapes lists them, or null: walked without
    // listing them, as compounds placed in compounds can hold tens of millions (a BREP file of kilobytes), and hearing the
    // cancellation in force every 4,096 (the kernel's decision 2696)
    private static int? CompoundDim(Shape shape)
    {
        int? found = null;
        bool any = false;
        int walked = 0;
        var stack = new Stack<Shape>([shape]);
        while (stack.Count > 0)
        {
            foreach (var child in stack.Pop().Children)
            {
                if ((++walked & 0xFFF) == 0)
                    Kerf.Cancellation.ThrowIfRequested();
                if (child.IsCompound())
                {
                    stack.Push(child);
                    continue;
                }
                var d = Dim(child);
                if (!any)
                    (found, any) = (d, true);
                else if (d != found)
                    return null;
            }
        }
        return found;
    }

    /// <summary>Strips compounds holding a single shape; with <paramref name="fully"/> false one compound is kept.</summary>
    internal static Shape UnwrapCompound(Compound compound, bool fully = true)
    {
        if (compound.ChildCount == 1)
        {
            var single = compound.Children.First();
            if (single.IsCompound())
                return UnwrapCompound((Compound)single, fully);
            return fully ? single : compound;
        }
        return compound;
    }

    /// <summary>The distinct sub-shapes of a type, in exploration order (OCCT reaches a shared sub-shape more than once).</summary>
    internal static List<Shape> Entities(Shape shape, ShapeKind type)
    {
        // Once each by IsSame (the same TShape at the same placement), so orientations of one sub-shape count once, in the
        // place it was first reached and the orientation it was last reached in, as build123d keeps it. build123d keys
        // them by hash alone, and Kerf did, but a TShape's hash is 31 random bits: two different sub-shapes share one
        // about once in 2³¹ pairs, and one of them went missing from the list (decision 2790). The hash only finds the
        // candidates here; IsSame decides.
        var index = new Dictionary<Shape, int>(ShapeComparer.Same);
        var found = new List<Shape>();
        foreach (var item in Explore(shape, type))
        {
            ref int i = ref CollectionsMarshal.GetValueRefOrAddDefault(index, item, out bool exists);
            if (exists)
                found[i] = item;
            else
            {
                i = found.Count;
                found.Add(item);
            }
        }
        return found;
    }

    /// <summary>The surface area of a shape's faces.</summary>
    internal static double Area(Shape shape) => Measuring("area", () => shape.IntegrateArea(Measured).ValueOrFailure());

    /// <summary>
    /// A measure, or where the kernel couldn't confirm it to its precision a <see cref="ModelingException"/> with
    /// <c>measurement.accuracy-unconfirmed</c>, naming the face and why, as the kernel's failed result said it (decisions 2460, kernel 3008).
    /// </summary>
    internal static T Measuring<T>(string what, Func<T> measure) => Failures.Doing(() => what, measure);

    /// <summary>
    /// The measure OCCT computes for the shape's kind: length, area or volume (build123d's <c>compute_volume</c>, public
    /// before 0.11, now Volume, Length or Area by kind); for the center of mass's weights.
    /// </summary>
    internal static double KindMeasure(IShape self, bool? parallelVolumes = null)
    {
        using ParallelVolumes.Scope parallel = ParallelVolumesFor(parallelVolumes);
        if (self.IsEmpty || self.AsShape().IsVertex())
            return 0.0;
        return Measuring("volume", () => ShapeTypeOf(self.AsShape()) switch
        {
            ShapeKind.Edge or ShapeKind.Wire => self.AsShape().IntegrateLength().ValueOrFailure(),
            ShapeKind.Face or ShapeKind.Shell => self.AsShape().IntegrateArea(Measured).ValueOrFailure(),
            // A compound with no solid by what its centre is weighed by: it has no volume (decision 3735)
            ShapeKind.Compound when DimensionWeighed(self.AsShape()) is Dimension.Area => self.AsShape().IntegrateArea(Measured).ValueOrFailure(),
            ShapeKind.Compound when DimensionWeighed(self.AsShape()) is Dimension.Length => self.AsShape().IntegrateLength().ValueOrFailure(),
            _ => VolumeAtHome(self.AsShape()),
        });
    }

    /// <summary>
    /// A solid's or a compound's volume (kernel decision 3097): at a rigid placement, forward or reversed, its <c>TShape</c>'s
    /// in its own frame (no placement, forward), negative where it's reversed: the figure the kernel keeps for a frozen shape
    /// and its Boolean check reads at any rigid placement (decision 3020), so a moved or turned copy isn't integrated again.
    /// It differs from integrating the copy where it is by rounding: up to 99 ulps, 2e-14 relative, measured at a move of
    /// 1.6e4 mm. A placement with a mirror, or another orientation, is measured as placed. Inside a <see cref="ParallelVolumes"/>
    /// scope the kernel integrates the shape at home on several threads, the same bits.
    /// </summary>
    internal static double VolumeAtHome(Shape shape)
    {
        if (shape.Placement.Transform.ScaleFactor != 1.0 || shape.Orientation is not (Orientation.Forward or Orientation.Reversed))
            return shape.IntegrateVolume(Measured).ValueOrFailure();
        double home = shape.Located(Placement.Identity).Oriented(Orientation.Forward).IntegrateVolume(Measured).ValueOrFailure();
        return shape.Orientation == Orientation.Reversed ? -home : home;
    }

    /// <summary>The kernel's <c>Measure</c>, its failure thrown as the layer's failure, for <see cref="Measuring"/> to say.</summary>
    internal static MassProperties MassOf(Shape shape, Dimension dimension, MassOptions? options = null)
    {
        var measured = shape.Measure(dimension, options);
        return measured.TryKeep(out var value) ? value : throw Failures.Failed(measured.Diagnostics);
    }

    /// <summary>A shape's mass properties to <see cref="MeasuredMoments"/>, as <see cref="Measuring"/> says a failure.</summary>
    internal static MassProperties MassProperties(Shape shape, Dimension dimension) =>
        Measuring(dimension == Dimension.Area ? "area" : "volume", () => MassOf(shape, dimension, MeasuredMoments));

    /// <summary>
    /// How areas and volumes are integrated: adaptively, to a millionth of each face's contribution. OCCT's default of a
    /// fixed number of points can be several per cent out on swept and B-spline faces (docs/occt-defects.md). The precision
    /// is relative, so it suits a part of any size; 1e-7 is no closer on the parts measured, and up to three times the cost
    /// (decision 1802).
    /// </summary>
    internal static readonly MassOptions Measured = new() { Tolerance = 1e-6 };

    /// <summary>
    /// How centres of mass and moments of inertia are integrated. The precision applies to each face's mass, and a moment
    /// follows it less closely: on a cylinder, 4e-6 out at 1e-6 and at 1e-7, and exact from 1e-8; a symmetric part's centre
    /// 1.6e-6 off its plane of symmetry at the same two.
    /// </summary>
    internal static readonly MassOptions MeasuredMoments = new() { Tolerance = 1e-9 };

    /// <summary>The faces sewn into a shell where they meet within <paramref name="tolerance"/>.</summary>
    internal static Shape SewFaces(IEnumerable<Shape> faces, double tolerance = Constants.Tolerance) =>
        Failures.Get(HealingOperations.Sew(faces, new SewOptions { Tolerance = tolerance }), () => "sew").Shape;

    /// <summary>A boolean (or split) of raw shapes, with any compound around a single result removed.</summary>
    internal static Shape BoolOp(IEnumerable<Shape> args, IEnumerable<Shape> tools,
                                                       BooleanKind operation, BooleanOptions? options = null)
    {
        var built = Failures.Get(Boolean(operation, [.. args], [.. tools], options), () => BooleanName(operation));
        var result = Downcast(built.Shape);
        return result.IsCompound() ? UnwrapCompound((Compound)result) : result;
    }

    /// <summary>The scope of a modelling operation given a setting of <see cref="ParallelVolumes"/> of its own (decision 2092):
    /// nothing when it has none, or the one in force.</summary>
    internal static ParallelVolumes.Scope ParallelVolumesFor(bool? own) =>
        own is { } on && on != ParallelVolumes.Current ? ParallelVolumes.Use(on) : default;

    // The kernel's code for the engine's solid builder failing, which it names in its documentation, not in BooleanDiagnostics
    private static readonly DiagnosticCode SolidBuilderFailed = new("boolean.solid-builder-failed");

    /// <summary>
    /// The kernel's Boolean of a kind, as build123d runs OCCT's: in parallel, non-destructive (where an input needs a larger
    /// tolerance, OCCT works on a copy rather than changing it), and not simplified (the modelling layer's own clean does that).
    /// </summary>
    /// <remarks>A section is OCCT's plain one unless <paramref name="options"/> say otherwise: not approximated, its edges
    /// without curves on the faces. <paramref name="retry"/> false leaves one that lost an edge as it is, for a caller with a quicker way to tell what of it is right.</remarks>
    internal static Result<ShapeWithHistory<Shape>> Boolean(BooleanKind operation, IReadOnlyList<Shape> args,
                                                                      IReadOnlyList<Shape> tools, BooleanOptions? options = null, bool retry = true)
    {
        // BoolOp checks what comes out of the clean, once
        var o = options is null ? Unsimplified : options with { Simplify = false, CheckResult = false };
        var result = operation switch
        {
            BooleanKind.Fuse => BooleanOperations.Fuse(args, tools, o),
            BooleanKind.Cut => BooleanOperations.Cut(args, tools, o),
            BooleanKind.Common => BooleanOperations.Intersect(args, tools, o),
            BooleanKind.Section => BooleanOperations.Section(args, tools, o),
            BooleanKind.Split => BooleanOperations.Split(args, tools, o),
            _ => throw new LayerFaultException($"No Boolean is {operation}."),
        };
        // A result that lost an edge where its inputs cross is made again as the kernel makes a wrong checked one, its first
        // attempt's warnings carried with the retry's, and fails with that error if none of those ways keeps it: every
        // unchecked common, cut and fuse of the layer, not only BoolOp's (kernel decision 3343). So is one whose solids couldn't be
        // built, or that met a point it couldn't place, which the kernel makes again only when it checks (kernel decision 87405)
        if (retry && result.Error?.Code is { } code && (code == BooleanDiagnostics.SectionEdgeLost || code == SolidBuilderFailed || code == MeasurementDiagnostics.ClassificationUnknown)
            && operation is BooleanKind.Fuse or BooleanKind.Cut or BooleanKind.Common)
        {
            var again = BooleanOperations.RetryWithVolumeCheck(operation switch
            {
                BooleanKind.Fuse => global::Kerf.Booleans.BooleanKind.Fuse,
                BooleanKind.Cut => global::Kerf.Booleans.BooleanKind.Cut,
                _ => global::Kerf.Booleans.BooleanKind.Intersect,
            }, args, tools, o with { CheckResult = true });
            if (again.TryGetValue(out var remade))
                result = Result<ShapeWithHistory<Shape>>.Success(remade, [.. result.Diagnostics.Where(d => !d.IsError), .. again.Diagnostics]);
            // A bug met turning the seams or spheres making it again (kerf.engine-fault carrying turning) is the failure
            // given, not the first one's error (the split lane's review 5, M1); any other failure leaves the first one's, as
            // before (review 6, S1)
            else if (again.Diagnostics.Any(Failures.IsTurningFault))
                result = Result<ShapeWithHistory<Shape>>.Failure([.. result.Diagnostics.Where(d => !d.IsError), .. again.Diagnostics]);
        }
        // The kernel's boolean.empty-result restates the value: the layer gives an empty result as what it is (a typed zero,
        // an empty list, "these don't meet"), so it is read as the value says it, not raised (decision 3033)
        return result.TryGetValue(out var built) && result.Diagnostics.Any(d => d.Code == BooleanDiagnostics.EmptyResult)
            ? Result<ShapeWithHistory<Shape>>.Success(built, [.. result.Diagnostics.Where(d => d.Code != BooleanDiagnostics.EmptyResult)])
            : result;
    }

    private static readonly BooleanOptions Unsimplified = new() { Simplify = false, SectionCurvesOnFaces = false, CheckResult = false };

    /// <summary>What a boolean is called in an error message.</summary>
    internal static string BooleanName(BooleanKind operation) => operation switch
    {
        BooleanKind.Cut => "cut",
        BooleanKind.Fuse => "fuse",
        BooleanKind.Common => "intersect",
        BooleanKind.Section => "section",
        BooleanKind.Split => "split",
        _ => "boolean",
    };

    /// <summary>The unit normal of a face at the point of it nearest <paramref name="surfacePoint"/>.</summary>
    internal static Vector3D FaceNormalAt(Face face, Point3D surfacePoint)
    {
        face.TryGetSurface(out var surface);
        if (surface is null || !surface.TryProjectNearest(surfacePoint, out var nearest))
            throw Failures.Expected(DiagnosticCode.NotConverged, "The point couldn't be projected onto the face's surface.", shapes: face);
        return FaceNormalVector(face, nearest.U, nearest.V).Normalized();
    }

    /// <summary>
    /// The normal of a face at (u, v), not normalised, as <c>BRepGProp_Face::Normal</c> gives it: the cross product of the
    /// surface's derivatives there, reversed for a reversed face.
    /// </summary>
    internal static Vector3D FaceNormalVector(Face face, double u, double v)
    {
        var d = face.ToSurface().ValueOrFailure().Derivatives(u, v, 1);
        var normal = d.DerivativeU.Cross(d.DerivativeV);
        if (face.Orientation == Orientation.Reversed)
            normal = normal.Reversed();
        return normal;
    }
}

/// <summary>The kinds of the kernel's Booleans the modelling layer runs.</summary>
internal enum BooleanKind
{
    Fuse,
    Cut,
    Common,
    Section,
    Split,
}

internal static partial class TopoUtil
{
    /// <summary>
    /// The candidate that is <paramref name="query"/>, allowing for a relocation: an exact IsSame match is preferred,
    /// failing that the first IsPartner one (the same TShape at another Placement).
    /// </summary>
    internal static Shape? FindSame(Shape query, IEnumerable<Shape> candidates)
    {
        var list = candidates.ToList();
        int i = list.FindIndex(c => c.IsSame(query));
        if (i < 0)
            i = list.FindIndex(c => c.SharesGeometryWith(query));
        return i < 0 ? null : list[i];
    }

    // A shape with no sub-shapes, to compare placements as the kernel compares shapes' (by identity, decision 1518)
    private static readonly Compound PlacementProbe = EmptyCompound();

    /// <summary>
    /// Whether two placements are the same one, as OCCT compares shapes' placements (by identity: <c>TopLoc_Location::IsEqual</c>),
    /// where <c>==</c> compares their transformations.
    /// </summary>
    internal static bool IsSamePlacement(Placement a, Placement b) => PlacementProbe.Located(a).IsSame(PlacementProbe.Located(b));

    /// <summary>The Placement that carries <paramref name="source"/>'s frame onto <paramref name="target"/>'s.</summary>
    internal static Placement RelocationBetween(Shape source, Shape target)
    {
        var s = source.Placement;
        var t = target.Placement;
        var inverse = s.Inverted();
        return t.Multiplied(inverse);
    }
}
