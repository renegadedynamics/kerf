using Kerf.Construction;
using Kerf.Features;

namespace Kerf.Modeling;

public static partial class Operations
{
    // ---- split faces ----

    /// <summary>
    /// The part with <paramref name="faces"/> (its own) divided by <paramref name="by"/>, its shape and volume unchanged: a
    /// circle drawn on a block's top makes a disc of it and the face round that.
    /// </summary>
    /// <remarks>
    /// Only the faces given are divided, though <paramref name="by"/> may run on past them. Every piece of a face keeps its
    /// tags, and the other faces are the same faces. Where a round face's seam lies makes no difference: a line along a tube
    /// doesn't divide its side, and two do. Where free-form faces cross, all of the crossing is looked for apart from the cut, and
    /// a split that would leave some out is refused. Between planes and round faces, a cut thousands of times smaller than they are
    /// can be lost beside a good one: warned of where a body cuts nothing of a face it crosses, but not where it loses one of several cuts,
    /// nor for some very small cuts. Lost without a word in tests were cuts up to about 0.000006 across inside a face, and up to
    /// about 0.00002 across, or reaching no more than about 0.0000015 in, over its edge. Where only a corner or tip of a body
    /// pokes into a round face, the size grows with the part: found up to 0.0008 across on a rod of radius 10, and 0.0012 on a
    /// ball of radius 1,500. These are the largest found, not bounds. Where such a cut matters, split by that body alone: that
    /// is refused if it cuts nothing.
    /// <para>
    /// To draft one side of a parting line, split the face there and draft that piece; a part read back from STEP needs
    /// <c>Clean()</c> and the split made again first, or every piece leans. A draft of all the pieces of a face together, or
    /// of whole faces beside a divided one, is refused today (<see cref="ModelingDiagnostics.DraftFailed"/>): draft first, and split after.
    /// </para>
    /// </remarks>
    /// <param name="target">The part.</param>
    /// <param name="faces">The faces to divide.</param>
    /// <param name="by">Curves lying on the faces (an edge, a wire, a <see cref="Curve"/>), each running right across one or
    /// closing on itself, alone or with the others; or anything with faces (a face, a sketch, a part), which divide them where
    /// they meet them as they stand: they aren't extended. A curve off the face can be put on it with <see cref="ProjectedCurve"/>.</param>
    /// <returns>
    /// The part, with the warning <see cref="ModelingDiagnostics.FaceNotSplit"/> for each face given that wasn't divided while
    /// another was, and for each body of <paramref name="by"/> that crosses a face and cuts nothing of it; or a failure: <see cref="ModelingDiagnostics.NotSplit"/> where none was divided, or where a piece of
    /// <paramref name="by"/> inside a face bounds nothing (it ends there, or joins its outline to a hole);
    /// <see cref="ModelingDiagnostics.ForeignSelection"/> where a face isn't the part's own; the kernel's where the split fails.
    /// </returns>
    /// <exception cref="ArgumentNullException">An argument is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">No faces are given.</exception>
    /// <exception cref="ArgumentException"><paramref name="by"/> has neither faces nor curves.</exception>
    public static Result<Part> SplitFaces(Part target, IEnumerable<Face> faces, IShape by) =>
        Failures.Try(() => (Part)FacesSplitOrThrow(target, faces, by));

    /// <summary>The sheet with <paramref name="faces"/> (its own) divided by <paramref name="by"/>, as a part's are.</summary>
    /// <inheritdoc cref="SplitFaces(Part, IEnumerable{Face}, IShape)"/>
    public static Result<Sketch> SplitFaces(Sketch target, IEnumerable<Face> faces, IShape by) =>
        Failures.Try(() => (Sketch)FacesSplitOrThrow(target, faces, by));

    private static ModelShape FacesSplitOrThrow(ModelShape target, IEnumerable<Face> faces, IShape by)
    {
        LayerArgumentNullException.ThrowIfNull(target);
        LayerArgumentNullException.ThrowIfNull(by);
        var list = Selection(faces, nameof(faces), "face", "to split");
        if (target is Part whole)
            whole.NeedsGeometry("faces to split");
        else
            ((Sketch)target).NeedsGeometry("faces to split");
        var tool = by.AsShape();
        if (tool.IsDefault || (tool.AllFaces().Length == 0 && tool.AllEdges().All(e => !e.TryGetCurve(out _, out _))))
            throw new LayerArgumentException("There is nothing to split by: give curves lying on the faces, or a shape with faces.", nameof(by));
        using var log = HistoryLog.Open();
        log.Bring(target);
        // New edges, as a Boolean's: measured until Verify proves them. What splits brings its class with it
        Assured.Inputs([by]);
        Assured.Boolean();
        return InFrame.Run(FacesSplitNear, WarningLog.OpenIn, target.Shape, (IReadOnlyList<Face>)[.. list.Select(f => (Face)f)], tool, target is Part).Object();
    }

    [NearOrigin]
    private static Made FacesSplitNear(Shape target, IReadOnlyList<Face> faces, Shape by, bool part)
    {
        if (Failures.Foreign(target.Faces().Select(f => (Shape)f), faces, "face", "to split") is { } foreign)
            throw foreign;
        var split = FaceSplits.SplitFaces(target, faces, by);
        if (!split.TryGetValue(out var built))
            throw split.Error!.Code == FeatureDiagnostics.NotSplit
                ? Failures.Expected(ModelingDiagnostics.NotSplit, split.Error.Message, shapes: [.. split.Error.Shapes])
                : Failures.Failed(split.Diagnostics);
        // The kernel's own word for a face left whole is this layer's, said once
        Failures.RaiseWarnings([.. split.Diagnostics.Select(d => d.Code == FeatureDiagnostics.FaceNotSplit
            ? Diagnostic.Warning(ModelingDiagnostics.FaceNotSplit, d.Message).WithShapes(d.Shapes) : d)]);
        return OnSurfaces(target, built!, part, "SplitFaces");
    }

    // ---- extend a sheet ----

    /// <summary>
    /// The sheet with <paramref name="edge"/>, a free edge of one of its faces, moved out by <paramref name="distance"/>, the
    /// face going on along its own surface to it: a cylinder's end moves along its axis, its side round it.
    /// </summary>
    /// <remarks>
    /// <para>
    /// The distance is measured along the surface, square to the edge, so the edge must be one all of whose points can go the
    /// same way by the same length: a straight edge of a plane; an edge round a cylinder, a cone, a sphere, a torus or a
    /// revolved surface; one along a cylinder; an end or a side of a surface extruded square to its section. The sides beside
    /// the edge go on square to it.
    /// </para>
    /// <para>The face keeps its tags, and the moved edge those of the edge.</para>
    /// </remarks>
    /// <param name="sheet">The sheet.</param>
    /// <param name="edge">One of its edges, with a face on one side only, and not a hole's.</param>
    /// <param name="distance">How far to move the edge, more than 1e-7.</param>
    /// <returns>
    /// The sheet, or a failure: <c>construction.extend-failed</c> where the edge isn't free or is a hole's, or isn't one that can be moved so
    /// (every edge of a free-form surface), where the distance is 5e8 or more or goes past the surface's range (a cone's tip, a sphere's pole,
    /// all the way round, the end of an extruded curve), its <see cref="DiagnosticValue.Limit"/> the most there is (too long by the distance between two places a thousandth of a
    /// revolved curve apart where it meets its axis), or where the
    /// face would meet the sheet anywhere else; <see cref="ModelingDiagnostics.ForeignSelection"/> where the edge isn't the sheet's.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="sheet"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="distance"/> isn't a number more than 1e-7.</exception>
    public static Result<Sketch> ExtendSheet(Sketch sheet, Edge edge, double distance) =>
        Failures.Try(() =>
        {
            LayerArgumentNullException.ThrowIfNull(sheet);
            if (!double.IsFinite(distance) || !(distance > 1e-7))
                throw new LayerArgumentOutOfRangeException(nameof(distance), distance, "The distance to extend a sheet by must be a number more than 1e-7.");
            sheet.NeedsGeometry("edge to extend");
            using var log = HistoryLog.Open();
            log.Bring(sheet);
            Assured.Exact("a face carried on along its own surface: exact by representation");
            return (Sketch)InFrame.Run(SheetExtendedNear, WarningLog.OpenIn, sheet.Shape, edge, distance).Object();
        });

    [NearOrigin]
    private static Made SheetExtendedNear(Shape sheet, Edge edge, double distance)
    {
        if (Failures.Foreign<Edge>(sheet.Edges().Select(e => (Shape)e), [edge], "edge", "to extend past") is { } foreign)
            throw foreign;
        return OnSurfaces(sheet, SurfaceExtend.ExtendSheet(sheet, edge, distance).ValueOrFailure(), false, "ExtendSheet") with { Trust = TagTrust.Replaces };
    }

    // ---- untrim a face ----

    /// <summary>
    /// The sheet with the holes of <paramref name="face"/>, one of its faces, filled along the face's own surface: every hole,
    /// or those with an edge among <paramref name="holes"/>. The face's outline and the other faces stay as they are.
    /// </summary>
    /// <param name="sheet">The sheet.</param>
    /// <param name="face">One of its faces.</param>
    /// <param name="holes">An edge of each hole to fill, or null for them all.</param>
    /// <returns>
    /// The sheet, or a failure: <c>construction.untrim-failed</c> where the face has no holes (a loop that goes round the surface,
    /// or round a pole or a tip, is part of the outline), an edge given isn't on one, another face uses a hole's edges (copy
    /// the face out with <see cref="UntrimFace(Face, IEnumerable{Edge}?)"/>), or the filled face would cross itself or meet
    /// another; <see cref="ModelingDiagnostics.ForeignSelection"/> where the face isn't the sheet's.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="sheet"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="holes"/> is given with no edges.</exception>
    public static Result<Sketch> UntrimFace(Sketch sheet, Face face, IEnumerable<Edge>? holes = null) =>
        Failures.Try(() =>
        {
            LayerArgumentNullException.ThrowIfNull(sheet);
            var named = NamedHoles(holes);
            sheet.NeedsGeometry("face to untrim");
            using var log = HistoryLog.Open();
            log.Bring(sheet);
            Assured.Exact("a face with its holes filled along its own surface: exact by representation");
            return (Sketch)InFrame.Run(FaceUntrimmedNear, WarningLog.OpenIn, sheet.Shape, face, named).Object();
        });

    /// <summary>
    /// A sheet of <paramref name="face"/> alone, a copy of it with its holes filled along its own surface: the lid of a block
    /// with a hole through it, taken from its top.
    /// </summary>
    /// <param name="face">The face, a solid's or a sheet's; what it was part of is left as it is.</param>
    /// <param name="holes">An edge of each hole to fill, or null for them all.</param>
    /// <returns>The sheet, or a failure, as <see cref="UntrimFace(Sketch, Face, IEnumerable{Edge}?)"/>'s.</returns>
    /// <exception cref="ArgumentException"><paramref name="face"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="holes"/> is given with no edges.</exception>
    public static Result<Sketch> UntrimFace(Face face, IEnumerable<Edge>? holes = null) =>
        Failures.Try(() =>
        {
            if (face.IsDefault)
                throw new LayerArgumentException("The face to untrim is null.", nameof(face));
            var named = NamedHoles(holes);
            using var log = HistoryLog.Open();
            // A face is a kernel shape, which carries no class of its own
            Assured.Selected<Face>([face]);
            Assured.Exact("a face with its holes filled along its own surface: exact by representation");
            return (Sketch)InFrame.Run(FaceUntrimmedNear, WarningLog.OpenIn, (Shape)face, face, named).Object();
        });

    private static IReadOnlyList<Edge> NamedHoles(IEnumerable<Edge>? holes)
    {
        if (holes is null)
            return [];
        Edge[] list = [.. holes];
        return list.Length > 0 ? list
            : throw new LayerArgumentOutOfRangeException(nameof(holes), "No edges are given: leave holes out to fill every hole.");
    }

    [NearOrigin]
    private static Made FaceUntrimmedNear(Shape shape, Face face, IReadOnlyList<Edge> holes)
    {
        if (Failures.Foreign<Face>(shape.Faces().Select(f => (Shape)f), [face], "face", "to untrim") is { } foreign)
            throw foreign;
        if (Failures.Foreign(shape.Edges().Select(e => (Shape)e), holes, "edge", "of a hole") is { } stranger)
            throw stranger;
        return OnSurfaces(shape, SurfaceExtend.UntrimFace(shape, face, holes.Count > 0 ? holes : null).ValueOrFailure(), false, "UntrimFace");
    }

    // The part or sheet the kernel made of one, with its record: of what is in the kernel's compound, so that compounds don't
    // pile up from step to step
    private static Made OnSurfaces(Shape given, ShapeWithHistory<Shape> built, bool part, string name) =>
        new(built.Shape.IsCompound() ? built.Shape.ChildShapes() : [built.Shape], part ? static s => new Part(s) : static s => new Sketch(s), ModelHistory.FromReplacing(built.History, [given], built.Shape), CreditRule.Carry, name);
}
