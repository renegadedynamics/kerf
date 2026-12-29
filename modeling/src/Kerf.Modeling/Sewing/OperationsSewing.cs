using System.Collections.Immutable;
using System.Globalization;
using Kerf.Construction;

namespace Kerf.Modeling;

/// <summary>How <see cref="Operations.Enclose(IEnumerable{IShape}, EncloseOptions?)"/> and
/// <see cref="Operations.Openings"/> sew faces.</summary>
public sealed record EncloseOptions
{
    /// <summary>The default options.</summary>
    public static EncloseOptions Default { get; } = new();

    /// <summary>
    /// The largest gap the sewing closes between edges, mm; null (the default) for the default relative to the faces'
    /// size, the larger of 1e-6 mm and 1e-9 times their box's diagonal (decision 3714), so anything up to 1 m across sews
    /// within 1e-6 mm and a larger model within 1e-9 of its size (1e-5 mm at 10 m). Edges further apart stay free. A gap closed that is
    /// more than the edges' own tolerances allow is a warning, <see cref="ModelingDiagnostics.SewToleranceRaised"/>, with
    /// the gap, never a tolerance raised without a word.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">Given, and not finite and more than zero.</exception>
    public double? Tolerance
    {
        get;
        init => field = value is null || double.IsFinite(value.Value) && value > 0 ? value
            : throw new LayerArgumentOutOfRangeException(nameof(value), value, "A sewing tolerance must be finite and more than zero.");
    }
}

/// <summary>How <see cref="Operations.Sew"/> sews faces into a sheet.</summary>
public sealed record SheetOptions
{
    /// <summary>The default options.</summary>
    public static SheetOptions Default { get; } = new();

    /// <summary>
    /// The largest gap the sewing closes between edges, mm; null (the default) for the larger of 1e-6 mm and 1e-9 times
    /// the faces' box's diagonal, as <see cref="EncloseOptions.Tolerance"/> (decision 3714). A gap closed past the edges'
    /// own tolerances is the warning <see cref="ModelingDiagnostics.SewToleranceRaised"/>.
    /// </summary>
    /// <exception cref="ArgumentOutOfRangeException">Given, and not finite and more than zero.</exception>
    public double? Tolerance
    {
        get;
        init => field = value is null || double.IsFinite(value.Value) && value > 0 ? value
            : throw new LayerArgumentOutOfRangeException(nameof(value), value, "A sewing tolerance must be finite and more than zero.");
    }

    /// <summary>Merge the faces lying in one plane that touch into one face, first.</summary>
    public bool MergeCoplanar { get; init; }
}

/// <summary>
/// An opening in faces sewn together: a run of free edges (each on one face only) round a hole, as
/// <see cref="Operations.Openings"/> finds and <see cref="ModelingDiagnostics.EncloseOpen"/> reports them (decision 3613).
/// </summary>
/// <param name="Edges">Its edges in order round it: the edges given where the sewing kept them as they were.</param>
/// <param name="Loop">Its edges as one closed wire, ready for <see cref="Patch"/>; null where they don't close into one
/// loop (they stop, or branch where the faces don't say which way).</param>
/// <param name="Gap">
/// Its largest gap: the most that a point of its edges is from the nearest free edge of another opening, mm; where it is
/// the only opening, from its own other edges (a slit's width; about half the width of a missing face). Measured at every
/// knot and several points in each span of its edges, each local largest refined (decision 3617), every distance one
/// between actual points: sampled, not proved, so <see cref="FigureBasis.Measured"/>, or <see cref="FigureBasis.AtLeast"/>
/// where an edge's sampling or its peaks' refinement was capped, or where an edge is an offset curve (decisions 3620,
/// 3484). A small one is a seam left open (a tolerance past it sews it); a large one, a
/// face missing. Null only for a lone opening of one edge closed on itself (a round hole).
/// </param>
/// <param name="GapAt">The point of its edges where <see cref="Gap"/> is reached; null with it.</param>
public sealed record Opening(ImmutableArray<Edge> Edges, Wire? Loop, Figure? Gap, Point3D? GapAt)
{
    /// <summary>Whether <paramref name="edge"/> is one of its edges (the same edge, <c>IsSame</c>).</summary>
    public bool Contains(Edge edge) => Edges.Any(e => e.IsSame(edge));
}

public static partial class Operations
{
    /// <summary>
    /// Faces of any surface sewn into one sheet, a shell, open or closed, each face's record kept (decisions 3045 and
    /// 3614): an open quilt of patches, network surfaces, lofts' and parts' faces. With
    /// <see cref="SheetOptions.MergeCoplanar"/>, the faces lying in one plane that touch are merged into one first.
    /// <see cref="Enclose(IEnumerable{IShape}, EncloseOptions?)"/> makes a solid of faces that close.
    /// </summary>
    /// <param name="surfaces">The faces, or shapes holding them (sketches, parts, shells).</param>
    /// <param name="options">The sewing tolerance and the coplanar merge; <see cref="SheetOptions.Default"/> if null.</param>
    /// <returns>
    /// The sheet, with the warning <see cref="ModelingDiagnostics.SewToleranceRaised"/> where the sewing closed a gap past
    /// the edges' own tolerances; or the failure <see cref="ModelingDiagnostics.SheetFailed"/>: faces that don't sew into one
    /// connected shell, or a shell not valid or not manifold; <see cref="ModelingDiagnostics.NoFaces"/> where no faces were
    /// given.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="surfaces"/> is null.</exception>
    public static Result<Sketch> Sew(IEnumerable<IShape> surfaces, SheetOptions? options = null)
    {
        var given = Listed(surfaces);
        options ??= SheetOptions.Default;
        return Failures.Try(() =>
        {
            using var log = HistoryLog.Open();
            log.Bring(given);
            var faces = FacesOf(given, "sew");
            if (options.MergeCoplanar)
                faces = TwoD.MergeCoplanarFaces(faces).Faces;
            var sheet = ShellExtensions.SewnSheet(faces, [.. faces.Select(f => ModelHistory.Of([f])).OfType<ModelHistory>()], options.Tolerance, anySurface: true, state: true);
            return (Sketch)new Sketch((Shape)sheet).MadeBy(ModelHistory.Of([sheet]), CreditRule.Carry, "Sew");
        });
    }

    /// <summary>
    /// The openings left where faces are sewn together within a tolerance (decision 3613): each run of free edges round a
    /// hole, in order, as a loop <see cref="Patch"/> can span, with its largest gap to the other openings' edges. A missing
    /// face is an opening with a large gap; a seam the tolerance didn't close is two openings with a small one. Empty where
    /// the faces close. The opening through a picked edge is the one that <see cref="Opening.Contains"/> it.
    /// </summary>
    /// <param name="surfaces">The faces, or shapes holding them (sketches, parts, shells).</param>
    /// <param name="options">The sewing tolerance; <see cref="EncloseOptions.Default"/> if null.</param>
    /// <returns>The openings, in the order of their first edge among the faces; or <see cref="ModelingDiagnostics.NoFaces"/>.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="surfaces"/> is null.</exception>
    public static Result<ImmutableArray<Opening>> Openings(IEnumerable<IShape> surfaces, EncloseOptions? options = null)
    {
        var given = Listed(surfaces);
        options ??= EncloseOptions.Default;
        return Failures.Try(() =>
        {
            var faces = FacesOf(given, "find the openings of");
            return Sewing.Sew(faces, Sewing.Tolerance(options.Tolerance, faces, state: true), checkResult: false, "openings",
                              sewn => Sewing.Openings(sewn, faces).ToImmutableArray());
        });
    }

    /// <summary>
    /// The run of edges of <paramref name="within"/> that meet <paramref name="picked"/> end to end, each carrying on
    /// smoothly from the last (decision 3615): the side of a rounded slot from one of its edges, a fillet's edge round a
    /// part. At each end it goes on along the one edge of the shape there whose tangent carries on from the last edge's
    /// within <paramref name="tolerance"/>; it stops where none does, or more than one does. A closed run is a closed wire.
    /// </summary>
    /// <param name="within">The shape whose edges are followed.</param>
    /// <param name="picked">The edge to start from, one of <paramref name="within"/>'s own.</param>
    /// <param name="tolerance">The largest turn between one edge and the next, 0.5° if null.</param>
    /// <returns>The run as a wire, the picked edge in it; or <see cref="ModelingDiagnostics.ForeignSelection"/> where the
    /// edge isn't the shape's own.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="within"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException"><paramref name="tolerance"/> isn't between 0° and 90°, 0° excluded.</exception>
    public static Result<Wire> TangentChain(IShape within, Edge picked, Angle? tolerance = null)
    {
        LayerArgumentNullException.ThrowIfNull(within);
        var limit = tolerance ?? Angle.FromDegrees(0.5);
        if (!(limit.Radians > 0 && limit <= Angle.RightAngle))
            throw new LayerArgumentOutOfRangeException(nameof(tolerance), limit, "A tangent chain's tolerance must be more than 0° and at most 90°.");
        return Failures.Try(() =>
        {
            var shape = within.AsShape();
            if (Failures.Foreign(shape.IsDefault ? [] : shape.SubShapes<Edge>().Select(e => (Shape)e), [picked], "edge", "to chain from") is { } foreign)
                throw foreign;
            var chain = Chains.Tangent(shape, picked, limit.Radians);
            return Failures.Get(Wire.FromEdges(chain), () => "chain");
        });
    }

    // The faces of the shapes given, or the failure that there are none
    private static List<Face> FacesOf(List<IShape> given, string what)
    {
        var faces = given.SelectMany(g => g.AsShape().IsDefault ? [] : g.AsShape().SubShapes<Face>().ToList()).ToList();
        if (faces.Count == 0)
            throw Failures.NoFaces(what, given.Select(g => g.AsShape()));
        return faces;
    }

    // The openings enclose-open's message names; the rest are counted, each still its own enclose-opening (decision 3618)
    private const int MessageOpenings = 10;

    // The failure enclose-open: the free edges its shapes, then one diagnostic for each opening
    private static ModelingException Open(List<Opening> openings, IReadOnlyList<Shape> free, double tolerance)
    {
        var said = new List<string>();
        var each = new List<Diagnostic>();
        for (int i = 0; i < openings.Count; i++)
        {
            var o = openings[i];
            string loop = o.Loop is null ? $"a run of {o.Edges.Length} edge{(o.Edges.Length == 1 ? "" : "s")} that doesn't close into one loop" : $"a loop of {o.Edges.Length} edge{(o.Edges.Length == 1 ? "" : "s")}";
            string gap = o.Gap is { } g && o.GapAt is { } at
                // Worded as what it is (decision 3483): the largest measured, never "at most"
                ? string.Create(CultureInfo.InvariantCulture, $", {g.Value:G3} mm from {(openings.Count == 1 ? "its own other edges" : "another opening's edges")} at its widest ({(g.Basis == FigureBasis.AtLeast ? "at least: its sampling was capped" : "the largest measured")}, at {Formatting.Point(at)})")
                : ", the only one, one edge closed on itself";
            if (i < MessageOpenings)
                said.Add($"opening {i + 1}, {loop}{gap}");
            var d = Diagnostic.Info(ModelingDiagnostics.EncloseOpening, string.Create(CultureInfo.InvariantCulture, $"Opening {i + 1}: {loop}{gap}."))
                .WithValue("opening", i + 1).WithValue("edges", o.Edges.Length);
            if (o.Gap is { } value && o.GapAt is { } p)
                d = d.WithValue("gap", value.Value).WithValue("x", p.X).WithValue("y", p.Y).WithValue("z", p.Z);
            each.Add(d.WithShapes(o.Loop is { } w ? new[] { (Shape)w } : o.Edges.Select(e => (Shape)e)));
        }
        // A tolerance closes an opening only where its far side runs alongside it, a seam or slit: its gap a small part of
        // its length round (under a hundredth). A missing face's gap is half its width, which no tolerance sews (decision
        // 3621)
        double? smallest = openings.Where(o => o.Gap is { } g && g.Value < 0.01 * o.Edges.Sum(e => e.Length)).Select(o => o.Gap!.Value.Value)
            .DefaultIfEmpty(double.NaN).Min() is var s && double.IsFinite(s) ? s : null;
        string hint = smallest is { } least
            ? string.Create(CultureInfo.InvariantCulture, $" A sewing tolerance (EncloseOptions.Tolerance) past {least:G3} mm closes the narrowest seam; add the faces missing, or patch the other openings (Patch, Opening.Loop).")
            : " Add the faces missing, or patch the openings (Patch, Opening.Loop).";
        var error = Diagnostic.Error(ModelingDiagnostics.EncloseOpen, string.Create(CultureInfo.InvariantCulture,
                $"The faces don't close: sewn within {tolerance:G3} mm, {free.Count} edge{(free.Count == 1 ? "" : "s")} {(free.Count == 1 ? "is" : "are")} on one face only, in {openings.Count} opening{(openings.Count == 1 ? "" : "s")}: {string.Join("; ", said)}{(openings.Count > MessageOpenings ? $"; and {openings.Count - MessageOpenings} more (each an enclose-opening after this)" : "")}.{hint}"))
            .WithValue("count", free.Count).WithValue("openings", openings.Count).WithShapes(free);
        return Failures.Failed([error, .. each]);
    }
}
