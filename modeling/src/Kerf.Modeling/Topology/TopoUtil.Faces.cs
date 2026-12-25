using Kerf.Construction;
using Kerf.Healing;
using Kerf.Measurement;

namespace Kerf.Modeling;

// The face, shell and extrusion helpers of build123d's topology/utils.py
internal static partial class TopoUtil
{
    /// <summary>The point of a face at normalised (u, v), each from 0 to 1 across the face's own parameter range.</summary>
    internal static Point3D FacePosition(Face face, double u, double v)
    {
        var (us, vs) = face.UVBounds().ValueOrFailure();
        face.TryGetSurface(out var surface);
        var p = surface!.Evaluate(us.Minimum + u * (us.Maximum - us.Minimum), vs.Minimum + v * (vs.Maximum - vs.Minimum));
        return p;
    }

    /// <summary>
    /// The unit normal of a face at normalised (u, v), with the face's own orientation: reversed faces point the
    /// other way from their surface.
    /// </summary>
    internal static Vector3D FaceNormal(Face face, double u = 0.5, double v = 0.5)
    {
        var (us, vs) = face.UVBounds().ValueOrFailure();
        return FaceNormalVector(face, us.Minimum + u * (us.Maximum - us.Minimum), vs.Minimum + v * (vs.Maximum - vs.Minimum)).Normalized();
    }

    /// <summary>The centre of mass of a face's area.</summary>
    internal static Point3D FaceCenter(Face face) => Measuring("centre", () => face.CenterOfArea(MeasuredMoments).ValueOrFailure());

    // How much further apart than the clean's own 1e-7 and 1e-12 two neighbours must be for this to be sure of them
    private const double SurelyAtAnAngle = 1e-6, SurelyApart = 1e-5;

    /// <summary>
    /// Whether a clean is sure to hand back what extruding this profile along its normal makes (decision 1895). It merges only
    /// through an edge two faces share, so only neighbouring sides could merge, and a side's edges only once its neighbour has gone.
    /// A case in doubt answers false and is cleaned: any curve but a line or a circle, any edge that isn't plainly part of a
    /// boundary, a vertex with other than two ends of edges, lines within a millionth of a radian of one line, circles
    /// within 1e-5 of one circle. A line and a circle make a plane and a cylinder, which the clean never merges.
    /// </summary>
    internal static bool NothingToCleanAfterExtruding(Face profile, Vector3D direction)
    {
        if (!profile.TryGetSurface(out var surface) || surface is not PlaneSurface plane)
            return false;
        if (Math.Abs(new Vector3D(plane.CoordinateSystem.ZDirection).Dot(direction.Normalized())) < 1 - 1e-12)
            return false;

        var edges = Explore(profile, ShapeKind.Edge);
        var seen = new HashSet<Shape>(ShapeComparer.Same);
        var curves = new Curve3D[edges.Count];
        var joints = new Dictionary<Shape, (int First, int Second, int Ends)>(ShapeComparer.Same);
        for (int i = 0; i < edges.Count; i++)
        {
            var edge = (Edge)edges[i];
            if (edge.Orientation is not (Orientation.Forward or Orientation.Reversed) || !seen.Add(edge))
                return false;
            if (!edge.TryGetCurve(out var curve, out _) || curve is not (LineCurve3D or CircleCurve3D))
                return false;
            curves[i] = curve;
            Shape first = edge.FirstVertex, last = edge.LastVertex;
            if (first.IsDefault || last.IsDefault)
                return false;
            foreach (var vertex in new[] { first, last })
            {
                joints[vertex] = joints.TryGetValue(vertex, out var joint) ? (joint.First, i, joint.Ends + 1) : (i, -1, 1);
            }
        }

        foreach (var (_, joint) in joints)
        {
            if (joint.Ends != 2)
                return false;
            if (joint.First != joint.Second && MightBeOne(curves[joint.First], curves[joint.Second]))
                return false;
        }
        return edges.Count > 0;
    }

    private static bool MightBeOne(Curve3D a, Curve3D b) => (a, b) switch
    {
        (LineCurve3D p, LineCurve3D q) => new Vector3D(p.Axis.Direction).Cross(new Vector3D(q.Axis.Direction)).Magnitude < SurelyAtAnAngle,
        (CircleCurve3D p, CircleCurve3D q) => Math.Abs(p.Radius - q.Radius) < SurelyApart
            && (p.Frame.Origin - q.Frame.Origin).Magnitude < SurelyApart,
        _ => false,
    };

    /// <summary>
    /// Whether a point lies on a face, its boundary included, within a tolerance: the kernel's <c>IsOnFace</c>, which for a face
    /// alone is its distance from the point against the tolerance, or within an edge's or a vertex's own tolerance of the
    /// boundary (kernel decision 3336; before 0.12 a point more than 1e-12
    /// off the face was off it, whatever the tolerance, as build123d's <c>Face.is_inside</c> still has it). Where the kernel
    /// couldn't decide (decision 2942), the modelling layer's failure <see cref="MeasurementDiagnostics.ClassificationUnknown"/>,
    /// as <c>IsInside</c> gives it.
    /// </summary>
    internal static bool PointOnFace(Face face, Point3D point, double tolerance = Constants.Tolerance)
    {
        var onFace = face.IsOnFace(point, tolerance);
        return onFace.TryKeep(out bool on) ? on
            : throw Failures.Expected(MeasurementDiagnostics.ClassificationUnknown, onFace.Error!.Message);
    }

    /// <summary>BRepCheck_Analyzer's own defaults, serial: for the checks of single faces the modelling layer makes.</summary>
    internal static readonly ValidationOptions SerialCheck = new() { Parallel = false };

    /// <summary>One shell from faces: a single face held in a shell of its own, or several sewn together.</summary>
    /// <exception cref="ArgumentException">No faces.</exception>
    /// <exception cref="ModelingException"><see cref="ModelingDiagnostics.SheetFailed"/>: the faces don't sew into one shell
    /// (decision 3374).</exception>
    internal static Shell MakeShell(IEnumerable<Face> faces, double tolerance = Constants.Tolerance)
    {
        var list = faces.ToList();
        if (list.Count == 0)
            throw new LayerArgumentException("a shell needs at least one face");
        if (list.Count == 1)
            return Shell.Create([list[0]]);
        var sewn = SewFaces(list.Select(f => (Shape)f), tolerance);
        // The geometry decides it, so a refusal, and a result op's failure (decision 3374)
        return sewn.IsShell() ? (Shell)sewn : throw Failures.Expected(ModelingDiagnostics.SheetFailed, "The faces don't sew into one connected shell.",
                                                                      shapes: [.. list.Select(f => (Shape)f)]);
    }

    /// <summary>
    /// The direction into a face's material across one of its edges. A valid face keeps its material on the left of
    /// every wire as it walks it, so the normal crossed with the edge's tangent (as the face walks the edge) points in.
    /// </summary>
    /// <exception cref="ArgumentException">The edge isn't an edge of the face.</exception>
    internal static Vector3D MaterialSide(Face face, Edge edge)
    {
        Edge? occurrence = null;
        foreach (var current in face.SubShapes<Edge>())
        {
            if (current.IsSame(edge))
            {
                occurrence = current;
                break;
            }
            if (occurrence is null && current.SharesGeometryWith(edge))
                occurrence = current;
        }
        if (occurrence is not { } found)
            throw new LayerArgumentException("the edge is not an edge of the face");
        var curve = found.ToCurve();
        var d = curve.Derivatives((curve.Range.Minimum + curve.Range.Maximum) / 2, 1);
        var tangent = d.FirstDerivative;
        if (found.Orientation == Orientation.Reversed)
            tangent = tangent.Reversed();
        return FaceNormalAt(face, d.Point).Cross(tangent.Normalized());
    }

    /// <summary>
    /// The shape extruded along <paramref name="direction"/>: a vertex makes an edge, an edge a face, a wire a shell,
    /// a face a solid and a shell a compound of solids.
    /// </summary>
    internal static Shape Extrude(Shape obj, Vector3D direction)
    {
        if (!(obj.IsVertex() || obj.IsEdge() || obj.IsWire() || obj.IsFace() || obj.IsShell()))
            throw new LayerArgumentException($"extrude not supported for {TypeName(obj)}");
        var vec = direction;
        var built = Failures.Get(obj.Extrude(vec), () => "extrude");
        var extrusion = Downcast(built.Shape);
        if (extrusion.Type == ShapeKind.CompositeSolid)
            extrusion = MakeCompound(Explore(extrusion, ShapeKind.Solid));
        // The prism's own record: its sides generated from the profile's edges, its far end from the profile, and a part of
        // the profile the kernel had to copy (to write into it) modified into its copy
        return extrusion.MadeFrom(built.History, [obj]);
    }

    /// <summary>
    /// A loft through wires, optionally starting or ending with a vertex (but with no vertex between wires), checked: a loft
    /// that folds back on itself fails (<c>construction.loft-folds</c>), a solid whose end section isn't planar, so its cap
    /// couldn't be made, fails with <see cref="ModelingDiagnostics.NotPlanar"/>, and another that isn't valid fails, carrying
    /// it, unless <paramref name="recoverable"/>: then it's returned, for the caller to recover and check. The kernel's
    /// warnings on the loft it made (kernel decision 3082: <c>construction.loft-knots-merged</c>) are raised for the result of
    /// the operation round it with <paramref name="forResult"/> (<see cref="WarningLog.Raise(Diagnostic)"/>), else noted, as a
    /// shorthand's are (<see cref="WarningLog.Raise(Diagnostic)"/>).
    /// </summary>
    internal static Shape MakeLoft(IEnumerable<Shape> objs, bool filled, bool ruled = false, bool recoverable = false, bool forResult = false) =>
        MakeLoft(objs, filled, ruled, recoverable, out _, forResult);

    // As the other, saying too the kernel loft's record of what each section's edges and vertices made (decision 2762)
    internal static Shape MakeLoft(IEnumerable<Shape> objs, bool filled, bool ruled, bool recoverable, out ShapeHistory? history,
                                   bool forResult = false)
    {
        history = null;
        var list = objs.ToList();
        if (list.Count < 2)
            throw new LayerArgumentException("More than one wire is required");
        int vertexCount = list.Count(o => o.IsVertex());
        if (vertexCount > 2)
            throw new LayerArgumentException("Only two vertices are allowed");
        if (vertexCount == 1 && !(list[0].IsVertex() || list[^1].IsVertex()))
            throw new LayerArgumentException("The vertex must be either at the beginning or end of the list");
        if (vertexCount == 2)
        {
            if (list.Count == 2)
                throw new LayerArgumentException("You can't have only 2 vertices to loft; try adding some wires");
            if (!(list[0].IsVertex() && list[^1].IsVertex()))
                throw new LayerArgumentException("The vertices must be at the beginning and end of the list");
        }
        // The loft no longer writes pcurves into the sections' edges (the kernel's unit 10H3), so they aren't copied
        var sections = list.Where(o => o.IsVertex() || o.IsWire()).Select(o => o).ToList();
        // Checked by the kernel: a fold, then validity, then a solid's volume. A loft's surface can fold back on itself and pass
        // the validity check (a closed loft of three squares, 4,294.75 for about 13,258), and one that doesn't cap was returned
        // invalid without a word
        // A solid's ends are capped by planar faces (the owner's ruling, decision 3045): a first or last section that doesn't
        // lie in a plane (within the loft's 1e-6 or its largest edge tolerance, as the loft's own cap search) is refused before
        // lofting, since its cap can't be made; a vertex end, a closed loft and a shell need no cap. A warp within the
        // tolerance is found after, if the loft comes out invalid (NonPlanarEnd)
        if (filled && WarpedEnd(sections) is { } warped)
            throw Failures.Expected(ModelingDiagnostics.NotPlanar,
                $"The loft's {(warped.First ? "first" : "last")} section (section {(warped.First ? 1 : list.Count)} of {list.Count}) doesn't lie in one plane, so the solid's end there can't be capped. A loft that makes a shell needs no caps.",
                shapes: warped.Wire);
        var made = Sweeps.Loft(sections, new LoftOptions { MakeSolid = filled, Ruled = ruled });
        if (!made.TryGetValue(out var built) && made.Error!.Code == DiagnosticCode.InvalidResult && made.TryGetInvalid(out var invalid))
        {
            // A solid's ends are capped by planar faces: a section that isn't planar leaves its end open, as every operation of
            // Kerf's that needs a planar face refuses one that isn't
            if (filled && NonPlanarEnd(list) is { } end)
                throw Failures.Expected(ModelingDiagnostics.NotPlanar,
                    $"The loft's {(end.First ? "first" : "last")} section doesn't lie in one plane, so the solid's end there can't be capped and the solid isn't valid. A loft that makes a shell needs no caps.",
                    made.Diagnostics, shapes: end.Wire);
            if (recoverable)
                built = invalid;
        }
        // Sections in one plane make a "valid" solid of nothing (decision 1927), which the kernel's check finds
        if (built is null && made.Error!.Code == ConstructionDiagnostics.NoVolume && made.TryGetInvalid(out var flat))
            throw Failures.Expected(ConstructionDiagnostics.NoVolume, "The loft encloses no volume: its sections lie in one plane.", shapes: flat.Shape);
        var result = built ?? Failures.Get(made, () => "loft");
        // The kernel's warnings on a loft it built, kept or to be recovered (kernel decision 3082: construction.loft-knots-merged)
        foreach (var diagnostic in made.Diagnostics)
            if (!diagnostic.IsError)
                if (forResult)
                    WarningLog.Raise(diagnostic);
                else
                    WarningLog.Raise(diagnostic);
        history = result.History;
        return result.Shape;
    }

    // The loft's first or last section, if it's a wire that no plane holds within the tolerance the loft's own plane search
    // allows its caps (its pres3d, 1e-6) or its largest edge tolerance if that's larger, so an end the loft would cap flat
    // isn't refused; a closed loft has no ends, and a vertex needs no cap
    private const double LoftCapTolerance = 1e-6;

    private static (Wire Wire, bool First)? WarpedEnd(List<Shape> sections)
    {
        if (sections.Count > 2 && sections[0].IsWire() && sections[^1].IsWire() && sections[0].IsSame(sections[^1]))
            return null;
        foreach (var (section, first) in new[] { (sections[0], true), (sections[^1], false) })
        {
            if (!section.IsWire())
                continue;
            var wire = (Wire)section;
            var tolerance = LoftCapTolerance;
            foreach (var edge in wire.AllEdges())
                tolerance = Math.Max(tolerance, edge.Tolerance);
            if (!wire.TryFindSurface(tolerance, out _, planarOnly: true))
                return (wire, first);
        }
        return null;
    }

    // The loft's first or last section, if it's a wire that doesn't lie in one plane; a closed loft has no ends. Asked only of
    // a loft that came out invalid, so to a billionth of its size: a section warped by less than its edges' tolerance (1e-7
    // to 5e-7) is planar to them, yet its cap came out invalid, and it's the warp that did it
    private static (Wire Wire, bool First)? NonPlanarEnd(List<Shape> sections)
    {
        if (sections.Count > 2 && sections[0].IsWire() && sections[^1].IsWire() && sections[0].IsSame(sections[^1]))
            return null;
        foreach (var (section, first) in new[] { (sections[0], true), (sections[^1], false) })
            if (section.IsWire() && OutOfPlane((Wire)section) is var (off, size) && off > 1e-9 * Math.Max(1.0, size))
                return ((Wire)section, first);
        return null;
    }

    // How far the wire's points (nine along each edge) lie from their plane (Newell's normal through their centroid), and
    // its size: the kernel's plane search allows the edges' tolerance, which a cap made of it doesn't
    private static (double Off, double Size) OutOfPlane(Wire wire)
    {
        var points = wire.Edges().SelectMany(e => Enumerable.Range(0, 9).Select(i => e.PositionAt(i / 8.0))).ToList();
        if (points.Count < 3)
            return (0, 0);
        var centre = new Point3D(points.Average(p => p.X), points.Average(p => p.Y), points.Average(p => p.Z));
        double nx = 0, ny = 0, nz = 0;
        for (int i = 0; i < points.Count; i++)
        {
            var (a, b) = (points[i], points[(i + 1) % points.Count]);
            nx += (a.Y - b.Y) * (a.Z + b.Z);
            ny += (a.Z - b.Z) * (a.X + b.X);
            nz += (a.X - b.X) * (a.Y + b.Y);
        }
        double length = Math.Sqrt(nx * nx + ny * ny + nz * nz);
        double size = points.Max(p => (p - centre).Magnitude);
        if (!(length > 0))
            return (double.PositiveInfinity, size);
        return (points.Max(p => Math.Abs(((p.X - centre.X) * nx + (p.Y - centre.Y) * ny + (p.Z - centre.Z) * nz) / length)), size);
    }

    /// <summary>A planar face from an outer wire and holes.</summary>
    /// <exception cref="ModelingException"><see cref="ModelingDiagnostics.LoopNotClosed"/>: there are holes and a wire isn't
    /// closed (decision 3374); <see cref="ModelingDiagnostics.NotPlanar"/>: the wires aren't coplanar; or OCCT can't build
    /// the face.</exception>
    /// <param name="outerWire">The outer wire.</param>
    /// <param name="innerWires">The holes.</param>
    /// <param name="checkResult">Whether a face that isn't valid fails: not for a face only used to reach the wire's corners or
    /// its area, which may be a hole's wire, or open.</param>
    internal static Face MakeFaceFromWires(Wire outerWire, IEnumerable<Wire>? innerWires = null, bool checkResult = true)
    {
        var inner = innerWires?.ToList() ?? [];
        if (inner.Count > 0 && !outerWire.IsClosed)
            throw Failures.Expected(ModelingDiagnostics.LoopNotClosed, "Can't build a face with holes: its outer wire isn't closed.", shapes: [outerWire]);
        var verification = MakeCompound([outerWire, .. inner]);
        if (!verification.TryFindSurface(-1, out _, planarOnly: true))
            throw Failures.Expected(ModelingDiagnostics.NotPlanar, "The wires don't lie in one plane, so they bound no planar face.",
                                    shapes: [outerWire, .. inner.Select(w => (Shape)w)]);

        var topoWire = (Wire)Fix(outerWire);
        var holes = new List<Wire>();
        foreach (var innerWire in inner)
        {
            if (!innerWire.IsClosed)
                throw Failures.Expected(ModelingDiagnostics.LoopNotClosed, "Can't build a face with holes: one of its inner wires isn't closed.", shapes: [innerWire]);
            holes.Add((Wire)Fix(innerWire));
        }
        // The fix below checks the face
        var made = Face.FromWires(topoWire, holes, planarOnly: true, checkResult: false);
        if (!made.TryKeep(out var face))
            throw Failures.Expected(ModelingDiagnostics.FaceFailed, "The face couldn't be made from its wires.", made);
        // The fix can split a face too narrow for its tolerance into pieces (a superellipse 1.5e-7 wide, decision 2029)
        var fixedFace = Failures.Get(face.FixFace(checkResult), () => "fix face").Shape;
        return fixedFace.TryAs(out Face one) ? one
            : throw Failures.Expected(ModelingDiagnostics.FaceFailed, $"The wires bound no single face: fixing the face made a {fixedFace.Type}.", shapes: fixedFace);
    }

    /// <summary>
    /// A face on the (untrimmed) surface of <paramref name="surfaceFace"/> bounded by wires lying on it. The face is
    /// fixed afterwards, which supplies the seam of a periodic surface the wires wrap around.
    /// </summary>
    internal static Face MakeFaceOnSurface(Face surfaceFace, Wire outerWire, IEnumerable<Wire>? innerWires = null)
    {
        surfaceFace.TryGetSurface(out var surface);
        var made = Face.FromSurface(surface!, boundary: outerWire, holes: innerWires ?? [], checkResult: false);
        if (!made.TryKeep(out var built))
            throw Failures.Expected(ModelingDiagnostics.FaceFailed, "The face couldn't be made on the surface from its wires.", made);
        var fixedShape = Fix(built);
        if (fixedShape.Type != ShapeKind.Face)
            throw Failures.Expected(ModelingDiagnostics.FaceFailed, "The wires bound no single face on the surface.", shapes: fixedShape);
        var result = (Face)fixedShape;
        if (!result.Validate(SerialCheck).IsValid)
            throw Failures.Expected(ModelingDiagnostics.FaceFailed, "The wires don't lie on the surface, so the face isn't valid.", shapes: result);
        return result;
    }

    /// <summary>
    /// What a shape's centre is weighed by: the volume of its solids if it has one, else the area of its faces, else the length
    /// of its edges, through compounds at any depth; null for vertices alone, which weigh alike (decision 79204).
    /// </summary>
    internal static Dimension? DimensionWeighed(Shape shape)
    {
        switch (ShapeTypeOf(shape))
        {
            case ShapeKind.Vertex:
                return null;
            case ShapeKind.Edge or ShapeKind.Wire:
                return Dimension.Length;
            case ShapeKind.Face or ShapeKind.Shell:
                return Dimension.Area;
            case ShapeKind.Compound:
                // Compounds nest 64 deep at most
                Dimension? most = null;
                foreach (var child in shape.ChildShapes())
                {
                    if (!IsNothing(child) && DimensionWeighed(child) is { } dimension && !(most >= dimension))
                        most = dimension;
                }

                return most;
            default:
                return Dimension.Volume;
        }
    }
}

/// <summary>Small helpers from build123d's topology utils that are part of its public API.</summary>
internal static partial class TopologyUtils
{
    /// <summary>Cartesian coordinates of a polar point (angle in degrees).</summary>
    public static (double X, double Y) Polar(double length, double angle) =>
        (length * Math.Cos(angle * Constants.DegToRad), length * Math.Sin(angle * Constants.DegToRad));

    /// <summary>Whether two numbers are close: <c>math.isclose</c> with an absolute tolerance of 1e-14 by default.</summary>
    public static bool IsCloseB(double x, double y, double relTol = 1e-9, double absTol = 1e-14) =>
        x == y || Math.Abs(x - y) <= Math.Max(relTol * Math.Max(Math.Abs(x), Math.Abs(y)), absTol);

    /// <summary>The shapes of either list whose OCCT shape isn't in both.</summary>
    public static List<Shape> Delta(IEnumerable<Shape> shapesOne, IEnumerable<Shape> shapesTwo)
    {
        var one = shapesOne.ToList();
        var two = shapesTwo.ToList();
        var twoSet = two.ToHashSet(ShapeComparer.Same);
        var onlyOne = one.Where(s => !twoSet.Contains(s)).ToHashSet(ShapeComparer.Same);
        return one.Concat(two).Where(onlyOne.Contains).ToList();
    }

    /// <summary>The diagonal of the bounding box of one or more shapes.</summary>
    public static double FindMaxDimension(IEnumerable<Shape> shapes)
    {
        var composite = TopoUtil.MakeCompound(shapes.Select(s => s));
        return composite.BoxWithWarnings().Diagonal;
    }

    /// <summary>The edges of <paramref name="combined"/> that none of <paramref name="objects"/> had.</summary>
    public static ShapeList<Edge> NewEdges(IEnumerable<Shape> objects, Shape combined)
    {
        var combinedEdges = combined.Edges().Where(e => !e.IsEmpty).Select(e => e).ToList();
        var originalEdges = objects.SelectMany(o => o.Edges()).Where(e => !e.IsEmpty).Select(e => e).ToList();
        if (combinedEdges.Count == 0)
            return [];
        // Non-destructive, as all the modelling layer's Booleans: the inputs' tolerances are left alone
        var result = originalEdges.Count == 0
            ? TopoUtil.MakeCompound(combinedEdges.Select(e => (Shape)e))
            : Failures.Get(TopoUtil.Boolean(BooleanKind.Cut, [.. combinedEdges.Select(e => (Shape)e)], [.. originalEdges.Select(e => (Shape)e)]), () => "cut").Shape;
        var edges = new List<Edge>();
        foreach (var edge in TopoUtil.Explore(result, ShapeKind.Edge))
            edges.Add((Edge)(edge));
        return new ShapeList<Edge>(edges);
    }
}

internal static partial class TopologyUtils
{
    /// <summary>
    /// A key function giving each shape's topological distance from <paramref name="other"/>, for
    /// <c>OrderBy</c> and <c>GroupBy</c>. Distances are measured over the
    /// whole topology of <paramref name="parent"/>: the references are 0, shapes
    /// connected to them 1, and so on; unreachable shapes are infinitely far.
    /// </summary>
    /// <remarks>
    /// The shapes must all be of one kind: vertices (connected by edges), edges or wires (by vertices), faces (by edges),
    /// or shells or solids (by faces).
    /// </remarks>
    /// <exception cref="ArgumentException">
    /// No references, mixed or unsupported kinds, or sources not in <paramref name="parent"/>.
    /// </exception>
    public static Func<T, double> TopoDistanceTo<T>(Shape parent, params IEnumerable<T> other) where T : IShape
    {
        var distance = TopoDistanceTo(parent, other.Select(s => s.AsShape()));
        return s => distance(s.AsShape());
    }

    /// <summary>
    /// A key function giving each shape's topological distance from <paramref name="other"/> (see the other form).
    /// </summary>
    public static Func<Shape, double> TopoDistanceTo(Shape parent, IEnumerable<Shape> other)
    {
        var sources = other.ToList();
        if (sources.Count == 0)
            throw new LayerArgumentException("Cannot measure topological distance to an empty object");
        var peerType = sources[0].Type;
        if (sources.Any(s => s.Type != peerType))
            throw new LayerArgumentException("Topological distance requires shapes of the same type");
        ShapeKind? connector = peerType switch
        {
            ShapeKind.Vertex => null,
            ShapeKind.Edge or ShapeKind.Wire => ShapeKind.Vertex,
            ShapeKind.Face => ShapeKind.Edge,
            ShapeKind.Shell or ShapeKind.Solid => ShapeKind.Face,
            _ => throw new LayerArgumentException($"Topological distance is not supported for {peerType}"),
        };
        IEnumerable<Shape> peers = peerType switch
        {
            ShapeKind.Vertex => parent.Vertices().AsShapes(),
            ShapeKind.Edge => parent.Edges().AsShapes(),
            ShapeKind.Wire => parent.Wires().AsShapes(),
            ShapeKind.Face => parent.Faces().AsShapes(),
            ShapeKind.Shell => parent.Shells().AsShapes(),
            _ => parent.Solids().AsShapes(),
        };
        var peerList = peers.Where(p => !p.IsEmpty).ToList();
        // Shapes are equal (and hash) by IsSame, as build123d's hasher lookup is
        var lookup = new Dictionary<Shape, Shape>(ShapeComparer.Same);
        foreach (var p in peerList)
            lookup.TryAdd(p, p);
        var peerTopo = peerList.Select(p => p).ToList();
        if (sources.Any(s => !lookup.ContainsKey(s) && TopoUtil.FindSame(s, peerTopo) is null))
            throw new LayerArgumentException("Topological distance needs shapes selected from the parent shape.");
        Shape? PeerOf(Shape shape)
        {
            if (shape.IsEmpty)
                return null;
            if (lookup.TryGetValue(shape, out var peer))
                return peer;
            // Allow for the shape having been moved
            return TopoUtil.FindSame(shape, peerTopo) is { } match ? lookup[(match)] : null;
        }

        var neighbours = peerList.Distinct(ShapeComparer.Same).ToDictionary(p => p, _ => new HashSet<Shape>(ShapeComparer.Same), ShapeComparer.Same);
        {
            var graph = ShapeGraph.Of(parent);
            if (connector is null)
            {
                // Vertices are neighbours across an edge
                foreach (var key in graph.OfType(ShapeKind.Vertex))
                {
                    if (!lookup.TryGetValue((key), out var vertexPeer))
                        continue;
                    foreach (var e in graph.Ancestors(key, ShapeKind.Edge))
                    {
                        var edge = (Edge)e;
                        foreach (var end in new[] { edge.FirstVertex, edge.LastVertex })
                            if (lookup.TryGetValue((end), out var n) && n != vertexPeer)
                                neighbours[vertexPeer].Add(n);
                    }
                }
            }
            else
            {
                // Peers are neighbours across a shared connector
                foreach (var key in graph.OfType(connector.Value))
                {
                    var list = graph.Ancestors(key, (peerType));
                    var connected = list.Select(s => lookup.GetValueOrDefault((s))).OfType<Shape>().ToList();
                    foreach (var a in connected)
                        foreach (var b in connected)
                            if (a != b)
                                neighbours[a].Add(b);
                }
            }
        }

        // Breadth-first from the references
        var distances = new Dictionary<Shape, int>(ShapeComparer.Same);
        var frontier = new Queue<Shape>();
        foreach (var source in sources)
            if (PeerOf(source) is { } peer && distances.TryAdd(peer, 0))
                frontier.Enqueue(peer);
        while (frontier.Count > 0)
        {
            var current = frontier.Dequeue();
            foreach (var n in neighbours[current])
                if (distances.TryAdd(n, distances[current] + 1))
                    frontier.Enqueue(n);
        }

        return obj =>
        {
            if (obj.Type != peerType)
                throw new LayerArgumentException("Topological distance requires shapes of the same type");
            if (PeerOf(obj) is not { } peer)
                throw new LayerArgumentException("Topological distance needs shapes selected from the parent shape.");
            return distances.TryGetValue(peer, out var d) ? d : double.PositiveInfinity;
        };
    }
}
