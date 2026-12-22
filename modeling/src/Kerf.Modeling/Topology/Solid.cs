using System.Globalization;
using Kerf.Construction;
using Kerf.Features;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Offsets;

namespace Kerf.Modeling;

/// <summary>
/// A closed volume bounded by shells: the three-dimensional element of a model, and what booleans usually work on.
/// </summary>
public static partial class SolidExtensions
{
    extension(Solid self)
    {

        internal Solid TopoSolid => (Solid)self;

        /// <summary>The solid with a draft of <paramref name="angle"/> applied to planar, cylindrical or conical faces.</summary>
        /// <exception cref="ModelingException">
        /// The draft can't be added to a face, or built, or a face isn't a plane, cylinder or cone: the shorthand's failure.
        /// <see cref="Operations.Draft(IShape, IEnumerable{Face}, Frame3D, Angle)"/> returns it as a result, with the code
        /// <see cref="ModelingDiagnostics.DraftFailed"/> and the face as the error's shape.
        /// </exception>
        public Solid Draft(IEnumerable<Face> faces, Frame3D neutralPlane, Angle angle)
        {
            var faceList = faces.ToList();
            foreach (var face in faceList)
                if (face.GeometryKind is not (GeometryKind.Plane or GeometryKind.Cylinder or GeometryKind.Cone))
                    throw Failures.Expected(ModelingDiagnostics.DraftFailed,
                        $"The face to draft is a {face.GeometryKind}: a draft takes planes, cylinders and cones only.", shapes: face);
            var dir = neutralPlane.ZDirection.ToDirection();
            var pln = new Plane3D(new CoordinateSystem(neutralPlane));
            var drafted = self.Draft(faceList.Select(f => f), dir, angle, pln);
            if (!drafted.TryKeep(out var built))
            {
                var error = drafted.Error!;
                Shape? problem = error.Shapes is [var shape, ..] ? shape : null;
                // A face that couldn't be drafted is the problematic shape itself; a build that failed has no face
                if (problem is { } p && p.IsFace() && faceList.FirstOrDefault(f => f.IsSame(p)) is { } face)
                    throw Failures.Expected(ModelingDiagnostics.DraftFailed, $"The draft can't be added to the face at {face.Center().Describe("G6")}.",
                                            drafted.Diagnostics, null, p);
                throw Failures.Expected(ModelingDiagnostics.DraftFailed, "The drafted solid couldn't be built.", drafted.Diagnostics, null,
                                        problem is { } q ? [q] : []);
            }
            var result = (Solid)built.Shape;
            return (Solid)result.MadeBy(ModelHistory.FromAlgorithm(s => built.History.Modified(s), s => built.History.Generated(s),
                                                                   [self], result));
        }

        // ---- Contacts ----

        /// <summary>
        /// Where this solid's boundary contacts another shape without their interiors overlapping: shared faces, edges and
        /// vertices with another solid, face or shell; edge ends and tangent points on the boundary for an edge or wire.
        /// </summary>
        internal ShapeList<Shape> TouchOfSolid(Shape other, double tolerance = 1e-6) => self.TouchCore(other, tolerance, null);

        internal ShapeList<Shape> TouchCore(Shape other, double tolerance, List<Shape>? foundSolids)
        {
            bool VertexOnEdges(Vertex v, IEnumerable<Edge> edges) => edges.Any(e => v.DistanceTo(e) <= tolerance);
            bool VertexOnFace(Vertex v, Face f) => v.DistanceTo(f) <= tolerance;
            bool VertexOnFaces(Vertex v, IEnumerable<Face> faces) => faces.Any(f => VertexOnFace(v, f));
            // Distance can't tell an edge on a face from one crossing it, so ask for the common part
            bool OnFaces(Shape s, IEnumerable<Face> faces) => faces.Any(f => ShapeExtensions.BoolOpList([s], [f], BooleanKind.Common).Count > 0);
            bool EdgeOnFaces(Edge e, IEnumerable<Face> faces) => OnFaces(e, faces);
            (Point3D, Vector3D) PointNormal(Face face, double u, double v)
            {
                var (u0, u1, v0, v1) = face.ParameterRange();
                double pu = u0 + u * (u1 - u0), pv = v0 + v * (v1 - v0);
                return ((face.ToSurface().ValueOrFailure().Evaluate(pu, pv)), TopoUtil.FaceNormalVector(face, pu, pv));
            }
            // Faces are equal geometrically, not as the same OCCT object: compare a grid of positions and normals
            bool FacesEqual(Face f1, Face f2, int gridSize = 4)
            {
                if (!f1.BoxWithWarnings(optimal: false).IntersectsNear(f2.BoxWithWarnings(optimal: false), tolerance))
                    return false;
                for (int i = 0; i < gridSize; i++)
                    for (int j = 0; j < gridSize; j++)
                    {
                        double u = i / (double)(gridSize - 1), v = j / (double)(gridSize - 1);
                        var (p1, n1) = PointNormal(f1, u, v);
                        var (p2, n2) = PointNormal(f2, u, v);
                        if ((p1 - p2).Magnitude > tolerance || Math.Abs(n1.Dot(n2)) < 0.99)
                            return false;
                    }
                return true;
            }
            bool IsDuplicate(Shape shape, IEnumerable<Shape> existing) => TopoUtil.Typed(shape) switch
            {
                Vertex v => existing.OfKind<Vertex>().Any(o => v.Point.IsNear(o.Point)),
                Edge e => existing.OfKind<Edge>().Any(o => e.IsGeometricallyEqual(o, tolerance)),
                Face f => existing.OfKind<Face>().Any(o => FacesEqual(f, o)),
                _ => false,
            };

            var results = new List<Shape>();
            switch (TopoUtil.Typed(other))
            {
                case Solid or Face or Shell:
                {
                    // For two solids, leave out what bounds their common volume
                    var intersectFaces = new List<Face>();
                    if (other.TryAs<Solid>(out _))
                    {
                        foundSolids ??= [.. ShapeExtensions.IntersectOne(self.AsShape(), other, tolerance, includeTouched: false) ?? []];
                        intersectFaces = foundSolids.SelectMany(s => s.Faces()).ToList();
                    }
                    var selfFaces = self.Faces().Select(f => (Face: f, Box: f.BoxWithWarnings(optimal: false))).ToList();
                    var otherFaces = other.Faces().Select(f => (Face: f, Box: f.BoxWithWarnings(optimal: false))).ToList();
                    var raw = new List<Shape>();
                    foreach (var (sf, sfBox) in selfFaces)
                        foreach (var (of, ofBox) in otherFaces)
                        {
                            if (!sfBox.IntersectsNear(ofBox, tolerance))
                                continue;
                            // Touches first (cheap): tangent vertices
                            foreach (var r in sf.Touch(of, tolerance))
                                if (!IsDuplicate(r, raw) && !(r.TryAs(out Vertex rv) && VertexOnFaces(rv, intersectFaces)))
                                    raw.Add(r);
                            // Then the intersection (expensive): shared faces and edges
                            foreach (var r in sf.Intersect([of], tolerance))
                                if (!IsDuplicate(r, raw) && !OnFaces(r, intersectFaces))
                                    raw.Add(r);
                        }
                    // Keep only what no higher-dimensional result contains
                    var allFaces = raw.OfKind<Face>().ToList();
                    var allEdges = raw.OfKind<Edge>().ToList();
                    results.AddRange(raw.Where(r => TopoUtil.Typed(r) switch
                    {
                        Face => true,
                        Edge e => !EdgeOnFaces(e, allFaces),
                        Vertex v => !VertexOnFaces(v, allFaces) && !VertexOnEdges(v, allEdges),
                        _ => false,
                    }));
                    break;
                }
                case Edge or Wire:
                {
                    var selfFaces = self.Faces().Select(f => (Face: f, Box: f.BoxWithWarnings(optimal: false))).ToList();
                    var otherBox = other.BoxWithWarnings(optimal: false);
                    // The edge's ends on the boundary
                    foreach (var ov in other.Vertices())
                        if (selfFaces.Any(sf => VertexOnFace(ov, sf.Face)))
                            results.Add(ov);
                    // And where it is tangent to the surface
                    foreach (var (sf, sfBox) in selfFaces)
                    {
                        if (!sfBox.IntersectsNear(otherBox, tolerance))
                            continue;
                        var distance = MeasureOperations.Distance(sf, other);
                        if (!distance.TryKeep(out var extrema) || extrema.Value > tolerance)
                            continue;
                        foreach (var solution in extrema.Solutions)
                        {
                            var p1 = solution.PointOnA;
                            var p2 = solution.PointOnB;
                            if (p1.DistanceTo(p2) > tolerance)
                                continue;
                            var vertex = Vertex.VertexAt(new Point3D(p1.X, p1.Y, p1.Z));
                            if (!IsDuplicate(vertex, results))
                                results.Add(vertex);
                        }
                    }
                    break;
                }
                case Vertex vertex:
                    if (self.Faces().Any(sf => VertexOnFace(vertex, sf)))
                        results.Add(vertex);
                    break;
                default:
                    // A compound iterates; others have no touches
                    results.AddRange(other.Touch(self, tolerance));
                    break;
            }
            return new ShapeList<Shape>(results.Distinct(ShapeComparer.Same));
        }
    }

    internal static Solid MakeSolid(Shell shell)
    {
        return Failures.Get(shell.MakeSolid(), () => "solid from shell").Shape;
    }

    internal static Solid ExtrudeLinearWithRotationCore(Wire section, Point3D center, Vector3D normal, double angle, IEnumerable<Wire>? innerWires)
    {
        static Shape ExtrudeAuxSpine(Wire wire, Wire spine, Wire auxSpine)
        {
            // BRepOffsetAPI_MakePipeShell with an auxiliary spine, closed into a solid
            var options = new SweepOptions { Frame = SweepFrame.Auxiliary, AuxiliaryPath = auxSpine, MakeSolid = true };
            return Failures.Get(Sweeps.Sweep(wire, spine, options), () => "sweep").Shape;
        }
        // A straight spine and an auxiliary helical one that turns the section
        var straightSpine = OneD.EdgesToWires(((IEnumerable<Edge>)[ShapeBuilders.LineEdge(center, center + normal)]).Select(e => (IShape1D)e).SelectMany(w => w.Edges()), 1e-9)[0];
        var pitch = 360.0 / angle * normal.Magnitude;
        var auxSpine = WireExtensions.MakeWireOrEmpty([ShapeBuilders.HelixEdge(pitch, normal.Magnitude, 1, center, normal)]);
        var outer = ExtrudeAuxSpine(section, straightSpine, auxSpine);
        var inner = (innerWires ?? []).Select(w => ExtrudeAuxSpine(w, straightSpine, auxSpine)).ToList();
        // With no holes there is nothing to cut: the kernel would warn of the empty compound cut by (decision 3033)
        var difference = inner.Count == 0 ? outer : Failures.Get(TopoUtil.Boolean(BooleanKind.Cut, [outer], [TopoUtil.MakeCompound(inner)]), () => "cut").Shape;
        // The result may be wrapped in a compound
        return difference.IsCompound()
            ? ((Solid)TopoUtil.UnwrapCompound((Compound)difference))
            : ((Solid)difference);
    }

    /// <summary>
    /// <see cref="ExtrudeTaperCore"/> of the face at <paramref name="index"/> among those an <c>Extrude</c> was given, its
    /// taper diagnostics carrying that index as their value <c>face</c> (decision 2933).
    /// </summary>
    internal static Solid ExtrudeTaperOf(Face profile, Vector3D direction, double taper, double deviationLimit, int index, TaperOutline.Rounding? rounding = null,
                                         bool flipInner = true) =>
        Failures.Doing(() => "tapered extrude", () => ExtrudeTaperCore(profile, direction, taper, flipInner, deviationLimit, index, rounding: rounding));

    /// <summary>
    /// The corners a taper rounds, from <see cref="ModelExtrudeOptions.TaperCorners"/> and the vertices to round
    /// (<paramref name="at"/>, empty for every corner the taper opens out), checked against the faces extruded: null for
    /// sharp corners. Vertices given with sharp corners would round nothing, and one that isn't a vertex of any of
    /// <paramref name="faces"/> would round nothing either, so each is refused.
    /// </summary>
    internal static TaperOutline.Rounding? TaperRounding(TaperCorners corners, IReadOnlyList<Vertex> at, IReadOnlyList<Face> faces)
    {
        if (!Enum.IsDefined(corners))
            throw new LayerArgumentOutOfRangeException(nameof(corners), corners, "Corners are sharp or rounded.");
        if (corners == TaperCorners.Sharp)
            return at.Count == 0 ? null : throw new LayerArgumentException("Vertices to round were given with sharp corners, which round none: ask for TaperCorners.Rounded.", nameof(at));
        var points = new List<Point3D>();
        foreach (var vertex in at)
        {
            var point = vertex.Point;
            if (!faces.Any(f => f.Vertices().Any(v => v.Point.DistanceTo(point) <= Constants.Tolerance)))
                throw new LayerArgumentException(string.Create(CultureInfo.InvariantCulture,
                    $"The vertex at ({point.X:G6}, {point.Y:G6}, {point.Z:G6}) to round isn't a vertex of the profile extruded."), nameof(at));
            points.Add(point);
        }
        return new TaperOutline.Rounding(points);
    }

    /// <summary>
    /// <see cref="ExtrudeTaperCore"/> built only exactly, for a shell's inner wall (decision 2940): drafted, or every wire's sides
    /// ruled, with no loft and nothing warned. Where its outline changes shape it throws <see cref="TaperHollow.PieceChanges"/>,
    /// saying what changed; where it can't be built exactly, <see cref="TaperHollow.NotExact"/>; its warnings, if any, are
    /// the caller's to collect.
    /// </summary>
    internal static Solid ExtrudeTaperExactly(Face profile, Vector3D direction, double taper, bool flipInner, TaperOutline.Rounding? rounding = null) =>
        Failures.Doing(() => "tapered extrude", () => ExtrudeTaperCore(profile, direction, taper, flipInner, ModelExtrudeOptions.DefaultMaxTaperDeviation,
                                                                        exactOnly: true, rounding: rounding));

    private static Solid ExtrudeTaperCore(Face profile, Vector3D direction, double taper, bool flipInner, double deviationLimit, int? index = null,
                                          bool exactOnly = false, bool shortOfChange = false, TaperOutline.Rounding? rounding = null)
    {
        var pull = direction.Normalized();
        // A side split in two (two edges on one line to the tolerance, or on one circle, meeting smoothly) would be drafted
        // as two faces, the shorter shrinking away on its own: it is made one first, so the draft, the check and the words
        // are the profile's (MitredOutline.Merged; each corner merged away lies within the tolerance of the new side)
        var local = Frame3D.Of(profile);
        var outer = local.ToLocalCoordinates(profile.OuterWire().ValueOrFailure());
        var holes = profile.InnerWires().Select(w => local.ToLocalCoordinates(w)).ToList();
        var merged = new[] { outer }.Concat(holes).Select(MitredOutline.Merged).ToList();
        if (merged.Any(m => m is not null))
        {
            var wires = merged.Select((m, i) => local.FromLocalCoordinates(m ?? (i == 0 ? outer : holes[i - 1]))).ToList();
            profile = FaceExtensions.MakeFromWires(wires[0], wires.Skip(1), null);
        }
        var profileWires = new List<Wire> { profile.OuterWire().ValueOrFailure() };
        profileWires.AddRange(profile.InnerWires());

        // The outline the sections follow: a taper past where it changes shape would be a solid crossing itself, so it
        // fails first, saying how far along (Swarf's request 32), as does one the kernel can't offset (31)
        var outline = new TaperOutline(profile, direction, taper, flipInner, index, rounding);
        if (outline.FirstShapeChange() is { } changes)
        {
            // The first change is the earlier of a wire's own and two wires meeting: each wire is checked alone, so where its
            // holes meet its outline is found from the taper built short of the wire's change (the K3f self-attack:
            // Liberation Sans's a, whose hole meets its outline 0.187 in, was refused as a side shrinking away 0.281 in, and
            // the thickness said to keep it didn't)
            // (a thousandth short: nearer, a side shrinking away is too short to build, and the change is found again within
            // its bound's resolution, which isn't a meeting)
            if (!exactOnly)
                throw changes.Failure;
            if (profileWires.Count > 1 && changes.Fraction > 1e-6 && !shortOfChange)
            {
                var shorter = changes.Fraction * (1 - 1e-3);
                try
                {
                    ExtrudeTaperCore(profile, shorter * direction, taper, flipInner, deviationLimit, index, exactOnly: true, shortOfChange: true, rounding: rounding);
                }
                catch (TaperHollow.PieceChanges earlier) when (earlier.Change.Failure.Error.Code == ModelingDiagnostics.TaperChangesShape && earlier.Meeting)
                {
                    throw new TaperHollow.PieceChanges(earlier.Change with { Fraction = earlier.Change.Fraction * shorter }) { Meeting = true };
                }
                catch (TaperHollow.PieceChanges)
                {
                }
                catch (Exception e) when (e is TaperHollow.NotExact || Failures.IsFailure(e))
                {
                    throw new TaperHollow.NotExact($"it couldn't be built short of where its outline changes shape to see where its wires meet ({e.Message})");
                }
            }
            throw new TaperHollow.PieceChanges(changes);
        }

        // The prism shares the profile's face, which the draft no longer edits (the kernel's unit 10H5): no copy is made

        // Extrude the profile; its sides are the faces generated from its edges
        var directionVec = direction;
        var prismBuilt = Failures.Get(profile.Extrude(directionVec), () => "extrude");
        var prism = prismBuilt.Shape;
        var sideFaces = new List<(Face Face, double Angle)>();
        for (int i = 0; i < profileWires.Count; i++)
        {
            var angle = i > 0 && !flipInner ? -taper : taper;
            foreach (var edge in profileWires[i].Edges())
            {
                // The faces an edge generates: its side (the history goes on to its copy in the top cap)
                foreach (var side in prismBuilt.History.Generated(edge))
                    if (side.IsFace())
                        sideFaces.Add(((Face)side, angle));
            }
        }
        bool alongNormal = Math.Abs(pull.Dot(profile.NormalAt())) > 1 - Constants.Tolerance;
        Solid? result = null;
        string? draftWrong = null;
        // Built only exactly, a profile with holes is ruled, each wire's solid its own, so where its wires meet is found
        // (nor where a corner is rounded, which the draft would keep sharp: decision 2923)
        if (alongNormal && sideFaces.All(s => s.Face.GeometryKind is GeometryKind.Plane or GeometryKind.Cylinder or GeometryKind.Cone) && !(exactOnly && profileWires.Count > 1)
            && !outline.Rounded)
        {
            // Draft the sides about the plane of the profile, which keeps its size
            var center = profile.Center();
            var pullDir = pull.ToDirection();
            var neutral = new Plane3D(center, pullDir);
            // The draft can't build every taper a loft can: a failure falls back to the loft
            var drafted = prism.Draft(sideFaces.Select(s => (s.Face, Angle.FromDegrees(s.Angle))), pullDir, neutral);
            ShapeWithHistory<Shape>? draft = null;
            // Not if the draft's sides run into each other, as when a hole widens through a wall: that fails, as not valid
            if (drafted.TryGetValue(out var built) && built.Shape.IsSolid())
            {
                // Nor if it came out wrong: judged by its far end against the outline worked out by hand, which costs no
                // volume (TaperOutline.FarEndWrong)
                if (outline.FarEndWrong(built.Shape) is not { } wrong)
                {
                    draft = built;
                    result = (Solid)built.Shape;
                    // The draft kept, its warnings are the step's (decision 3033)
                    Failures.Keep(drafted);
                }
                else
                    draftWrong = $"The draft of its sides wasn't the taper ({wrong}), and a loft was tried instead. ";
            }
            if (result is { } madeBy)
            {
                // The draft rebuilds the profile's edges and vertices, on its sides' new surfaces, and names them nowhere: each
                // is where the profile's face, rebuilt, meets the side its edge made (decision 2763)
                var rebuilt = ProfileRebuilt(profile, prism, prismBuilt.History, draft!.History, madeBy);
                var record = ModelHistory.FromAlgorithm(s => prismBuilt.History.Modified(s), s => prismBuilt.History.Generated(s), [(Shape)profile], prism)
                    .Merge(ModelHistory.FromAlgorithm(s => rebuilt.TryGetValue(s, out var image) ? [.. draft!.History.Modified(s), image] : draft!.History.Modified(s),
                                                      s => draft!.History.Generated(s), [prism], result.Value));
                result = madeBy.MadeBy(DraftDerived(record, profile, prismBuilt.History, draft.History, madeBy));
            }
        }
        if (result is null)
        {
            // Each wire's sides ruled exactly, each edge's to its own offset at the far end (decision 2927), the holes'
            // solids then cut from the outer one's. A wire whose sides can't be ruled is lofted to its offset instead, and
            // the words say why. Each solid is measured on its sides against the taper's (decision 2934): its volume can't
            // decide, as a loft's errors either side of the true surface cancel in it
            var lofts = new List<Solid>();
            var figures = new List<(double Made, double Expected, double Tolerance)>();
            var ruled = new List<TaperOutline.RuledPieces?>();
            var unruled = new Dictionary<int, string>();
            (int Wire, string Why, bool Wrong, TaperOutline.Deviation? Measured, bool LargerLimit)? unconfirmed = null;
            (int Wire, TaperOutline.Deviation Measured, double VolumeError)? furthest = null;
            var freeForm = !sideFaces.All(f => f.Face.GeometryKind is GeometryKind.Plane or GeometryKind.Cylinder or GeometryKind.Cone);
            ModelingException? unmade = null;
            for (int i = 0; i < profileWires.Count && unmade is null; i++)
            {
                try
                {
                    Solid loft;
                    bool folds = false;
                    try
                    {
                        var pieces = outline.Ruled(i);
                        ruled.Add(pieces);
                        loft = pieces.Solid;
                    }
                    catch (TaperOutline.RuledFailure why)
                    {
                        // Built only exactly, a wire that would be lofted is refused (a shell's inner wall: decision 2940)
                        if (exactOnly)
                            throw new TaperHollow.NotExact($"its sides couldn't be ruled exactly, as {why.Message}");
                        // A rounded wire isn't lofted: the loft's far end is the kernel's offset, with sharp corners (decision 2923)
                        if (outline.RoundedWire(i))
                            throw outline.Unroundable(i, why.Message);
                        // The loft, only as the fallback: why the sides weren't ruled is said wherever its figures are
                        ruled.Add(null);
                        unruled[i] = why.Message;
                        try
                        {
                            loft = Failures.Doing(() => "loft", () => (Solid)TopoUtil.MakeLoft(((IEnumerable<Wire>)[profileWires[i], outline.FarWire(i)]).Select(shape => shape.AsShape()), true, false));
                        }
                        // A loft that folds back on itself is refused below as the taper's, with its figures and the whole
                        // solid carried, as one too far from the taper is (decision 2865): it's the taper that came out wrong
                        catch (ModelingException e) when (e.Error.Code == ConstructionDiagnostics.LoftFolds && e.TryGetInvalid(out var folded) && folded.TryAs(out Solid foldedSolid))
                        {
                            loft = foldedSolid;
                            folds = true;
                        }
                        // The loft failing otherwise: its own failure follows, after why the sides weren't ruled, so the
                        // words never give only "the loft failed" for a taper that wasn't meant to be lofted
                        catch (ModelingException loftFailed) when (unconfirmed is null)
                        {
                            var how = SolidExtensions.TaperHow(outline, i, false, why.Message, freeForm, alongNormal);
                            var first = loftFailed.Error;
                            var said = Diagnostic.Error(first.Code, $"The tapered extrusion of {TaperOutline.Number(taper)}° over "
                                                                    + $"{TaperOutline.Number(outline.Length)} can't be built: {char.ToUpperInvariant(how[0])}{how[1..]}, and "
                                                                    + $"the loft failed: {first.Message}").WithShapes([(Shape)profile]);
                            throw Failures.Failed([said, .. loftFailed.Diagnostics.Where(d => !ReferenceEquals(d, first))], loftFailed);
                        }
                    }
                    var (expected, tolerance) = outline.Expected(i);
                    var made = loft.Volume;
                    lofts.Add(loft);
                    figures.Add((made, expected, tolerance));
                    // (a solid after one that can't be confirmed is made only so the whole solid can be carried)
                    if (unconfirmed is not null)
                        continue;
                    // (a rounded wire of lines and arcs, its sides planes and cones in closed form, by its far end, as a draft is:
                    // decision 2926)
                    var (measured, why2) = ruled[i] is { } pieces2 && outline.RoundedFarEnd(i, pieces2) is { } exactly
                        ? (exactly, "")
                        : outline.Measure(i, loft, trimmed: ruled[i] is not null);
                    var volumeError = (made - expected) / Math.Abs(expected);
                    var noun = ruled[i] is null ? "loft" : "ruled solid";
                    if (folds)
                        unconfirmed = (i, "folds back on itself, so it crosses itself and holds the wrong volume, which no limit would accept"
                                          + (measured is not { } strays ? ""
                                             : $"; it strays from the taper's sides by up to {outline.Distance(strays)}"
                                               + (strays.Largest > deviationLimit
                                                   ? $", further than the limit of {TaperOutline.Millimetres(deviationLimit)} (ModelExtrudeOptions.MaxTaperDeviation): Kerf can't loft this outline nearer the taper than that"
                                                   : "")), true, measured, false);
                    else if (measured is not { } deviation)
                        unconfirmed = (i, $"couldn't be measured against the taper: {why2}", false, null, false);
                    // Further than the limit, it is refused: Kerf can't build this outline nearer the taper than that, and
                    // the limit is the caller's (decision 2934)
                    else if (deviation.Largest > deviationLimit)
                        // A larger limit accepts it only where its volume is within the bound too; otherwise the volume's
                        // rule refuses it at any limit, and the words say so rather than offer a limit that can't help
                        unconfirmed = (i, $"strays from the taper's sides by up to {outline.Distance(deviation)}, further than the limit of "
                                          + $"{TaperOutline.Millimetres(deviationLimit)} (ModelExtrudeOptions.MaxTaperDeviation): Kerf can't {(ruled[i] is null ? "loft" : "build")} this outline "
                                          + $"nearer the taper than that. That {noun} holds {TaperOutline.Percent(volumeError)} its taper's volume"
                                          + (Math.Abs(volumeError) > MostVolumeError
                                              ? $", past the {TaperOutline.Percent(MostVolumeError, signed: false)} Kerf accepts, so no limit would accept it"
                                              : ""), true, deviation, Math.Abs(volumeError) <= MostVolumeError);
                    // A volume this far out is refused whatever its sides measure, a second guard (the half disc of radius
                    // 10 widening 60° over 5.5 was lofted 1% short)
                    else if (Math.Abs(volumeError) > MostVolumeError)
                        unconfirmed = (i, $"holds a volume {TaperOutline.Percent(volumeError)} its taper's, past the {TaperOutline.Percent(MostVolumeError, signed: false)} "
                                          + $"Kerf accepts (its sides stray from the taper's by up to {outline.Distance(deviation)})", true, deviation, false);
                    // The volume, a third guard: a solid whose sides lie on average d from the taper's holds within d times
                    // their area of its volume (twice that, for the sampling), so a volume further off means the sides
                    // were measured wrongly, and it is refused rather than taken on their word. The volume and the areas
                    // the taper's is worked out from are each measured to a relative 1e-6 (TopoUtil.Measured), which on a
                    // large part is more than the sides' allowance: the bumped circle of radius 50 of the review
                    else if (Math.Abs(made - expected) > tolerance + 2 * deviation.Mean * outline.SideArea(i)
                                                         + 2 * TopoUtil.Measured.Tolerance * Math.Abs(expected))
                        unconfirmed = (i, "holds a volume further from the taper's than its sides, as measured, allow, so they can't have been "
                                          + "measured truly", true, deviation, false);
                    else if (furthest is not { } far || deviation.Largest > far.Measured.Largest)
                        furthest = (i, deviation, volumeError);
                }
                // A solid that can't be made after one that can't be confirmed leaves that one to be carried alone, said so
                catch (ModelingException e) when (unconfirmed is not null)
                {
                    unmade = e;
                }
            }
            // Why each wire was built as it was, said truly in the words: ruled, or lofted and why it couldn't be ruled
            string How(int wire) => SolidExtensions.TaperHow(outline, wire, ruled[wire] is not null, unruled.GetValueOrDefault(wire), freeForm, alongNormal);
            if (unconfirmed is { } u)
                throw SolidExtensions.TaperLoftUnconfirmed(outline, profileWires, lofts, figures, u, unmade, draftWrong, How(u.Wire),
                                                           ruled[u.Wire] is not null, freeForm && ruled[u.Wire] is null);
            // Each ruled wire's record, where every wire was ruled: what each of the profile's edges and vertices became or
            // made, and the profile the caps (decision 2930); a loft names none of it, so then the taper keeps none
            if (HistoryLog.Current is not null && ruled.All(r => r is not null))
                for (int i = 0; i < lofts.Count; i++)
                    if (outline.RuledRecord(i, ruled[i]!, profileWires[i], profile) is { } record)
                        lofts[i] = lofts[i].MadeBy(record);
            result = lofts.Count > 1 ? ((Solid)lofts[0].Cut(lofts.Skip(1))).AfterSteps([.. lofts.Select(l => (Shape)l)]) : lofts[0];
            // A hole that meets the outer outline or another hole changes the outline's shape: each wire is right alone, but
            // cut from the outer one they no longer take away their own volumes, and the solid isn't the taper of the profile
            // (decision 2937, amended: a plate whose hole widens through its wall was built so, silently)
            if (lofts.Count > 1 && TaperHollow.WiresMeet(outline, lofts, figures.Select(f => f.Expected).ToList(), result.Value, direction) is { } meeting)
            {
                // Built for a shell's wall it is refused; asked for, it is built as the wires' tapers cut, which is what
                // the profile's wires tapered each alone make, and warned (decision 2937, amended)
                if (exactOnly)
                    throw new TaperHollow.PieceChanges(meeting) { Meeting = true };
                WarningLog.Raise(outline.MeetingWarning(meeting));
            }
            // Beyond the tolerance, within the limit, it is built and said to be approximate, with how far it strays: how
            // much a maker accepts within the limit is theirs to decide (decision 2934). Built only exactly, it isn't built
            if (exactOnly && furthest is { } off && off.Measured.Largest > Constants.Tolerance)
                throw new TaperHollow.NotExact($"its sides stray from the taper's by {outline.Distance(off.Measured)}");
            if (furthest is { } f && f.Measured.Largest > Constants.Tolerance)
                WarningLog.Raise(outline.Approximate(result.Value, f.Wire, f.Measured, f.VolumeError, deviationLimit, How(f.Wire), ruled[f.Wire] is not null));
        }
        // The outline's offsets it was checked against, where one was only near its distance: said once
        if (exactOnly && outline.ApproximateOffset is { } inexact)
            throw new TaperHollow.NotExact($"it was checked against an offset of its outline that isn't exact ({inexact.Message})");
        if (outline.ApproximateOffset is { } approximate)
            WarningLog.Raise(approximate with { Message = $"The taper was checked against an offset of its outline that isn't exact. {approximate.Message}" });
        return result.Value;
    }

    // The most a lofted taper's volume may differ from its taper's, relatively, and still be built (decision 2934: the
    // half disc of the review, 1% short, its sides about 0.4 mm off)
    private const double MostVolumeError = 1e-3;

    /// <summary>
    /// How wire <paramref name="wire"/> of a tapered profile was built, in words that start a sentence's clause: its sides
    /// ruled exactly (decision 2927), or lofted to its outline offset at the far end, saying why they couldn't be ruled
    /// (<paramref name="why"/>) and, for a profile of lines and arcs, why the draft wasn't used.
    /// </summary>
    internal static string TaperHow(TaperOutline outline, int wire, bool ruled, string? why, bool freeForm, bool alongNormal)
    {
        var whose = outline.Count == 1 ? "its" : wire == 0 ? "its outer outline's" : outline.Count == 2 ? "its hole's" : $"hole {wire}'s";
        if (ruled)
            return $"Kerf ruled {whose} sides exactly, each edge's to its own offset at the far end, a free-form edge's offset approximated within "
                   + $"{TaperOutline.Millimetres(1e-7)}";
        var because = freeForm ? "" : alongNormal ? "the draft of its sides failed, and " : "Kerf drafts only along a profile's normal, and ";
        return $"{because}{whose} sides couldn't be ruled exactly, as {why}, so Kerf lofted {(freeForm ? "them" : "its lines and arcs")} to "
               + "their outline offset at the far end";
    }

    /// <summary>
    /// The failure of a tapered extrusion whose solid for wire <c>unconfirmed.Wire</c> (its sides ruled, or lofted) couldn't
    /// be confirmed as the taper (<see cref="ModelingDiagnostics.TaperInexact"/>): its sides couldn't be measured, or are
    /// further off than the limit, or its volume is further off than they allow. It carries the whole solid attempted, the
    /// outer wire's cut by the holes', with the profile's figures where they're the whole solid's. Where they aren't (a
    /// hole reaching through the outer wall, which the cut clips) the figures are the wire's own, and where the whole can't
    /// be made (a later wire's or the cut failed) the wire's solid is carried alone; either way the error's <c>wire</c>
    /// value says whose the figures are, and the message names it (decision 2935): a hole's must never read as the
    /// profile's solid. <paramref name="how"/> says how that wire was built; <paramref name="drawnAsLines"/> offers
    /// drawing its free-form sides as lines and arcs, which the draft builds exactly.
    /// </summary>
    private static ModelingException TaperLoftUnconfirmed(TaperOutline outline, List<Wire> wires, List<Solid> lofts,
                                                          List<(double Made, double Expected, double Tolerance)> figures,
                                                          (int Wire, string Why, bool Wrong, TaperOutline.Deviation? Measured, bool LargerLimit) unconfirmed, ModelingException? unmade, string? draftWrong,
                                                          string how, bool ruled, bool drawnAsLines)
    {
        var i = unconfirmed.Wire;
        var (made, expected, _) = figures[i];
        var verdict = unconfirmed.Wrong ? "came out wrong" : "couldn't be confirmed";
        var noun = ruled ? "ruled solid" : "loft";
        // Advice that holds for the case: a straight extrusion is exact whatever the outline; free-form sides drawn as lines
        // and arcs may be drafted exactly instead; a larger limit accepts a solid refused by it
        var advice = (drawnAsLines ? "Drawn as lines and arcs its sides may be drafted exactly instead; " : "")
                     + (unconfirmed.LargerLimit ? $"a larger limit accepts the {noun} as it is; " : "")
                     + "a straight extrusion is exact.";
        advice = char.ToUpperInvariant(advice[0]) + advice[1..];
        var because = char.ToUpperInvariant(how[0]) + how[1..];
        if (wires.Count == 1)
            return outline.Inexact(lofts[0], unconfirmed.Measured, verdict, "its solid", made, expected, null,
                                   $"{draftWrong}{because}, and the {noun} {unconfirmed.Why}. {advice}");
        var which = i == 0 ? "its outer outline" : wires.Count == 2 ? "its hole" : $"hole {i} of its {wires.Count - 1}";
        var piece = $"The {noun} of {which} holds {TaperOutline.Figure(made, expected)}, where its sides carried along the taper hold "
                    + $"{TaperOutline.Figure(expected, made)}";
        var said = $"{draftWrong}{because}, and the {noun} of {which} {unconfirmed.Why}";
        Solid? whole = null;
        if (unmade is null)
        {
            try
            {
                whole = (Solid)lofts[0].Cut(lofts.Skip(1));
            }
            catch (ModelingException e)
            {
                unmade = e;
            }
        }
        if (whole is { } solid)
        {
            // The profile's figures, the outer wire's taper less its holes', where the solid is the outer one less the
            // holes' whole: a hole the cut clips (reaching through the wall) leaves the solid holding more, and then only
            // the wire's own figures are true
            var volume = solid.Volume;
            var pieces = figures[0].Made - figures.Skip(1).Sum(f => f.Made);
            if (Math.Abs(volume - pieces) <= figures.Sum(f => f.Tolerance))
                return outline.Inexact(solid, unconfirmed.Measured, verdict, "its solid", volume, figures[0].Expected - figures.Skip(1).Sum(f => f.Expected), null,
                                       $"{said}. {piece}. {advice}");
            return outline.Inexact(solid, unconfirmed.Measured, verdict, $"the {noun} of {which} (the solid carried is the whole profile's, which a hole reaching through its wall leaves no figure for)",
                                   made, expected, i, $"{said}. {advice}");
        }
        // The reason the whole couldn't be made follows, with its own code
        return outline.Inexact(lofts[i], unconfirmed.Measured, verdict, $"the {noun} of {which}, carried alone as the whole solid couldn't be made,", made, expected, i,
                               $"{said}. {advice}", unmade?.Diagnostics ?? []);
    }

    /// <summary>
    /// Where a tapered extrusion's draft put the profile's edges and vertices, keyed by the prism's (the profile's own, or the
    /// copies the prism made where it had to write into them, which its record names): an edge is the one edge the profile's
    /// face, as the draft rebuilt it, shares with the drafted side the edge made; a vertex the one vertex the images of its
    /// edges share. One that isn't exactly one shape is left out, and the record, unnamed for it, is dropped by its check.
    /// </summary>
    /// <summary>
    /// <paramref name="record"/>, a drafted taper's, with what each of the profile's edges and vertices made named too
    /// (decision 2759): the draft generates each side afresh from the prism's and rebuilds every edge and vertex on the new
    /// surfaces, so the record names neither the sides, the far edges, the edges along the taper nor the far corners as
    /// coming from the profile. Each is found where the faces the record does name meet: an edge's side is the drafted
    /// form of the prism's side it generated; its far edge, the one edge that side shares with the far cap; a vertex's edge
    /// along the taper, the one edge at its near corner that isn't on the near cap; its far corner, that edge's other end.
    /// Where any of these isn't exactly one, it is left unnamed, and so unrecorded (loud), never guessed.
    /// </summary>
    private static ModelHistory DraftDerived(ModelHistory record, Face profile, ShapeHistory prismHistory, ShapeHistory draft, Solid result)
    {
        var present = new HashSet<Shape>(ModelHistory.TrackedSubshapes([result]), ShapeComparer.Same);
        var nearCaps = record.Modified(profile).Where(present.Contains).Concat(present.Contains(profile) ? [(Shape)profile] : []).ToList();
        var farCaps = record.Generated(profile).Where(f => f.IsFace() && present.Contains(f) && !nearCaps.Any(n => n.IsSame(f))).Distinct(ShapeComparer.Same).ToList();
        if (nearCaps.Count != 1 || farCaps.Count != 1)
            return record;
        // Only what the record doesn't name already: a kernel history can't have a shape both modified and generated from one
        var added = new List<(Shape, Shape)>();
        ModelHistory Named(ModelHistory into, Shape from, Shape made)
        {
            if (!into.Modified(from).Concat(into.Generated(from)).Any(m => m.IsSame(made)))
                added.Add((from, made));
            return into;
        }
        var nearEdges = new HashSet<Shape>(nearCaps[0].Edges().Select(e => (Shape)e), ShapeComparer.Same);
        var farEdges = new HashSet<Shape>(farCaps[0].Edges().Select(e => (Shape)e), ShapeComparer.Same);
        var farVertices = new HashSet<Shape>(farCaps[0].Vertices().Select(v => (Shape)v), ShapeComparer.Same);
        foreach (var edge in profile.Edges())
        {
            var sides = prismHistory.Generated(edge).Where(s => s.IsFace()).SelectMany(s => draft.Generated(s).Concat(draft.Modified(s)))
                                    .Where(present.Contains).Distinct(ShapeComparer.Same).ToList();
            if (sides.Count != 1)
                continue;
            record = Named(record, edge, sides[0]);
            var far = sides[0].Edges().Where(e => farEdges.Contains(e) && !nearEdges.Contains(e)).Select(e => (Shape)e).Distinct(ShapeComparer.Same).ToList();
            if (far.Count == 1)
                record = Named(record, edge, far[0]);
        }
        var resultEdges = result.Edges();
        foreach (var vertex in profile.Vertices())
        {
            var near = record.Modified(vertex).Where(present.Contains).Concat(present.Contains(vertex) ? [(Shape)vertex] : []).Distinct(ShapeComparer.Same).ToList();
            if (near.Count != 1)
                continue;
            var along = resultEdges.Where(e => !nearEdges.Contains(e) && !e.IsDegenerate && e.Vertices().Any(v => v.IsSame(near[0])))
                                   .Select(e => (Shape)e).Distinct(ShapeComparer.Same).ToList();
            if (along.Count != 1)
                continue;
            record = Named(record, vertex, along[0]);
            var farCorner = along[0].Vertices().Where(v => !v.IsSame(near[0]) && farVertices.Contains(v)).Select(v => (Shape)v).ToList();
            if (farCorner.Count == 1)
                record = Named(record, vertex, farCorner[0]);
        }
        return record.AddingGenerated(added);
    }

    private static Dictionary<Shape, Shape> ProfileRebuilt(Face profile, Shape prism, ShapeHistory prismHistory, ShapeHistory draft, Solid result)
    {
        var images = new Dictionary<Shape, Shape>(ShapeComparer.Same);
        var inPrism = new HashSet<Shape>(ModelHistory.TrackedSubshapes([prism]), ShapeComparer.Same);
        // The prism's own form of a sub-shape of the profile, or null where that isn't one shape
        Shape? InPrism(Shape sub)
        {
            if (inPrism.Contains(sub))
                return sub;
            var copies = prismHistory.Modified(sub).Where(inPrism.Contains).ToList();
            return copies.Count == 1 ? copies[0] : null;
        }
        var present = new HashSet<Shape>(result.Faces().Select(f => (Shape)f), ShapeComparer.Same);
        if (InPrism(profile) is not { } prismProfile)
            return images;
        var bottoms = draft.Modified(prismProfile).Where(present.Contains).ToList();
        if (bottoms.Count != 1)
            return images;
        var bottomEdges = bottoms[0].Edges();
        var edgeImages = new Dictionary<Shape, Shape>(ShapeComparer.Same);
        foreach (var edge in profile.Edges())
        {
            if (InPrism(edge) is not { } prismEdge)
                continue;
            if (bottomEdges.Any(e => e.IsSame(prismEdge)))
            {
                edgeImages[edge] = prismEdge;
                continue;
            }
            var sides = prismHistory.Generated(edge).Where(s => s.IsFace()).SelectMany(s => draft.Generated(s).Concat(draft.Modified(s)))
                                    .Where(present.Contains).ToList();
            var shared = bottomEdges.Where(e => sides.Any(side => side.Edges().Any(se => se.IsSame(e)))).ToList();
            if (shared.Count == 1)
                images[prismEdge] = edgeImages[edge] = shared[0];
        }
        foreach (var vertex in profile.Vertices())
        {
            var meeting = profile.Edges().Where(e => e.Vertices().Any(v => v.IsSame(vertex))).ToList();
            if (meeting.Count == 0 || !meeting.All(e => edgeImages.ContainsKey(e)) || InPrism(vertex) is not { } prismVertex)
                continue;
            var common = edgeImages[meeting[0]].Vertices().Where(v => meeting.All(e => edgeImages[e].Vertices().Any(w => w.IsSame(v)))).ToList();
            if (common.Count == 1 && !common[0].IsSame(prismVertex))
                images[prismVertex] = common[0];
        }
        return images;
    }

    // The profile extruded up to the target: each part of it to the first (or last) face it meets (decision 81213). endOffset: how far past
    // the surface reached to end, along the extrusion (negative short of it). extend: where the target covers only part of the profile, end on the
    // face reached carried on past its edges; where it covers all of it, that changes nothing. Several solids where the parts only meet along a line
    internal static Shape ExtrudeUntilCore(Face profile, Shape target, Vector3D direction, Until until, double endOffset = 0, bool extend = false)
    {
        if (until is Until.Previous or Until.First)
        {
            direction = -direction;
            until = until == Until.Previous ? Until.Next : Until.Last;
        }
        // The surface reached, as it was always found: the same solid, faces and record. It is the answer where that one surface stops all of
        // the profile with nothing in front of it, which mostly the boxes of the target's other faces say at once
        var maxDimension = TopologyUtils.FindMaxDimension([profile, target]);
        IShape2D? limit = null;
        Solid? reached = null;
        ModelingException? refused = null;
        var others = new List<Shape>();
        try
        {
            var extrusion = Failures.Doing(() => "extrude", () => (Solid)TopoUtil.Extrude(profile, direction * maxDimension));
            limit = SurfaceLimiting(extrusion, target, profile, until, others);
            reached = PieceStoppedAt(extrusion, limit.AsShape(), profile, out var parts);
            if (endOffset == 0 && Plainly(reached.Value, parts, extrusion.Volume))
                return reached.Value;
        }
        catch (ModelingException e)
        {
            refused = e;   // no one surface, though each part of the profile may be stopped
        }

        // An extrusion twice as long as the profile and target are far apart, to tell what runs past the target from what it stops
        var length = 2 * maxDimension + Math.Max(0, endOffset);
        var body = Failures.Doing(() => "extrude", () => (Solid)TopoUtil.Extrude(profile, direction * length));
        var end = (Face)((Shape)profile).Moved(Placement.Translation(direction * length));
        var reach = 2 * length * direction.Magnitude;
        var flow = new Flow.Along(direction, reach);
        Cells.Stop? stop;
        try
        {
            stop = Cells.UpTo(body, target, profile, end, flow, new Flow.Along(-direction, reach), until == Until.Last);
        }
        catch (Flow.Untold e)
        {
            throw Failures.Expected(ModelingDiagnostics.ExtrudeFailed, $"Where the extrusion stops at the target can't be told: {e.Message}. Extrude up to one of its faces, or by an amount.", shapes: target);
        }
        if (stop is { Whole: false })
            return extend ? CarriedOn() : throw Partly(stop.Free, stop.Hidden);

        if (refused is not null && (stop is null || stop.Inside))
            return extend ? CarriedOn() : throw refused;
        if (stop is null)
        {
            // Partly inside the target and partly out: up to the surface nearest, as long as it stops all of it
            reached = PieceStoppedAt(body, limit!.AsShape(), profile, out _);
            if (Cells.On(reached.Value, end) > 0)
                return extend ? CarriedOn() : throw Partly([reached.Value]);
            return Offset(body, limit!.AsShape(), length, Covers);
        }
        var volume = stop.Kept.Sum(p => p.Volume);
        if (!stop.Hidden && reached is { } one && Math.Abs(one.Volume - volume) <= 1e-7 * volume)
            return endOffset == 0 ? one : Offset(body, limit!.AsShape(), length, Covers);
        if (endOffset != 0)
            throw Failures.Expected(ModelingDiagnostics.ExtrudeFailed, "The profile is stopped by faces of the target that don't join into one, so there is no one surface to end "
                                    + $"{N(endOffset)} from. Leave EndOffset out, or extrude up to one face.", shapes: target);
        return Cells.Joined(stop.Kept);

        static string N(double value) => value.ToString("G6", CultureInfo.InvariantCulture);

        // Whether what one surface stopped is plainly all the profile reaches: it holds the profile and not the far end, no other face of the target
        // comes into it (or for the last face, beyond it), and none of its own faces is the back of an obstacle
        bool Plainly(Solid piece, List<Solid> parts, double whole)
        {
            if (!profile.TryGetPlane(out _))
                return false;
            var tip = (Face)((Shape)profile).Moved(Placement.Translation(direction * maxDimension));
            if (Cells.On(piece, tip) > 0 || Math.Abs(Cells.On(piece, profile) - profile.Area) > 1e-9 * profile.Area)
                return false;
            var frame = Frame3D.Of(profile);
            BoundingBox Box(Shape shape, bool tight = true) => frame.ToLocalCoordinates(shape).BoxWithWarnings(optimal: tight);
            var within = 1e-6 + 1e-9 * piece.BoxWithWarnings(optimal: false).Diagonal;
            if (until == Until.Last)
            {
                if (limit!.AsShape().Faces().Any(f => !f.TryGetPlane(out _)))
                    return PlainlyBeyond();
                var (box, stops) = (Box(piece), Box(limit!.AsShape()));
                if (stops.Maximum.Z - stops.Minimum.Z > within)
                    return PlainlyBeyond();
                // Beyond a flat surface square to the way there are no backs
                return !Met(_ => box.Maximum.Z > within ? (new Point3D(box.Minimum.X, box.Minimum.Y, stops.Minimum.Z), new Point3D(box.Maximum.X, box.Maximum.Y, double.PositiveInfinity))
                    : (new Point3D(box.Minimum.X, box.Minimum.Y, double.NegativeInfinity), new Point3D(box.Maximum.X, box.Maximum.Y, stops.Maximum.Z)));
            }
            return !Met(tight => Box(piece, tight) is var b ? (b.Minimum, b.Maximum) : default) && !Hidden(new Flow.Along(direction, 1), piece, profile);

            // Whether another face of the target comes into a region, by their boxes: by loose ones first, as the tight box of a round face takes a while
            bool Met(Func<bool, (Point3D Low, Point3D High)> region)
            {
                bool By(bool tight)
                {
                    var (low, high) = region(tight);
                    return others.Select(o => Box(o, tight)).Any(o => o.Maximum.X > low.X + within && o.Minimum.X < high.X - within && o.Maximum.Y > low.Y + within && o.Minimum.Y < high.Y - within
                                                                      && o.Maximum.Z > low.Z + within && o.Minimum.Z < high.Z - within);
                }
                return others.Count > 0 && By(false) && By(true);
            }

            static bool Hidden(Flow way, Solid piece, Face start)
            {
                try
                {
                    return way.Obstructed(piece, start);
                }
                catch (Flow.Untold)
                {
                    return true;
                }
            }

            // A last face that isn't flat: it cuts the extrusion in two and no more, all of the far end goes back to it with no other face of the target on the
            // way, and what is left is the answer. A target closed about the extrusion (a ball as wide as the profile) leaves three pieces, and is taken the long way
            bool PlainlyBeyond()
            {
                if (parts.Count != 2 || Math.Abs(parts.Sum(p => p.Volume) - whole) > 1e-9 * whole)
                    return false;
                var beyond = parts.Find(p => Cells.On(p, tip) > 0);
                return !beyond.IsEmpty && Math.Abs(Cells.On(beyond, tip) - profile.Area) <= 1e-9 * profile.Area && Cells.On(beyond, profile) == 0
                    && !Met(tight => Box(beyond, tight) is var b ? (b.Minimum, b.Maximum) : default) && !Hidden(new Flow.Along(-direction, 1), beyond, tip);
            }
        }

        // On the face reached, carried on past its edges: only the side of a round one that the way meets
        Shape CarriedOn()
        {
            var long_ = 10 * length;
            var far = Failures.Doing(() => "extrude", () => (Solid)TopoUtil.Extrude(profile, direction * long_));
            try
            {
                var (face, sides) = ReachedFace(stop, target, profile, end, flow, until == Until.Last);
                for (int i = 0; ; i++)
                {
                    var side = Extended(face, profile, direction, maxDimension, flow, sides[i]);
                    // A face given alone that the profile passes by has two sides: the second ends it only where it meets nothing of the first
                    if (i + 1 < sides.Length && !Meets(side))
                        continue;
                    try
                    {
                        return Offset(far, side, long_, (piece, past) => { if (past) throw NotCarried(); });
                    }
                    catch (ModelingException e) when (e.Error.Code == ModelingDiagnostics.ExtentNotReached && endOffset == 0 && !face.TryGetPlane(out _) && Meets(side))
                    {
                        throw NotCarried();   // it goes only part of the way across
                    }
                }
            }
            catch (Flow.Untold e)
            {
                throw Failures.Expected(ModelingDiagnostics.ExtrudeFailed, $"Where the extrusion stops at the target's face carried on can't be told: {e.Message}.", shapes: target);
            }
        }

        bool Meets(Shape surface)
        {
            using var measuring = WarningLog.Trying();
            return TopoUtil.BoolOp([Failures.Doing(() => "extrude", () => TopoUtil.Extrude(profile, direction * (10 * length)))], [surface], BooleanKind.Common).Faces().Count > 0;
        }

        ModelingException NotCarried() => Failures.Expected(ModelingDiagnostics.ExtentNotReached, "The target covers only part of the profile, and its face carried on past its "
            + "edges doesn't cover the rest either. Extrude up to something that covers the whole profile, or by an amount.", shapes: target);

        ModelingException Partly(List<Solid> free, bool obstructed = false) => Failures.Expected(ModelingDiagnostics.ExtentNotReached,
            until == Until.Next && !obstructed && free.All(p => Cells.On(p, end) >= profile.Area * (1 - 1e-9))
                ? "The extrusion doesn't reach the target: it passes beside it or runs away from it."
                : "The target covers only part of the profile: the rest passes beside it, or through a hole in it, with nothing to end on. Set ExtendTarget in the options "
                  + "to end on the target's face carried on past its edges, or extrude up to something that covers the whole profile, or by an amount.", shapes: target);

        void Covers(Solid piece, bool far)
        {
            if (far)
                throw Partly([piece]);
        }

        // The extrusion up to a surface that stops all of it, moved along by the offset
        Solid Offset(Solid extrusion, Shape surface, double span, Action<Solid, bool> covers)
        {
            var tip = (Face)((Shape)profile).Moved(Placement.Translation(direction * span));
            var onto = PieceStoppedAt(extrusion, surface, profile, out _);
            covers(onto, Cells.On(onto, tip) > 0);
            if (endOffset == 0)
                return onto;
            // Short of the surface, no further than the profile. The box is about the surface that stops it, so the room found is never more than there is
            if (endOffset < 0 && profile.TryGetPlane(out _))
            {
                var frame = Frame3D.Of(profile);
                var along = direction.Normalized().Dot(frame.ZDirection.ToVector());
                var stops = onto.Faces().Where(f => Math.Abs(f.NormalAt().Dot(direction.Normalized())) > 1e-9 && !Cells.Lies(f, profile)).Select(f => (Shape)f).ToList();
                var box = frame.ToLocalCoordinates(TopoUtil.MakeCompound(stops)).BoxWithWarnings();
                var room = (along > 0 ? box.Minimum.Z : -box.Maximum.Z) / Math.Abs(along);
                if (-endOffset >= room)
                    throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.ExtentNotReached,
                        $"The extrusion can't end {N(-endOffset)} short of the target: the target is only {N(room)} from the profile "
                        + $"at its nearest. An EndOffset above {N(-room)} builds.").WithShapes([target]).WithValue(DiagnosticValue.Limit, -room)]);
            }
            // The surface moved along the extrusion still spans it, so what it stops is longer by the offset all over: its volume says so
            var moved = PieceStoppedAt(extrusion, surface.Moved(Placement.Translation(direction.Normalized() * endOffset)), profile, out _);
            covers(moved, Cells.On(moved, tip) > 0);
            var expected = onto.Volume + endOffset * extrusion.Volume / (span * direction.Magnitude);
            if (!(Math.Abs(moved.Volume - expected) <= 1e-6 * Math.Max(expected, onto.Volume)))
                throw Failures.Expected(ModelingDiagnostics.ExtrudeFailed, $"The extrusion ending {N(endOffset)} from the target came out wrong: it holds "
                                        + $"{N(moved.Volume)}, and should hold {N(expected)}.", shapes: target);
            return moved;
        }
    }

    // The surface of the target nearest the profile along the extrusion, or farthest: its faces the extrusion runs through, joined into one
    // shell for each surface passed
    private static IShape2D SurfaceLimiting(Solid extrusion, Shape target, Face profile, Until until, List<Shape> others)
    {
        // The target's faces the extrusion modified. Non-destructive, so the target's tolerances are left alone
        var intersectOp = Failures.Get(TopoUtil.Boolean(BooleanKind.Common, [target], [extrusion]), () => "intersect");
        if (!intersectOp.Shape.SubShapes<Face>().Any())
            throw Failures.Expected(ModelingDiagnostics.ExtentNotReached,
                                    "The extrusion doesn't reach the target: it passes beside it or runs away from it.", shapes: target);
        var history = intersectOp.History;
        var modifiedTargetFaces = new List<Shape>();
        foreach (var targetFace in target.SubShapes<Face>())
        {
            var parts = history.Modified(targetFace).Select(m => (Shape)(Face)m).ToList();
            modifiedTargetFaces.AddRange(parts);
            if (parts.Count == 0)
                others.Add(targetFace);   // whole within the extrusion, or beside it
        }

        // Sewn into one shell per surface passed through, sorted by distance from the profile
        var sewn = TopoUtil.SewFaces(modifiedTargetFaces);
        var surfaces = TopoUtil.TopLevelShapes(sewn).Select(s =>
            s.IsFace() ? (IShape2D)(Face)s
            : s.IsShell() ? (Shell)s
            : throw Failures.Expected(ModelingDiagnostics.ExtrudeFailed,
                                     $"Where the extrusion meets the target it made a {TopoUtil.TypeName(s)}, not faces it could stop at.", shapes: s)).ToList();
        var reached = SolidExtensions.SurfaceReached(surfaces, profile, until == Until.Next);
        others.AddRange(surfaces.Where(o => !ReferenceEquals(o, reached)).Select(o => o.AsShape()));
        return reached;
    }

    // The one face of the target an extrusion ends on where it meets it, to be carried on: any of several in one surface. And which sides of its surface
    // may stop it: those the way leaves a body bounded by the surface through (true) or enters it (false), in the order they are met
    private static (Face Face, bool[] Sides) ReachedFace(Cells.Stop? stop, Shape target, Face profile, Face end, Flow flow, bool last)
    {
        var only = target.Faces() is { Count: 1 } one ? one[0] : (Face?)null;
        if (stop is null && only is { } lone)
            return (lone, Both(lone));
        if (stop is null)
            throw Failures.Expected(ModelingDiagnostics.ExtentNotReached, "The profile lies partly inside the target, so which of its faces to carry on isn't told. Give the face itself as the target.", shapes: target);
        // What was reached ends on the target, but for the profile, the far end and its sides, which run along the way
        var met = new List<Face>();
        using var measuring = WarningLog.Trying();
        foreach (var piece in stop.Free)
            foreach (var face in piece.Faces())
                if (!Cells.Lies(face, profile) && !Cells.Lies(face, end)
                    && target.Faces().Any(t => t.DistanceTo(face) <= 1e-6 && SameSurface(t, face)) && !RunsAlong(face))
                    met.Add(face);
        if (met.Count == 0 && only is { } missed)
            return (missed, Both(missed));
        if (met.Count == 0)
            throw Failures.Expected(ModelingDiagnostics.ExtentNotReached, "The extrusion doesn't reach the target: it passes beside it or runs away from it. To end on one of its faces carried on, give the face itself as the target.", shapes: target);
        if (met.Find(f => !CarriesOn(f)) is { IsEmpty: false } other)
            return (other, [false]);   // to be refused by its kind
        if (met.Skip(1).Any(f => !SameSurface(met[0], f)))
            throw Failures.Expected(ModelingDiagnostics.ExtentNotReached, "The profile meets faces of the target that don't lie in one surface, so which to carry on isn't told. Give the one to end on as the target.", shapes: target);
        if (met[0].TryGetPlane(out _))
            return (met[0], [false]);
        // Every face met is met from the one side of its surface, or which side to carry on isn't told
        var through = met.Select(f => (Out: Outward(f), Way: flow.Through(f))).Where(f => f.Way.Enters || f.Way.Leaves).ToList();
        var leaving = through.Select(f => f.Out == f.Way.Leaves).Distinct().ToList();
        if (leaving.Count != 1 || through.Any(f => f.Way.Enters && f.Way.Leaves))
            throw Failures.Expected(ModelingDiagnostics.ExtentNotReached, "The profile meets both sides of one round surface of the target, so which to carry on isn't told. Give something that covers the whole profile.", shapes: target);
        return (met[0], [leaving[0]]);

        bool[] Both(Face face) => face.TryGetPlane(out _) ? [false] : [last, !last];

        // Whether a face is a side of the extrusion, which could only touch the target
        bool RunsAlong(Face face)
        {
            var way = (end.PositionAt(0.5, 0.5) - profile.PositionAt(0.5, 0.5)).Normalized();
            return new[] { 0.2, 0.5, 0.8 }.All(u => new[] { 0.2, 0.5, 0.8 }.All(v => Math.Abs(face.NormalAt(u, v).Dot(way)) < 1e-9));
        }
    }

    internal static bool SameSurface(Face a, Face b)
    {
        if (a.TryGetPlane(out var p))
            return b.TryGetPlane(out var q) && p.ZDirection.ToVector().Cross(q.ZDirection.ToVector()).Magnitude <= 1e-9 && Math.Abs((q.Origin - p.Origin).Dot(p.ZDirection.ToVector())) <= 1e-6;
        var (s, t) = (a.ToSurface().ValueOrFailure(), b.ToSurface().ValueOrFailure());
        bool OneAxis(Axis3D m, Axis3D n) => m.Direction.ToVector().Cross(n.Direction.ToVector()).Magnitude <= 1e-9 && (n.Origin - m.Origin).Cross(m.Direction.ToVector()).Magnitude <= 1e-6;
        if (s.TryGetCylinder(out var c))
            return t.TryGetCylinder(out var d) && Math.Abs(c.Radius - d.Radius) <= 1e-6 && OneAxis(c.Axis, d.Axis);
        if (s.TryGetSphere(out var e))
            return t.TryGetSphere(out var f) && Math.Abs(e.Radius - f.Radius) <= 1e-6 && e.CoordinateSystem.Origin.DistanceTo(f.CoordinateSystem.Origin) <= 1e-6;
        if (s.TryGetCone(out var g))
            return t.TryGetCone(out var h) && g.Apex.DistanceTo(h.Apex) <= 1e-6 && OneAxis(g.Axis, h.Axis) && Math.Abs(Math.Abs(g.SemiAngle.Radians) - Math.Abs(h.SemiAngle.Radians)) <= 1e-9;
        // Of any other surface: where points of the one lie on the other
        return new[] { 0.23, 0.5, 0.71 }.All(u => new[] { 0.31, 0.5, 0.83 }.All(v => b.PositionAt(u, v) is var p && (b.DistanceTo(p) > 1e-9 || a.DistanceTo(p) <= 1e-6)));
    }

    private static bool CarriesOn(Face face) =>
        face.TryGetPlane(out _) || face.ToSurface().ValueOrFailure() is var s && (s.TryGetCylinder(out _) || s.TryGetSphere(out _) || s.TryGetCone(out _));

    // Whether a face of a cylinder, cone or sphere faces away from its axis or center
    private static bool Outward(Face face)
    {
        var (p, normal) = (face.PositionAt(0.5, 0.5), face.NormalAt(0.5, 0.5));
        var surface = face.ToSurface().ValueOrFailure();
        var from = surface.TryGetSphere(out var sphere) ? sphere.CoordinateSystem.Origin
            : surface.TryGetCylinder(out var cylinder) ? Foot(cylinder.Axis) : surface.TryGetCone(out var cone) ? Foot(cone.Axis) : throw new LayerFaultException("Only a round face has an outside.");
        return normal.Dot(p - from) > 0;

        Point3D Foot(Axis3D axis) => axis.Origin + axis.Direction.ToVector() * (p - axis.Origin).Dot(axis.Direction.ToVector());
    }

    // A face carried on past its edges, as far as an extrusion of the profile could need: all of its plane, cylinder, cone (to its tip) or sphere, and of a round one
    // only the side the way leaves the round body through (leaving) or enters it: a way that ends in a groove would else end at the groove's missing half
    private static Shape Extended(Face face, Face profile, Vector3D direction, double size, Flow flow, bool leaving)
    {
        var far = 100 * (size + face.BoxWithWarnings().Diagonal);
        if (face.TryGetPlane(out var plane))
        {
            // About where the profile's middle meets it
            var (d, n, c) = (direction.Normalized(), plane.ZDirection.ToVector(), profile.Center());
            if (Math.Abs(d.Dot(n)) < 1e-9)
                throw Failures.Expected(ModelingDiagnostics.ExtentNotReached, "The target's face runs along the extrusion, so carried on it still ends nothing.", shapes: face);
            return ShapeBuilders.RectangleFace(far, far, Frame3D.At(c + d * ((plane.Origin - c).Dot(n) / d.Dot(n)), plane.XDirection, plane.ZDirection));
        }
        var surface = face.ToSurface().ValueOrFailure();
        Solid whole;
        if (surface.TryGetCylinder(out var cylinder))
            whole = ShapeBuilders.CylinderSolid(cylinder.Radius, 2 * far, Frame3D.At(cylinder.Axis.Origin - cylinder.Axis.Direction.ToVector() * far, zDirection: cylinder.Axis.Direction.ToVector()));
        else if (surface.TryGetSphere(out var sphere))
            whole = ShapeBuilders.SphereSolid(sphere.Radius, Frame3D.At(sphere.CoordinateSystem.Origin));
        else if (surface.TryGetCone(out var cone))
        {
            // The side of the tip the face is on
            var axis = cone.Axis.Direction.ToVector();
            var out_ = axis * Math.Sign((face.PositionAt(0.5, 0.5) - cone.Apex).Dot(axis));
            whole = ShapeBuilders.ConeSolid(0, far * Math.Tan(Math.Abs(cone.SemiAngle.Radians)), far, Frame3D.At(cone.Apex, zDirection: out_));
        }
        else
            throw Failures.Expected(ModelingDiagnostics.ExtentNotReached, $"The target's face is a {face.GeometryKind} surface, which isn't carried on past its edges: only planes, cylinders, cones and spheres are. "
                                    + "Extrude up to something that covers the whole profile.", shapes: face);
        var side = flow.Half(whole.Faces().First(f => !f.TryGetPlane(out _)), leaving);
        return side.Count > 0 ? side.Count == 1 ? side[0] : TopoUtil.MakeCompound([.. side.Select(f => (Shape)f)])
            : throw Failures.Expected(ModelingDiagnostics.ExtentNotReached, "The target's face runs along the extrusion, or away from it, so carried on it still ends nothing.", shapes: face);
    }

    // The piece of an extrusion that holds the profile once split by the surface that stops it
    private static Solid PieceStoppedAt(Solid extrusion, Shape limit, Face profile, out List<Solid> parts)
    {
        // 4: split the extrusion by that surface
        var pieces = extrusion.Split(limit, Keep.All);
        parts = [.. pieces.Select(p => (Solid)p)];
        if (pieces.Count < 2)
            throw Failures.Expected(ModelingDiagnostics.ExtentNotReached,
                                    "The surface the extrusion reaches doesn't cut it: the profile lies in it, or only touches it.", shapes: limit);

        // 5: the profile is the extrusion's own base face and survives the split, so return the piece that holds it, its
        // record the extrusion's then the split's
        foreach (var piece in pieces)
            if (piece.Faces().Any(f => f.IsSame(profile)))
                return ((Solid)piece).AfterSteps([extrusion]);
        // A kernel that never writes its inputs (Kerf) gives the extrusion a copy of a profile it has to add pcurves
        // to, so then the piece holding the profile is found by place: the face at the profile's centre, of its area
        var center = profile.Center();
        foreach (var piece in pieces)
            if (piece.Faces().Any(f => Math.Abs(f.Area - profile.Area) <= Constants.Tolerance * Math.Max(1, profile.Area)
                                       && (f.Center() - center).Magnitude <= Constants.Tolerance))
                return (Solid)piece;   // a copy of the profile no record names, so none answers for the profile
        throw Failures.Expected(ModelingDiagnostics.ExtrudeFailed, "The extrusion up to the target is empty: no piece of it holds the profile.", shapes: profile);
    }

    /// <summary>
    /// The surface nearest the profile, or the one farthest. An exact distance to a surface bounded by intersection curves
    /// is costly (300 ms in Bento's example), and usually the surfaces are clearly apart along the extrusion, so the exact
    /// distances are only taken if bounds can't settle it: a surface is at least as far as its box, and at most as far as
    /// its nearest vertex.
    /// </summary>
    private static IShape2D SurfaceReached(List<IShape2D> surfaces, Face profile, bool nearest)
    {
        if (surfaces.Count == 1)
            return surfaces[0];
        var profileBox = profile.BoxWithWarnings();
        var bounds = surfaces.Select(s => (Surface: s,
                                           Least: SolidExtensions.GapBetween(s.BoxWithWarnings(), profileBox),
                                           Most: s.Vertices().Select(v => v.DistanceTo(profile)).DefaultIfEmpty(double.PositiveInfinity).Min())).ToList();
        foreach (var candidate in bounds)
        {
            var clear = bounds.All(other => ReferenceEquals(other.Surface, candidate.Surface)
                                            || (nearest ? candidate.Most + Constants.Tolerance < other.Least
                                                        : other.Most + Constants.Tolerance < candidate.Least));
            if (clear)
                return candidate.Surface;
        }
        var sorted = surfaces.OrderBy(s => s.DistanceTo(profile)).ToList();
        return nearest ? sorted[0] : sorted[^1];
    }

    private static double GapBetween(in BoundingBox a, in BoundingBox b)
    {
        double x = Math.Max(0, Math.Max(a.Minimum.X - b.Maximum.X, b.Minimum.X - a.Maximum.X));
        double y = Math.Max(0, Math.Max(a.Minimum.Y - b.Maximum.Y, b.Minimum.Y - a.Maximum.Y));
        double z = Math.Max(0, Math.Max(a.Minimum.Z - b.Maximum.Z, b.Minimum.Z - a.Maximum.Z));
        return Math.Sqrt(x * x + y * y + z * z);
    }

    internal static Shape SweepCore(Wire outerWire, IReadOnlyList<Wire> innerWires, Wire path, SweepOptions options, Vector3D? up, Face? profile = null) =>
        Failures.Doing(() => "sweep", () => SolidExtensions.SweepShapes(outerWire, innerWires, path, options, up, profile));

    // A swept face's record (decision 2763): the kernel's names where each edge and vertex of its wire went, the copy at the start
    // modified from it and the one at the end generated; the face itself is the cap at the start, which those copies bound, and
    // generates the cap at the end. A cap that isn't one face holding them all is left unnamed, so the record is dropped later
    private static Shape SweptFrom(ShapeWithHistory<Shape> swept, Wire wire, Face? profile, bool outer)
    {
        if (HistoryLog.Current is null)
            return swept.Shape;
        var record = ModelHistory.FromHistory(swept.History, [wire]);
        if (profile is { } face)
        {
            if (outer)
            {
                var edges = wire.Edges().Select(e => (Shape)e).ToList();
                // The walls the edges swept out, which a one-edge profile's copy bounds too
                var walls = edges.SelectMany(e => record.Generated(e)).Where(g => g.IsFace()).ToList();
                if (CapOf(swept.Shape, edges.SelectMany(e => record.Modified(e)), walls) is { } start)
                    record = record.WithModified(face, start);
                if (CapOf(swept.Shape, edges.SelectMany(e => record.Generated(e)).Where(g => g.IsEdge()), walls) is { } end)
                    record = record.AddGenerated(face, end);
            }
            record = record.WithInputs([face], []);
        }
        return swept.Shape.MadeBy(record);

        // The one face of the sweep, not a wall, bounded by every one of the copies, or null
        static Shape? CapOf(Shape swept, IEnumerable<Shape> copies, List<Shape> walls)
        {
            var bounds = copies.ToList();
            if (bounds.Count == 0)
                return null;
            var caps = swept.Faces().Where(f => !walls.Any(w => w.IsSame(f)) && bounds.All(b => f.Edges().Any(e => e.IsSame(b)))).ToList();
            return caps.Count == 1 ? caps[0] : null;
        }
    }

    private static Shape SweepShapes(Wire outerWire, IReadOnlyList<Wire> innerWires, Wire pathWire, SweepOptions options, Vector3D? up, Face? profile)
    {
        var shapes = new List<Shape>();
        var raws = new List<ShapeWithHistory<Shape>>();
        var wires = innerWires.Prepend(outerWire).ToList();
        foreach (var wire in wires)
        {
            // Checked, a shell too: a sweep that folds over itself or crosses itself fails with the kernel's own code
            // (construction.sweep-folds), valid or not, where a shell was returned unchecked (decision 2866)
            var swept = Sweeps.Sweep(wire, pathWire, options);
            if (swept.TryGetInvalid(out var edgeOn) && swept.Error?.Code == ConstructionDiagnostics.NoVolume)
                SolidExtensions.EnclosingSomething(edgeOn.Shape, up);
            if (swept.Error?.Code == ConstructionDiagnostics.SweepFolds)
                Failures.Get(swept, () => "sweep");
            // An invalid result is said as one, the kernel's check after it: its corners and bends were measured before it
            // was built (kernel decisions 3384, 3385), so a sharp corner isn't what's wrong (it said so before 0.12)
            if (swept.TryGetInvalid(out _))
                throw Failures.Expected(ConstructionDiagnostics.SweepFailed, "The sweep came out invalid, so it isn't kept: the kernel's "
                                        + "check follows. The section may cross itself, or cross the path's other sections.", swept);
            var kept = Failures.GetSwept(swept, () => "sweep");
            raws.Add(kept);
            shapes.Add(SweptFrom(kept, wire, profile, outer: shapes.Count == 0));
        }
        var outer = shapes[0];
        if (shapes.Count > 1)
            outer = (options.MakeSolid && options.CheckResult ? pathWire.IsClosed ? Nested(shapes) : Capped(raws, wires, shapes) : null)
                ?? outer.Cut(shapes.Skip(1)).AfterSteps(shapes);
        return options.MakeSolid ? SolidExtensions.EnclosingSomething(outer, up) : outer;
    }

    // A face with holes swept (review 2): each hole lies strictly inside the section, and the outer wire's sweep was checked
    // not to fold (its bends proved within the sections' whole reach) nor cross itself, so it is an embedding of the section
    // along the path and, round a closed path (no caps), each hole's sweep lies strictly inside it; along an open path the
    // holes' caps lie on the outer's, which a cavity mustn't, so it is cut. The solid is the outer sweep's shell with the holes'
    // shells as cavities, without the Boolean, which took 0.9 s at size 1 and 12 s at a thousandth of it for a tube along a
    // closed spline (its intersections' tolerances absolute). Kept only valid and holding the outer's volume less the holes';
    // the Boolean otherwise. Its faces are the sweeps' own, so the sweeps' records are its record
    private static Shape? Nested(List<Shape> shapes)
    {
        var shells = new List<Shell>();
        foreach (var shape in shapes)
        {
            var own = shape.Shells();
            if (shape.Solids().Count != 1 || own.Count != 1)
                return null;
            shells.Add(shells.Count == 0 ? own[0] : (Shell)own[0].Reversed());
        }
        var made = Solid.FromShells(shells, checkResult: true);
        if (!made.TryGetValue(out var solid))
            return null;
        double expected = shapes[0].Volume - shapes.Skip(1).Sum(s => s.Volume);
        if (!(expected > 0) || Math.Abs(solid.Volume - expected) > 1e-9 * Math.Abs(shapes[0].Volume))
            return null;
        Shape nested = solid;
        return HistoryLog.Current is not null && ModelHistory.Of(shapes) is { } record ? nested.MadeBy(record) : nested;
    }

    // A face with holes swept along an open path (review 2): as in Nested, each hole's sweep lies strictly inside the outer's
    // but for its caps, which lie on the outer's. The solid is the outer sweep's walls, the holes' walls reversed, and at each
    // end the outer's cap with the holes' caps' wires as its holes, on the outer cap's surface and sharing the walls' edges;
    // the walls and caps are told apart by the sweeps' own records (the walls are what the wires' edges generated, the cap
    // at the start is bounded by the edges' copies there). Kept only one valid shell of as many faces, holding the outer's
    // volume less the holes'; the Boolean otherwise, whose absolute tolerances took 4.3 s for a tube along a spline at a
    // thousandth of the size, against 0.9 s at size 1
    private static Shape? Capped(List<ShapeWithHistory<Shape>> raws, List<Wire> wires, List<Shape> shapes)
    {
        if (raws.Count != wires.Count)
            return null;
        try
        {
            var faces = new List<Face>();
            Face? outerStart = null, outerEnd = null;
            var holeStarts = new List<Wire>();
            var holeEnds = new List<Wire>();
            var startCaps = new List<Face>();
            var endCaps = new List<Face>();
            for (int i = 0; i < raws.Count; i++)
            {
                var shape = raws[i].Shape;
                if (shape.Solids().Count != 1 || shape.Shells().Count != 1)
                    return null;
                var record = ModelHistory.FromHistory(raws[i].History, [wires[i]]);
                var edges = wires[i].Edges().Select(e => (Shape)e).ToList();
                var generated = edges.SelectMany(e => record.Generated(e)).Where(g => g.IsFace()).ToList();
                var starts = edges.SelectMany(e => record.Modified(e)).Where(g => g.IsEdge()).ToList();
                var all = shape.Faces();
                var walls = all.Where(f => generated.Any(g => g.IsSame(f))).ToList();
                var caps = all.Where(f => !generated.Any(g => g.IsSame(f))).ToList();
                if (caps.Count != 2 || walls.Count + 2 != all.Count || starts.Count == 0)
                    return null;
                bool firstIsStart = starts.All(b => caps[0].Edges().Any(e => e.IsSame(b)));
                if (firstIsStart == starts.All(b => caps[1].Edges().Any(e => e.IsSame(b))))
                    return null;
                Face start = caps[firstIsStart ? 0 : 1], end = caps[firstIsStart ? 1 : 0];
                startCaps.Add(start);
                endCaps.Add(end);
                if (i == 0)
                {
                    faces.AddRange(walls);
                    (outerStart, outerEnd) = (start, end);
                }
                else
                {
                    faces.AddRange(walls.Select(f => (Face)f.Reversed()));
                    if (start.InnerWires().Count != 0 || end.InnerWires().Count != 0)
                        return null;
                    holeStarts.Add(start.OuterWire().Value);
                    holeEnds.Add(end.OuterWire().Value);
                }
            }

            var rings = new List<Face>();
            foreach (var (cap, holes) in new[] { (outerStart!.Value, holeStarts), (outerEnd!.Value, holeEnds) })
            {
                if (cap.InnerWires().Count != 0 || !cap.TryGetSurface(out var surface))
                    return null;
                // The holes' wires run as their own caps face; one way round they bound holes of this cap, which faces
                // either way to its surface, so the face is kept the way round that is valid
                Face? annulus = null;
                foreach (bool reversed in new[] { false, true })
                {
                    var made = Face.FromSurface(surface!, boundary: cap.OuterWire().Value,
                                                holes: reversed ? holes.Select(w => (Wire)w.Reversed()) : holes, checkResult: false);
                    if (made.TryKeep(out var face) && face.IsValid)
                    {
                        annulus = face;
                        break;
                    }
                }
                if (annulus is not { } ring)
                    return null;
                // Facing as the outer's cap faces
                rings.Add(ring.NormalAt().Dot(cap.NormalAt()) < 0 ? (Face)ring.Reversed() : ring);
                faces.Add(rings[^1]);
            }

            var made2 = Solid.FromShells([Shell.Create(faces)], checkResult: true);
            if (!made2.TryGetValue(out var solid) || solid.Faces().Count != faces.Count || solid.Shells().Count != 1)
                return null;
            double expected = shapes[0].Volume - shapes.Skip(1).Sum(s => s.Volume);
            if (!(expected > 0) || Math.Abs(solid.Volume - expected) > 1e-9 * Math.Abs(shapes[0].Volume))
                return null;
            Shape capped = solid;
            if (HistoryLog.Current is null)
                return capped;
            // The sweeps' records, then this step's: each sweep's cap at an end became that end's ring, and the walls are kept
            var step = new ModelHistory(shapes, []);
            foreach (var (ends, ring) in new[] { (startCaps, rings[0]), (endCaps, rings[1]) })
                foreach (var cap in ends)
                    step = step.WithModified(cap, ring);
            return capped.MadeBy(ModelHistory.AfterSteps(shapes, step));
        }
        catch (Exception e) when (e is ArgumentException or InvalidOperationException or ModelingException)
        {
            return null;
        }
    }

    /// <summary>
    /// <paramref name="swept"/>, or a failure if it encloses no volume, which is "valid" to the checks: a section keeps square
    /// to a sweep's direction, so one square to the path, or a path in the section's plane, leaves it edge-on (decision 1742).
    /// The test is against its area, so it holds at any size, and a sliver at 1e-6 of a right angle still passes.
    /// </summary>
    private static TShape EnclosingSomething<TShape>(TShape swept, Vector3D? up) where TShape : struct, IShape<TShape>
    {
        if (Math.Abs(swept.Volume) > 1e-10 * Math.Pow(swept.Area, 1.5))
            return swept;
        throw Failures.Expected(ConstructionDiagnostics.SweepFailed, up is { } direction
            ? $"The sweep encloses no volume: the direction ({Formatting.Number(direction.X)}, {Formatting.Number(direction.Y)}, {Formatting.Number(direction.Z)}) "
              + "is square to the path, which leaves the section edge-on. Give a direction along the path, or none."
            : "The sweep encloses no volume: the path lies in the section's plane, which leaves the section edge-on.",
            shapes: swept.AsShape());
    }

    internal static Shape SweepMultiCore(IEnumerable<Shape> profiles, Wire pathWire, SweepOptions options, Vector3D? up)
    {
        // Checked, a shell too (decision 2866)
        var made = Sweeps.Sweep([.. profiles.Select(p => p)], pathWire, options);
        if (made.Error?.Code == ConstructionDiagnostics.SweepFolds)
            Failures.Get(made, () => "sweep");
        if (made.TryGetInvalid(out _))
            throw Failures.Expected(ConstructionDiagnostics.SweepFailed, "The profiles may be too large for the curvature of the path "
                                    + "or cross each other along it.", made);
        var swept = Failures.GetSwept(made, () => "sweep").Shape;
        return options.MakeSolid ? SolidExtensions.EnclosingSomething((Solid)swept, up) : swept;
    }

    // The kernel's failed thickening as the layer's: a thickness past a centre the face curves about says the most that fits
    // (decision 2582); one built wrong across a cone's apex says where the apex is and why (decision 2709), so no advice is
    // added to it
    internal static ModelingException ThickenFailure(Result<ShapeWithHistory<Kerf.Topology.Solid>> thickened) =>
        Failures.Expected(ModelingDiagnostics.ThickenFailed,
                          thickened.Error?.Code == OffsetDiagnostics.TooLarge
                              ? thickened.TryGetInvalid(out _) ? "" : thickened.Error.Message
                              : thickened.Error?.Code == OffsetDiagnostics.ConeApex
                                  ? ""
                                  : "The surface can't be thickened.",
                          thickened);

    internal static Solid ThickenCore(IShape2D surface, double depth, Vector3D? normalOverride, double? tolerance = null)
    {
        var adjusted = depth;
        if (surface.AsShape().TryAs(out Face face) && normalOverride is { } up)
        {
            var normal = face.NormalAt(face.Center()).Normalized();
            if (normal.Dot(up.Normalized()) < 0)
                adjusted = -depth;
        }
        var options = new OffsetOptions
        {
            Tolerance = tolerance ?? ToleranceSizes.OffsetTolerance(null, [surface.AsShape()], depth, "thickening"),
            IntersectAllFaces = true,
            Join = JoinKind.Intersection,
            RemoveInternalEdges = true,
        };
        var thickened = surface.AsShape().Thicken(adjusted, options);
        if (!thickened.TryGetValue(out var solid))
            throw ThickenFailure(thickened);
        // A thickening that couldn't be checked says so (offset.unverified)
        foreach (var warning in thickened.Diagnostics)
            if (!warning.IsError)
                WarningLog.Raise(warning);
        // The kernel's record names the side it keeps, a copy, as modified into it (decision 2763)
        return solid.Shape.MadeFrom(solid.History, [surface.AsShape()]);
    }
}
