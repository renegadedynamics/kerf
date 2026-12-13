// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine;
using Kerf.Engine.Booleans.Tools;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Engine.Geometry.Library;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Meshing;
using Kerf.Topology;

namespace Kerf.Booleans;

/// <summary>
/// Whether a split's pieces of each solid it was given are all of that solid, and no more than it (decision 90301,
/// placeholder). A split only divides: the pieces of a solid fill it, so their volumes sum to its, and none is inside out; and a
/// piece a plane face of the tools passes through is two pieces left as one. A plane through a
/// torus's axis within a few tolerances of its seam broke both, valid and a success: the pieces of a whole torus came back as
/// one of 0.49998 of it (the sliver between the seam and the plane, narrower than a tolerance, lost, and the solid with it), and
/// a half torus came back whole, with the plane's two half discs inside it as internal faces.
/// </summary>
internal static class SplitPieces
{
    // What a solid's pieces' volumes may differ from its by, of its volume: a split moves no face, so the sum is the solid's to
    // the faces' integration (each to 1e-6 of its part), twice that for two pieces; every right split measured summed within
    // 1e-13 of it (decision 90301, placeholder)
    internal const double Whole = 2e-6;

    // The relative error each face's part of a volume is integrated to, as the Boolean check's volumes are (decision 1879)
    private const double FacePrecision = 1e-6;

    /// <summary>The error if <paramref name="split"/>, a split of <paramref name="arguments"/>, has a solid's pieces that aren't
    /// all of it, don't close, or one inside out, a solid that is no argument's piece or is held twice, a piece across a plane
    /// face of the tools that covers it, or another face of the tools passing through a piece uncut; null otherwise. Arguments
    /// that are meshes, and solids whose volume isn't positive, have no rule of volume.</summary>
    internal static Diagnostic? Check(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, ShapeWithHistory<Shape> split)
    {
        // The result's solids as they lie in it, oriented and placed as its own: the history's images carry the orientation of the
        // solid they came from, and an outward offset's solid is reversed, its shell reversed in it, while its pieces lie forward
        // in the result, forward shells in them (decision 90304, placeholder)
        var inResult = new Dictionary<Shape, Shape>(ShapeHasher.Instance);
        var held = new Dictionary<Shape, int>(ShapeHasher.Instance);
        for (var solids = new Explorer(split.Shape, ShapeKind.Solid); solids.More(); solids.Next())
        {
            inResult.TryAdd(solids.Current(), solids.Current());
            held[solids.Current()] = held.GetValueOrDefault(solids.Current()) + 1;
        }
        // How many times each solid is given: a compound holding a box twice is split into its pieces twice
        var given = new Dictionary<Shape, int>(ShapeHasher.Instance);
        foreach (Shape argument in arguments)
        {
            if (!argument.IsDefault)
            {
                for (var solids = new Explorer(argument, ShapeKind.Solid); solids.More(); solids.Next())
                {
                    given[solids.Current()] = given.GetValueOrDefault(solids.Current()) + 1;
                }
            }
        }
        var copies = new Dictionary<Shape, int>(ShapeHasher.Instance);
        var explained = new HashSet<Shape>(ShapeHasher.Instance);
        foreach (Shape argument in arguments)
        {
            if (argument.IsDefault)
            {
                continue;
            }
            bool mesh = MeshParts.Of(argument).HasMesh;
            var seen = new HashSet<Shape>(ShapeHasher.Instance);
            for (var solids = new Explorer(argument, ShapeKind.Solid); solids.More(); solids.Next())
            {
                Shape solid = solids.Current();
                if (!seen.Add(solid))
                {
                    continue;
                }
                List<Shape> pieces = Pieces(solid, split, inResult);
                explained.UnionWith(pieces);
                foreach (Shape piece in pieces)
                {
                    copies[piece] = Math.Max(copies.GetValueOrDefault(piece), given[solid]);
                }
                if (!mesh && Lost(solid, pieces) is { } lost)
                {
                    return lost;
                }
            }
        }
        // A solid of the result that is no piece of a solid given is more than the solids divided, and the rule of volume never
        // measures it (decision 90304, placeholder)
        foreach (Shape solid in inResult.Values)
        {
            if (!explained.Contains(solid))
            {
                return Diagnostic.Error(DiagnosticCode.InvalidResult,
                    "A solid of the split is no piece of a solid it was given, by its history, so the pieces are more than the solids divided.")
                    .WithShapes(solid);
            }
            // A solid held more often than the solid it is a piece of was given is counted twice in the result, but measured
            // once as a piece (decision 90306, placeholder)
            if (held[solid] > copies[solid])
            {
                return Diagnostic.Error(DiagnosticCode.InvalidResult,
                    "The split holds a solid twice, so the pieces are more than the solids divided.").WithShapes(solid);
            }
        }
        // A piece across a plane face of the tools, which reaches past it all round, lies on both sides of the plane there, so the
        // face passes through it: it is two pieces or more left as one; and so is a piece another face of the tools passes
        // through uncut (decision 90306, placeholder)
        if (Across(tools, split) is { } across)
        {
            return across;
        }
        return null;
    }

    // The pieces the split made of the solid, by its history, as they lie in the result; the solid itself where it wasn't divided.
    // An image the result doesn't hold isn't a piece of it
    private static List<Shape> Pieces(Shape solid, ShapeWithHistory<Shape> split, Dictionary<Shape, Shape> inResult)
    {
        IReadOnlyList<Shape> images = split.History.Modified(solid);
        if (images.Count == 0 && !split.History.IsRemoved(solid))
        {
            images = [solid];
        }
        var pieces = new List<Shape>();
        foreach (Shape image in images)
        {
            for (var each = new Explorer(image, ShapeKind.Solid); each.More(); each.Next())
            {
                if (inResult.TryGetValue(each.Current(), out Shape piece))
                {
                    pieces.Add(piece);
                }
            }
        }
        return pieces;
    }

    // The error if the pieces don't sum to the solid's volume, or one is inside out; null otherwise
    private static Diagnostic? Lost(Shape solid, List<Shape> pieces)
    {
        // The solid's volume, kept where it was measured before (decision 3020)
        double whole = BooleanVolumes.VolumeOf(solid);
        if (!(whole > 0))
        {
            return null;
        }
        // Inside out: the point at infinity inside the piece, as the Booleans find an argument inside out; a sign needs no volume
        // (decision 90304, placeholder)
        foreach (Shape piece in pieces)
        {
            if (AlgoTools.IsInvertedSolid(ShapeCasts.Solid(piece)))
            {
                return Diagnostic.Error(DiagnosticCode.InvalidResult,
                    "A piece of the split is inside out, so the pieces aren't the solid split.").WithShapes(solid, piece);
            }
        }
        // The faces the split made or divided must close, as the pieces' and the solid's own do: a piece missing a face (an open
        // shell) leaves the measure below depending on the point it's taken about, and a face whose plane holds that point
        // adds nothing to it (decision 90306, placeholder)
        (Dictionary<Shape, int> made, Dictionary<Shape, int> had) = Changed(solid, pieces);
        BoundingBox box = solid.BoundsOrThrow(optimal: false);
        Point3D about = box.IsEmpty ? Point3D.Origin : box.Minimum + 0.5 * (box.Maximum - box.Minimum);
        double reach = box.IsEmpty ? 0 : (box.Maximum - box.Minimum).Magnitude;
        double hole = Hole(made, had, about);
        if (hole * reach / 3 > Whole * whole)
        {
            return Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
                $"The split's {pieces.Count} {(pieces.Count == 1 ? "piece" : "pieces")} of a solid aren't closed: the faces the split made or divided leave a hole of {hole:G3} in area, so they aren't the solid divided."))
                .WithShapes(solid);
        }
        double sum = whole + Difference(made, had, about);
        return Math.Abs(sum - whole) <= Whole * whole
            ? null
            : Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
                $"The split's {pieces.Count} {(pieces.Count == 1 ? "piece" : "pieces")} of a solid measure {sum:G9} together where it measures {whole:G9}, so they aren't all of it."))
                .WithShapes(solid);
    }

    // The faces the pieces have and the solid hasn't (made), and those it has and they haven't (had), each with how many times.
    // A face the pieces keep as the solid had it, placed and turned alike, is in neither, nor is a face two pieces share, one
    // each way; so only the faces the split made or divided are (decision 90304, placeholder)
    private static (Dictionary<Shape, int> Made, Dictionary<Shape, int> Had) Changed(Shape solid, List<Shape> pieces)
    {
        var had = new Dictionary<Shape, int>(ShapeComparer.Equal);
        for (var faces = new Explorer(solid, ShapeKind.Face); faces.More(); faces.Next())
        {
            Shape face = faces.Current();
            if (face.Orientation is Orientation.Forward or Orientation.Reversed)
            {
                had[face] = had.GetValueOrDefault(face) + 1;
            }
        }
        var made = new Dictionary<Shape, int>(ShapeComparer.Equal);
        foreach (Shape piece in pieces)
        {
            for (var faces = new Explorer(piece, ShapeKind.Face); faces.More(); faces.Next())
            {
                Shape face = faces.Current();
                if (face.Orientation is not (Orientation.Forward or Orientation.Reversed))
                {
                    continue;
                }
                if (had.TryGetValue(face, out int count) && count > 0)
                {
                    had[face] = count - 1;
                    continue;
                }
                // One way here and the other in another piece: their parts cancel
                Shape other = face.Reversed();
                if (made.TryGetValue(other, out int ways) && ways > 0)
                {
                    made[other] = ways - 1;
                    continue;
                }
                made[face] = made.GetValueOrDefault(face) + 1;
            }
        }
        return (made, had);
    }

    // The parts, about the point, of the faces made less those had: the pieces' volume less the solid's, where they close
    private static double Difference(Dictionary<Shape, int> made, Dictionary<Shape, int> had, in Point3D about)
    {
        double difference = 0;
        foreach ((Shape face, int count) in made)
        {
            if (count > 0)
            {
                difference += count * Part(face, about);
            }
        }
        foreach ((Shape face, int count) in had)
        {
            if (count > 0)
            {
                difference -= count * Part(face, about);
            }
        }
        return difference;
    }

    // The size of the area vector (the sum of n dA) of the faces made less those had. Faces that close have none, and the
    // pieces' and the solid's faces each close, so these do; a piece missing a face doesn't, by that face's area vector
    // (decision 90306, placeholder). By Stokes, a face's area vector is half the integral of x × dx round its boundary, so
    // it is the boundary's: each edge's uses are counted, with their orientation, and only edges whose uses don't cancel (a
    // closed chain of faces has none) are integrated
    private static double Hole(Dictionary<Shape, int> made, Dictionary<Shape, int> had, in Point3D about)
    {
        var uses = new Dictionary<Shape, int>(ShapeHasher.Instance);
        void Count(Dictionary<Shape, int> faces, int sign)
        {
            foreach ((Shape face, int count) in faces)
            {
                if (count <= 0)
                {
                    continue;
                }
                for (var edges = new Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
                {
                    Shape edge = edges.Current();
                    int way = edge.Orientation switch { Orientation.Forward => 1, Orientation.Reversed => -1, _ => 0 };
                    if (way != 0 && !Tool.Degenerated(ShapeCasts.Edge(edge)))
                    {
                        uses[edge] = uses.GetValueOrDefault(edge) + sign * way * count;
                    }
                }
            }
        }
        Count(made, 1);
        Count(had, -1);
        Vector3D area = new(0, 0, 0);
        foreach ((Shape edge, int net) in uses)
        {
            if (net != 0)
            {
                area += net * HalfMoment(ShapeCasts.Edge(edge), about);
            }
        }
        return area.Magnitude;
    }

    // Gauss-Legendre points and weights on [-1, 1], eight of them
    private static readonly double[] GaussPoints =
        [-0.9602898564975363, -0.7966664774136267, -0.5255324099163290, -0.1834346424956498,
         0.1834346424956498, 0.5255324099163290, 0.7966664774136267, 0.9602898564975363];
    private static readonly double[] GaussWeights =
        [0.1012285362903763, 0.2223810344533745, 0.3137066458778873, 0.3626837833783620,
         0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763];

    // Half the integral of (x - about) × dx along the edge's curve, over its range as its parameter runs, the edge's
    // orientation aside: each span of its continuity in four, by eight points of Gauss each
    private static Vector3D HalfMoment(Edge edge, in Point3D about)
    {
        var curve = new EdgeCurveAdaptor(edge);
        int spans = Math.Max(1, curve.NbIntervals(Continuity.C2));
        var knots = new NCollection_Array1<double>(1, spans + 1);
        curve.Intervals(knots, Continuity.C2);
        Vector3D sum = new(0, 0, 0);
        for (int span = 1; span <= spans; span++)
        {
            double a = knots[span], b = knots[span + 1];
            for (int quarter = 0; quarter < 4; quarter++)
            {
                double low = a + (b - a) * quarter / 4, high = a + (b - a) * (quarter + 1) / 4;
                double half = 0.5 * (high - low), middle = 0.5 * (high + low);
                for (int i = 0; i < GaussPoints.Length; i++)
                {
                    Curve3D.ResD1 d1 = curve.EvalD1(middle + half * GaussPoints[i]);
                    sum += GaussWeights[i] * half * (d1.Point - about).Cross(d1.D1);
                }
            }
        }
        return 0.5 * sum;
    }

    // A face's part of a volume about the point: a planar face bounded by lines, circles and ellipses, trimmed or not, in closed
    // form, as the pieces' faces cut by a plane are (decision 90304, placeholder); any other integrated to FacePrecision
    private static double Part(Shape face, in Point3D about) =>
        PlanarFaceMass.TryVolumeOfConics(ShapeCasts.Face(face), new Domain(closeGaps: true), about, out double planar)
            ? planar
            : MassPropertiesBuilder.VolumeAbout(face, about, FacePrecision);

    // A plane face of the tools: its plane, by a point, its parameters' directions, unit directions along it and its unit normal;
    // whether its parameters are the plane's (a plane surface), so a point is classified by them, or it's a flat B-spline or other
    // surface, a point classified by projection; whether it has no bounds; its tolerance; and its edges
    private sealed record PlaneFace(Face Face, Point3D Origin, Vector3D Du, Vector3D Dv, Vector3D U, Vector3D V, Vector3D Normal,
                                    bool Unbounded, bool PlaneParameters, double Tolerance, List<Edge> Edges);

    // The error if a solid of the result lies on both sides of a tool's plane face, past ten times its own and the face's largest
    // tolerances, where the face covers all of the solid's box seen along the plane's normal (a plane with no bounds, or a face
    // of any outline that holds the box's shadow and has no edge in it), so that it would have cut the solid wherever it lies on
    // both sides; or, for any other face of the tools, where it passes through the solid uncut (Through); null otherwise
    private static Diagnostic? Across(IReadOnlyList<Shape> tools, ShapeWithHistory<Shape> split)
    {
        // Each face of the tools once, with its plane where it has one
        var faces = new List<(Face Face, PlaneFace? Plane)>();
        var seen = new HashSet<Shape>(ShapeHasher.Instance);
        foreach (Shape tool in tools)
        {
            for (var each = new Explorer(tool, ShapeKind.Face); each.More(); each.Next())
            {
                if (seen.Add(each.Current()))
                {
                    Face face = ShapeCasts.Face(each.Current());
                    faces.Add((face, Planar(face)));
                }
            }
        }
        if (faces.Count == 0)
        {
            return null;
        }
        IntersectionContext? context = null;
        for (var solids = new Explorer(split.Shape, ShapeKind.Solid); solids.More(); solids.Next())
        {
            Shape solid = solids.Current();
            BoundingBox box = Boundary(solid, optimal: false);
            BoundingBox? tight = null;
            if (box.IsEmpty)
            {
                continue;
            }
            // A tolerance past a hundredth of the solid's size is taken as that: the whole torus split 3e-8 rad from its seam by a
            // planar B-spline square came back one valid solid of it, its vertices and an edge grown to 8 (decision 90305,
            // placeholder); a vertex's own point is still judged by its own tolerance
            double own = Math.Min(Validity.LargestTolerance(solid), Grown * (box.Maximum - box.Minimum).Magnitude);
            double? faceTolerance = null;
            foreach ((Face face, PlaneFace? plane) in faces)
            {
                double margin = Tolerances * Math.Max(Math.Max(own, plane?.Tolerance ?? Math.Max(Tool.Tolerance(face), Kerf.Geometry.Tolerances.Linear)),
                                                      Kerf.Geometry.Tolerances.Linear);
                context ??= new IntersectionContext();
                if (plane is not null)
                {
                    // A trimmed B-spline face's quick box can reach to its surface's: the sphere split by a planar B-spline square 1e-3
                    // rad from its seam kept a wedge past the plane, its box the square's; so where the quick box isn't covered, the
                    // tight one is asked
                    bool covers = plane.Unbounded || Covers(context, plane, box, margin)
                                  || Covers(context, plane, tight ??= Boundary(solid, optimal: true), margin);
                    if (covers)
                    {
                        if (BothSides(context, solid, plane.Origin, plane.Normal, margin))
                        {
                            return Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
                                $"A piece of the split lies on both sides of a plane face of the tools, more than {margin:G3} past it, where the face covers it, so the face passes through it and it is two or more pieces left as one."))
                                .WithShapes(solid, plane.Face);
                        }
                        continue;
                    }
                }
                // The rule of passing through measures off the faces only: a classifier's point is judged against them, and edges
                // grown past a hundredth of the solid (the sphere left whole by a large cylinder's side 1e-7 rad from its seam had
                // edges of 5.2 on a radius of 10) would take every point of it as on its boundary
                faceTolerance ??= LargestFaceTolerance(solid);
                double near = Tolerances * Math.Max(Math.Max(faceTolerance.Value, Tool.Tolerance(face)), Kerf.Geometry.Tolerances.Linear);
                if (Through(context, face, solid, box, margin, near, split.History) is { } through)
                {
                    return through;
                }
            }
        }
        return null;
    }

    // The error if a face of the tools that rule 3 doesn't judge for the solid (curved, or a plane that doesn't cover it)
    // passes through it uncut (decision 90306, placeholder): the solid holds the face, or a piece of it, inside as an internal
    // face where no edge of the face comes into the solid's box, so the face, reaching past the box all round, divides the box
    // and the solid with it; or the solid has no internal face and the point of the face nearest the middle of its box lies
    // inside it, both sides of the face there, where a split would have left a face; asked only of a piece with no face on the face's
    // own surface. A large cylinder's side
    // through a torus's or a sphere's axis near its seam left the solid whole, a success. Null otherwise
    private static Diagnostic? Through(IntersectionContext context, Face face, Shape solid, BoundingBox box, double margin, double near,
                                        ShapeHistory history)
    {
        BoundingBox reach = face.BoundsOrThrow(optimal: false);
        BoundingBox grown = box.Enlarged(margin);
        if (!reach.IsEmpty && !reach.Intersects(grown))
        {
            return null;
        }
        HashSet<Shape>? images = null;
        bool inside = false;
        for (var each = new Explorer(solid, ShapeKind.Face); each.More(); each.Next())
        {
            Shape internalFace = each.Current();
            if (internalFace.Orientation is Orientation.Forward or Orientation.Reversed)
            {
                continue;
            }
            inside = true;
            if (images is null)
            {
                images = new HashSet<Shape>(ShapeHasher.Instance) { face };
                foreach (Shape image in history.Modified(face))
                {
                    for (var part = new Explorer(image, ShapeKind.Face); part.More(); part.Next())
                    {
                        images.Add(part.Current());
                    }
                }
            }
            if (images.Contains(internalFace) && !EdgeComesInto(face, grown))
            {
                return Diagnostic.Error(DiagnosticCode.InvalidResult,
                    "A piece of the split holds a face of the tools inside it, uncut, where the face reaches past the piece all round, so the face passes through it and it is two or more pieces left as one.")
                    .WithShapes(solid, face);
            }
        }
        if (inside)
        {
            return null;
        }
        // A piece bounded by a face on the face's own surface was cut by it: the classifier's points are asked only of a piece the
        // face left no boundary on, which is what a face passing through it uncut leaves (the sphere left whole by a large
        // cylinder's side), and asking them of every piece took a sphere split right by that side from 1.5 to 3.9 times the unchecked
        // split (decision 90306, placeholder)
        Surface? own = Tool.Surface(face, out Placement placed);
        for (var each = new Explorer(solid, ShapeKind.Face); each.More(); each.Next())
        {
            if (ReferenceEquals(Tool.Surface(ShapeCasts.Face(each.Current()), out Placement at), own) && at == placed && own is not null)
            {
                return null;
            }
        }
        // The face's points nearest the box's middle and the points halfway from it to the corners
        Solid piece = ShapeCasts.Solid(solid);
        Vector3D half = 0.5 * (box.Maximum - box.Minimum);
        Point3D middle = box.Minimum + half;
        for (int i = -1; i < 8; i++)
        {
            Point3D from = i < 0 ? middle
                : middle + 0.5 * new Vector3D((i & 1) == 0 ? -half.X : half.X, (i & 2) == 0 ? -half.Y : half.Y, (i & 4) == 0 ? -half.Z : half.Z);
            if (PassesThrough(context, face, piece, from, grown, near))
            {
                return Diagnostic.Error(DiagnosticCode.InvalidResult,
                    "A face of the tools passes through a piece of the split, points either side of it inside the piece, so it is two or more pieces left as one.")
                    .WithShapes(solid, face);
            }
        }
        return null;
    }

    // Whether the face's point nearest the point given is in the box and the face, and points either side of the face there,
    // twice the margin off it, are both inside the piece: in a right split the face is the piece's boundary there, so one of
    // them is outside it; the point on the face itself, on the boundary, is no question for the classifier
    private static bool PassesThrough(IntersectionContext context, Face face, Solid piece, in Point3D from, BoundingBox box, double margin)
    {
        ProjectPointOnSurface projection = context.ProjPS(face);
        projection.Perform(from);
        if (!projection.IsDone || projection.NbPoints() == 0)
        {
            return false;
        }
        projection.LowerDistanceParameters(out double u, out double v);
        Point3D foot = projection.NearestPoint();
        if (!box.Contains(foot) || !context.IsPointInFace(face, new Point2D(u, v)))
        {
            return false;
        }
        context.SurfaceAdaptor(face).D1(u, v, out _, out Vector3D du, out Vector3D dv);
        Vector3D normal = du.Cross(dv);
        if (!(normal.Magnitude > 1e-12))
        {
            return false;
        }
        Vector3D off = 2 * margin / normal.Magnitude * normal;
        return AlgoTools.ComputeState(foot + off, piece, margin, context) == Containment.In
               && AlgoTools.ComputeState(foot - off, piece, margin, context) == Containment.In;
    }

    // The largest tolerance of the solid's faces
    private static double LargestFaceTolerance(Shape solid)
    {
        double largest = 0;
        for (var each = new Explorer(solid, ShapeKind.Face); each.More(); each.Next())
        {
            largest = Math.Max(largest, Tool.Tolerance(ShapeCasts.Face(each.Current())));
        }
        return largest;
    }

    // Whether an edge of the face may come into the box
    private static bool EdgeComesInto(Face face, BoundingBox box)
    {
        for (var each = new Explorer(face, ShapeKind.Edge); each.More(); each.Next())
        {
            Edge edge = ShapeCasts.Edge(each.Current());
            if (Tool.Degenerated(edge))
            {
                continue;
            }
            var curve = new EdgeCurveAdaptor(edge);
            if (ComesInto(curve, curve.FirstParameter(), curve.LastParameter(), Math.Max(Tool.Tolerance(edge), Kerf.Geometry.Tolerances.Linear), box, 0))
            {
                return true;
            }
        }
        return false;
    }

    // Whether the arc [first, last] of the edge may come into the box: its own box meets it, and a point of it is in it or, halved
    // as often as allowed, an arc's box still meets it
    private static bool ComesInto(EdgeCurveAdaptor curve, double first, double last, double tolerance, BoundingBox box, int depth)
    {
        var bounds = new Box();
        Add3dCurve.Add(curve, first, last, tolerance, ref bounds);
        if (bounds.IsVoid || bounds.IsOpen)
        {
            return true;
        }
        if (!new BoundingBox(bounds.CornerMin(), bounds.CornerMax()).Intersects(box))
        {
            return false;
        }
        double middle = 0.5 * (first + last);
        if (box.Contains(curve.Value(middle)))
        {
            return true;
        }
        return depth >= Halvings
               || ComesInto(curve, first, middle, tolerance, box, depth + 1)
               || ComesInto(curve, middle, last, tolerance, box, depth + 1);
    }

    // The box of the solid's boundary: of its faces that bound it, not those inside it, which a tool's face left in a piece is;
    // the whole torus split by a planar B-spline square came back one solid holding all the square, a box of 2000 round a
    // torus of 20 (decision 90305, placeholder)
    private static BoundingBox Boundary(Shape solid, bool optimal)
    {
        bool inside = false;
        for (var faces = new Explorer(solid, ShapeKind.Face); faces.More() && !inside; faces.Next())
        {
            inside = faces.Current().Orientation is not (Orientation.Forward or Orientation.Reversed);
        }
        if (!inside)
        {
            return solid.BoundsOrThrow(optimal);
        }
        BoundingBox box = BoundingBox.Empty;
        for (var faces = new Explorer(solid, ShapeKind.Face); faces.More(); faces.Next())
        {
            if (faces.Current().Orientation is Orientation.Forward or Orientation.Reversed)
            {
                box = box.Union(faces.Current().BoundsOrThrow(optimal));
            }
        }
        return box;
    }

    // The face's plane, if it's a plane, or a B-spline, Bézier or other surface flat within the face's tolerance; null otherwise
    private static PlaneFace? Planar(Face face)
    {
        var surface = new FaceSurfaceAdaptor(face, false);
        double tolerance = Math.Max(Tool.Tolerance(face), Kerf.Geometry.Tolerances.Linear);
        Point3D origin;
        Vector3D du, dv;
        bool unbounded = false, planeParameters;
        SurfaceKind kind = surface.GetType();
        if (kind == SurfaceKind.Plane)
        {
            surface.D1(0, 0, out origin, out du, out dv);
            var bounded = new FaceSurfaceAdaptor(face, true);
            unbounded = Math.Max(Math.Max(-bounded.FirstUParameter(), bounded.LastUParameter()),
                                 Math.Max(-bounded.FirstVParameter(), bounded.LastVParameter())) >= 0.5 * Kerf.Geometry.Tolerances.Infinite;
            planeParameters = true;
        }
        else if (kind is SurfaceKind.BSplineSurface or SurfaceKind.BezierSurface or SurfaceKind.SurfaceOfExtrusion
                     or SurfaceKind.SurfaceOfRevolution or SurfaceKind.OffsetSurface
                 && Tool.Surface(face) is { } placed && new IsPlanarSurface(placed, tolerance) is { IsPlanar: true } flat)
        {
            Plane3D plane = flat.Plan();
            origin = plane.Origin;
            du = new Vector3D(plane.CoordinateSystem.XDirection);
            dv = new Vector3D(plane.CoordinateSystem.YDirection);
            planeParameters = false;
        }
        else
        {
            return null;
        }
        Vector3D normal = du.Cross(dv);
        if (!(normal.Magnitude > 1e-12 && du.Magnitude > 1e-12))
        {
            return null;
        }
        Vector3D u = du / du.Magnitude;
        Vector3D n = normal / normal.Magnitude;
        Vector3D v = n.Cross(u);
        var edges = new List<Edge>();
        for (var each = new Explorer(face, ShapeKind.Edge); each.More(); each.Next())
        {
            Edge edge = ShapeCasts.Edge(each.Current());
            if (!Tool.Degenerated(edge))
            {
                edges.Add(edge);
            }
        }
        return new PlaneFace(face, origin, du, dv, u, v, n, unbounded, planeParameters, tolerance, edges);
    }

    // Whether the face's box reaches more than the margin past the plane on the side asked
    private static bool Reaches(Face face, in Point3D origin, in Vector3D normal, double margin, bool up)
    {
        BoundingBox box = face.BoundsOrThrow(optimal: false);
        if (box.IsEmpty)
        {
            return true;
        }
        for (int i = 0; i < 8; i++)
        {
            var corner = new Point3D((i & 1) == 0 ? box.Minimum.X : box.Maximum.X, (i & 2) == 0 ? box.Minimum.Y : box.Maximum.Y,
                                     (i & 4) == 0 ? box.Minimum.Z : box.Maximum.Z);
            double height = (corner - origin).Dot(normal);
            if (up ? height > margin : height < -margin)
            {
                return true;
            }
        }
        return false;
    }

    // How many of the largest tolerance past the plane a point must be to lie on a side of it
    private const double Tolerances = 10;

    // The largest tolerance the rule of sides takes for a solid, of its box's diagonal
    private const double Grown = 1e-2;

    // The points sampled along each edge, and in each direction of a face's parameters
    private const int EdgeSamples = 16;
    private const int FaceSamples = 6;

    // How many times an arc of an edge is halved, looking for where it comes into the box's shadow, before it's taken to: an
    // arc of a millionth of the edge
    private const int Halvings = 20;

    // Whether the face holds the rectangle of its plane round the box's shadow, grown by the margin: no edge of the face comes
    // into it, and its middle is inside the face, so all of it is. Any outline: a disc, a square with a hole, an L, a planar
    // B-spline square (decision 90305, placeholder)
    private static bool Covers(IntersectionContext context, PlaneFace plane, BoundingBox box, double margin)
    {
        double u0 = double.MaxValue, u1 = double.MinValue, v0 = double.MaxValue, v1 = double.MinValue;
        for (int i = 0; i < 8; i++)
        {
            var corner = new Point3D((i & 1) == 0 ? box.Minimum.X : box.Maximum.X, (i & 2) == 0 ? box.Minimum.Y : box.Maximum.Y,
                                     (i & 4) == 0 ? box.Minimum.Z : box.Maximum.Z);
            Vector3D offset = corner - plane.Origin;
            double u = offset.Dot(plane.U), v = offset.Dot(plane.V);
            u0 = Math.Min(u0, u);
            u1 = Math.Max(u1, u);
            v0 = Math.Min(v0, v);
            v1 = Math.Max(v1, v);
        }
        var shadow = (U0: u0 - margin, U1: u1 + margin, V0: v0 - margin, V1: v1 + margin);
        foreach (Edge edge in plane.Edges)
        {
            var curve = new EdgeCurveAdaptor(edge);
            if (ComesInto(curve, curve.FirstParameter(), curve.LastParameter(), Math.Max(Tool.Tolerance(edge), Kerf.Geometry.Tolerances.Linear),
                          plane, shadow, 0))
            {
                return false;
            }
        }
        Point3D middle = plane.Origin + 0.5 * (u0 + u1) * plane.U + 0.5 * (v0 + v1) * plane.V;
        if (plane.PlaneParameters)
        {
            Vector3D offset = middle - plane.Origin;
            return context.IsPointInFace(plane.Face, new Point2D(offset.Dot(plane.Du) / plane.Du.Dot(plane.Du), offset.Dot(plane.Dv) / plane.Dv.Dot(plane.Dv)));
        }
        return context.IsPointInFace(middle, plane.Face, Tolerances * plane.Tolerance);
    }

    // Whether the arc [first, last] of the edge, seen along the plane's normal, may come into the rectangle: its box's shadow
    // meets it, and a point of it is in it or, halved as often as allowed, an arc's box still meets it
    private static bool ComesInto(EdgeCurveAdaptor curve, double first, double last, double tolerance, PlaneFace plane,
                                  (double U0, double U1, double V0, double V1) shadow, int depth)
    {
        var bounds = new Box();
        Add3dCurve.Add(curve, first, last, tolerance, ref bounds);
        if (bounds.IsVoid)
        {
            return false;
        }
        if (bounds.IsOpen)
        {
            return true;
        }
        Point3D low = bounds.CornerMin(), high = bounds.CornerMax();
        double u0 = double.MaxValue, u1 = double.MinValue, v0 = double.MaxValue, v1 = double.MinValue;
        for (int i = 0; i < 8; i++)
        {
            Vector3D offset = new Point3D((i & 1) == 0 ? low.X : high.X, (i & 2) == 0 ? low.Y : high.Y, (i & 4) == 0 ? low.Z : high.Z) - plane.Origin;
            double u = offset.Dot(plane.U), v = offset.Dot(plane.V);
            u0 = Math.Min(u0, u);
            u1 = Math.Max(u1, u);
            v0 = Math.Min(v0, v);
            v1 = Math.Max(v1, v);
        }
        if (u1 < shadow.U0 || u0 > shadow.U1 || v1 < shadow.V0 || v0 > shadow.V1)
        {
            return false;
        }
        double middle = 0.5 * (first + last);
        Vector3D at = curve.Value(middle) - plane.Origin;
        double mu = at.Dot(plane.U), mv = at.Dot(plane.V);
        if (mu >= shadow.U0 && mu <= shadow.U1 && mv >= shadow.V0 && mv <= shadow.V1)
        {
            return true;
        }
        return depth >= Halvings
               || ComesInto(curve, first, middle, tolerance, plane, shadow, depth + 1)
               || ComesInto(curve, middle, last, tolerance, plane, shadow, depth + 1);
    }

    // Whether the solid has points of its boundary more than the margin above the plane and more than it below: its vertices,
    // points along its edges, and points of its faces' surfaces in their parameters' box that lie inside the face
    private static bool BothSides(IntersectionContext context, Shape solid, Point3D origin, Vector3D normal, double margin)
    {
        bool above = false, below = false;
        bool Seen(in Point3D p)
        {
            double height = (p - origin).Dot(normal);
            above |= height > margin;
            below |= height < -margin;
            return above && below;
        }
        for (var each = new Explorer(solid, ShapeKind.Vertex); each.More(); each.Next())
        {
            Vertex vertex = ShapeCasts.Vertex(each.Current());
            double height = (Tool.Pnt(vertex) - origin).Dot(normal);
            if (Math.Abs(height) > Tolerances * Tool.Tolerance(vertex))
            {
                above |= height > margin;
                below |= height < -margin;
                if (above && below)
                {
                    return true;
                }
            }
        }
        var edges = new HashSet<Shape>(ShapeHasher.Instance);
        for (var each = new Explorer(solid, ShapeKind.Edge); each.More(); each.Next())
        {
            Edge edge = ShapeCasts.Edge(each.Current());
            if (!edges.Add(edge) || Tool.Degenerated(edge))
            {
                continue;
            }
            var curve = new EdgeCurveAdaptor(edge);
            double first = curve.FirstParameter(), last = curve.LastParameter();
            for (int i = 1; i < EdgeSamples; i++)
            {
                if (Seen(curve.Value(first + (last - first) * i / EdgeSamples)))
                {
                    return true;
                }
            }
        }
        var faces = new HashSet<Shape>(ShapeHasher.Instance);
        for (var each = new Explorer(solid, ShapeKind.Face); each.More(); each.Next())
        {
            Face face = ShapeCasts.Face(each.Current());
            if (!faces.Add(face))
            {
                continue;
            }
            var surface = new FaceSurfaceAdaptor(face, true);
            double u0 = surface.FirstUParameter(), u1 = surface.LastUParameter(), v0 = surface.FirstVParameter(), v1 = surface.LastVParameter();
            if (!(u1 - u0 < Kerf.Geometry.Tolerances.Infinite && v1 - v0 < Kerf.Geometry.Tolerances.Infinite))
            {
                continue;
            }
            bool? reachesUp = null, reachesDown = null;
            for (int i = 0; i < FaceSamples; i++)
            {
                for (int j = 0; j < FaceSamples; j++)
                {
                    double u = u0 + (u1 - u0) * (i + 0.5) / FaceSamples, v = v0 + (v1 - v0) * (j + 0.5) / FaceSamples;
                    Point3D p = surface.Value(u, v);
                    double height = (p - origin).Dot(normal);
                    // Only a point on a side not yet seen is asked whether it's in the face: the face's box of parameters reaches
                    // past it; and only where the face's own box reaches that side, so a right piece's faces, whose parameters'
                    // boxes cross the plane, aren't classified point by point (decision 90304, placeholder)
                    if ((height > margin && !above) || (height < -margin && !below))
                    {
                        bool reaches = height > 0 ? reachesUp ??= Reaches(face, origin, normal, margin, up: true)
                                                  : reachesDown ??= Reaches(face, origin, normal, margin, up: false);
                        if (reaches && context.IsPointInFace(face, new Point2D(u, v)) && Seen(p))
                        {
                            return true;
                        }
                    }
                }
            }
        }
        return false;
    }
}
