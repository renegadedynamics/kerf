// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine.Booleans.Tools;
using Kerf.Engine.Foundation;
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
    /// all of it, or one inside out, a solid that is no argument's piece, or a piece across a plane face of the tools that covers
    /// it; null otherwise. Arguments that are meshes, and solids whose volume isn't positive, have no rule of volume.</summary>
    internal static Diagnostic? Check(IReadOnlyList<Shape> arguments, IReadOnlyList<Shape> tools, ShapeWithHistory<Shape> split)
    {
        // The result's solids as they lie in it, oriented and placed as its own: the history's images carry the orientation of the
        // solid they came from, and an outward offset's solid is reversed, its shell reversed in it, while its pieces lie forward
        // in the result, forward shells in them (decision 90304, placeholder)
        var inResult = new Dictionary<Shape, Shape>(ShapeHasher.Instance);
        for (var solids = new Explorer(split.Shape, ShapeKind.Solid); solids.More(); solids.Next())
        {
            inResult.TryAdd(solids.Current(), solids.Current());
        }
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
        }
        // A piece across a plane face of the tools, which reaches past it all round, lies on both sides of the plane there, so the
        // face passes through it: it is two pieces or more left as one
        if (Across(tools, split.Shape) is { } across)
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
        double sum = whole + Difference(solid, pieces);
        return Math.Abs(sum - whole) <= Whole * whole
            ? null
            : Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
                $"The split's {pieces.Count} {(pieces.Count == 1 ? "piece" : "pieces")} of a solid measure {sum:G9} together where it measures {whole:G9}, so they aren't all of it."))
                .WithShapes(solid);
    }

    // The pieces' volume less the solid's: the parts, about one point, of the faces the pieces have and the solid hasn't, less
    // those of the faces it has and they haven't. A face the pieces keep as the solid had it, placed and turned alike, is the same
    // part of both and isn't integrated, nor is a face two pieces share, one each way; so only the faces the split made or
    // divided are (decision 90304, placeholder)
    private static double Difference(Shape solid, List<Shape> pieces)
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
        BoundingBox box = solid.BoundsOrThrow(optimal: false);
        Point3D about = box.IsEmpty ? Point3D.Origin : box.Minimum + 0.5 * (box.Maximum - box.Minimum);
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
    // both sides; null otherwise
    private static Diagnostic? Across(IReadOnlyList<Shape> tools, Shape result)
    {
        List<PlaneFace>? planes = null;
        foreach (Shape tool in tools)
        {
            for (var faces = new Explorer(tool, ShapeKind.Face); faces.More(); faces.Next())
            {
                if (Planar(ShapeCasts.Face(faces.Current())) is { } plane)
                {
                    (planes ??= []).Add(plane);
                }
            }
        }
        if (planes is null)
        {
            return null;
        }
        IntersectionContext? context = null;
        for (var solids = new Explorer(result, ShapeKind.Solid); solids.More(); solids.Next())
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
            foreach (PlaneFace plane in planes)
            {
                double margin = Tolerances * Math.Max(Math.Max(own, plane.Tolerance), Kerf.Geometry.Tolerances.Linear);
                context ??= new IntersectionContext();
                // A trimmed B-spline face's quick box can reach to its surface's: the sphere split by a planar B-spline square 1e-3
                // rad from its seam kept a wedge past the plane, its box the square's; so where the quick box isn't covered, the
                // tight one is asked
                bool covers = plane.Unbounded || Covers(context, plane, box, margin)
                              || Covers(context, plane, tight ??= Boundary(solid, optimal: true), margin);
                if (covers && BothSides(context, solid, plane.Origin, plane.Normal, margin))
                {
                    return Diagnostic.Error(DiagnosticCode.InvalidResult, string.Create(CultureInfo.InvariantCulture,
                        $"A piece of the split lies on both sides of a plane face of the tools, more than {margin:G3} past it, where the face covers it, so the face passes through it and it is two or more pieces left as one."))
                        .WithShapes(solid, plane.Face);
                }
            }
        }
        return null;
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
