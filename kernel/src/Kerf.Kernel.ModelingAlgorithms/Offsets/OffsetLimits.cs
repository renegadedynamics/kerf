// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine.Classification;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Properties;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// How far a face can be offset towards the side it curves to before the offset passes a centre of curvature (decisions 2578 to 2581):
/// a cylinder's axis, a sphere's centre, a torus's tube or axis, a cone's axis at its narrow end. Past that the offset surface
/// turns inside out, and OCCT builds from it, without a word, a solid that every check calls valid: a cylinder of radius 5
/// thickened inwards by 6 came out as the tube of an inward thickening by 4.
/// </summary>
/// <remarks>
/// Thickening one face is refused before OCCT is asked (<see cref="Thickening"/>). A solid's offset or wall, or a shell's
/// thickening, can rightly lose a face that closes up, as a box's rounded edges do when it's hollowed by more than their radius;
/// there only a face that closes up whole and is still in the result proves it wrong (<see cref="Remains"/>).
/// </remarks>
internal static class OffsetLimits
{
    // Points a side of a freeform face's parameters is sampled at, its curvature read there
    private const int Samples = 11;

    /// <summary>The bend an offset moves into on a face.</summary>
    /// <param name="Radius">How far the face can be offset before it passes the centre: the most that fits.</param>
    /// <param name="Whole">The whole face reaches its centre at that distance at once, to a line or a point: a cylinder, a sphere,
    /// a torus's tube. At the limit it can't be built either.</param>
    /// <param name="Exact">From the surface's own geometry; otherwise the least radius of curvature at the points sampled, which a
    /// sharper bend between them can undercut.</param>
    /// <param name="Face">The face, in words.</param>
    /// <param name="Where">What happens at the limit, in words.</param>
    internal readonly record struct Bend(double Radius, bool Whole, bool Exact, string Face, string Where);

    /// <summary>The bend the face's offset by <paramref name="distance"/> (along the face's normal when positive) moves into, or
    /// null where it moves away from every centre of curvature or the face is flat. A freeform face is sampled only if
    /// <paramref name="sample"/>.</summary>
    internal static Bend? Of(Face face, double distance, bool sample = true)
    {
        var surface = new FaceSurfaceAdaptor(face);
        SurfaceKind kind = surface.GetType();
        if (kind == SurfaceKind.Plane)
        {
            return null;
        }
        BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        // The way the offset goes: along the surface's normal or against it
        double way = Math.Sign(distance) * (face.Orientation == Orientation.Reversed ? -1 : 1);
        surface.D1(0.5 * (u0 + u1), 0.5 * (v0 + v1), out Point3D point, out Vector3D du, out Vector3D dv);
        Vector3D moving = du.Cross(dv) * way;
        switch (kind)
        {
            case SurfaceKind.Cylinder:
            {
                Cylinder3D cylinder = surface.Cylinder();
                double radius = cylinder.Radius;
                return moving.Dot(ToAxis(point, cylinder.CoordinateSystem.Origin, cylinder.CoordinateSystem.ZDirection)) > 0
                    ? new Bend(radius, Whole: true, Exact: true, $"the cylindrical face of radius {Number(radius)}", "it closes up on its axis")
                    : null;
            }
            case SurfaceKind.Sphere:
            {
                Sphere3D sphere = surface.Sphere();
                return moving.Dot(new Vector3D(point, sphere.Origin)) > 0
                    ? new Bend(sphere.Radius, Whole: true, Exact: true, $"the spherical face of radius {Number(sphere.Radius)}", "it closes up at its centre")
                    : null;
            }
            case SurfaceKind.Cone:
            {
                Cone3D cone = surface.Cone();
                if (moving.Dot(ToAxis(point, cone.CoordinateSystem.Origin, cone.CoordinateSystem.ZDirection)) <= 0)
                {
                    return null;
                }
                // The radius at v is RefRadius + v sin(α); the normal meets the axis at that over cos(α)
                double sin = Math.Sin(cone.SemiAngle.Radians), cos = Math.Cos(cone.SemiAngle.Radians);
                double r0 = cone.ReferenceRadius + v0 * sin, r1 = cone.ReferenceRadius + v1 * sin;
                double radius = r0 * r1 <= 0 ? 0 : Math.Min(Math.Abs(r0), Math.Abs(r1)) / cos;
                return new Bend(radius, Whole: false, Exact: true, "the conical face", "its narrow end closes to a point on its axis");
            }
            case SurfaceKind.Torus:
            {
                Torus3D torus = surface.Torus();
                double major = torus.MajorRadius, minor = torus.MinorRadius;
                Vector3D axis = new(torus.CoordinateSystem.ZDirection);
                Vector3D across = new Vector3D(torus.Origin, point);
                across -= axis * across.Dot(axis);
                if (across.Magnitude > 1e-12)
                {
                    Point3D core = torus.Origin.Translated(across * (major / across.Magnitude));
                    if (moving.Dot(new Vector3D(point, core)) > 0)
                    {
                        return new Bend(minor, Whole: true, Exact: true, $"the toroidal face whose tube has a radius of {Number(minor)}",
                                        "it closes up on the centre line of its tube");
                    }
                }
                if (major <= minor)
                {
                    break;
                }
                // Outwards from the tube, its inside (cos v < 0) turns about the torus's axis: the normal at v meets the axis
                // R / |cos v| - r away
                double inward = Math.Max(-Math.Cos(v0), -Math.Cos(v1));
                if (Math.Floor((v1 - Math.PI) / (2 * Math.PI)) >= Math.Ceiling((v0 - Math.PI) / (2 * Math.PI)))
                {
                    inward = 1;
                }
                return inward > 0
                    ? new Bend(major / inward - minor, Whole: false, Exact: true, "the toroidal face", "its inside reaches the torus's axis")
                    : null;
            }
        }
        return sample ? Sampled(face, surface, distance, u0, u1, v0, v1) : null;
    }

    // The least radius of curvature on the side the offset moves to, at points of the face on a grid of its parameters
    private static Bend? Sampled(Face face, FaceSurfaceAdaptor surface, double distance, double u0, double u1, double v0, double v1)
    {
        if (!(double.IsFinite(u0) && double.IsFinite(u1) && double.IsFinite(v0) && double.IsFinite(v1)))
        {
            return null;
        }
        double way = Math.Sign(distance) * (face.Orientation == Orientation.Reversed ? -1 : 1);
        double tolerance = Math.Max(Tolerances.Linear, Tool.Tolerance(face));
        double sharpest = 0;
        Point3D at = default;
        var props = new SLProps(surface, 2, Tolerances.Linear);
        for (int i = 0; i < Samples; i++)
        {
            for (int j = 0; j < Samples; j++)
            {
                double u = u0 + (u1 - u0) * i / (Samples - 1), v = v0 + (v1 - v0) * j / (Samples - 1);
                if (new FaceClassifier(face, new Point2D(u, v), tolerance).State() == Containment.Out)
                {
                    continue;
                }
                props.SetParameters(u, v);
                if (!props.IsCurvatureDefined())
                {
                    continue;
                }
                // A curvature is signed by the surface's normal: positive where its centre lies along it
                double bend = Math.Max(way * props.MaxCurvature(), way * props.MinCurvature());
                if (bend > sharpest)
                {
                    (sharpest, at) = (bend, props.Value());
                }
            }
        }
        if (sharpest <= 0)
        {
            return null;
        }
        double radius = 1 / sharpest;
        return new Bend(radius, Whole: false, Exact: false, "the face",
                        $"it bends with that radius at ({Number(at.X)}, {Number(at.Y)}, {Number(at.Z)})");
    }

    /// <summary>The error if thickening <paramref name="face"/> by <paramref name="thickness"/> passes a centre it curves about,
    /// or null: at or past the radius of a face that closes up whole, past it for one that closes to a point or a line at an
    /// edge, which builds at the limit. Within the face's tolerance of the limit is at it, as a fillet's is (decision 2523).</summary>
    internal static Diagnostic? Thickening(Face face, double thickness)
    {
        if (Of(face, thickness) is not { } bend)
        {
            return null;
        }
        double tolerance = Math.Max(Tolerances.Linear, Tool.Tolerance(face));
        double asked = Math.Abs(thickness);
        if (bend.Whole ? asked < bend.Radius - tolerance : asked <= bend.Radius + tolerance)
        {
            return null;
        }
        string message;
        if (bend.Radius <= tolerance)
        {
            message = $"{Capital(bend.Face)} comes to a point on its axis, so it can't be thickened towards its axis at all.";
        }
        else
        {
            string most = bend.Radius.ToString("G12", CultureInfo.CurrentCulture);
            string size = asked.ToString("G6", CultureInfo.CurrentCulture);
            size = size == bend.Radius.ToString("G6", CultureInfo.CurrentCulture) ? asked.ToString("G15", CultureInfo.CurrentCulture) : size;
            message = !bend.Exact
                ? $"The thickness of {size} is too large for {bend.Face}: the most that can fit is {most}, as {bend.Where}."
                : bend.Whole
                    ? $"The thickness of {size} is too large for {bend.Face}: the most that fits is less than {most}, where {bend.Where}."
                    : $"The thickness of {size} is too large for {bend.Face}: the most that fits is {most}, where {bend.Where}.";
        }
        var error = Diagnostic.Error(OffsetDiagnostics.TooLarge, message).WithShapes([face]);
        // Thickening is refused past the radius, and under it the face's offset stays the right way out: where the surface's
        // own geometry gives the radius, it is the limit. A freeform face's is the least found at the points sampled, which a
        // sharper bend between them can undercut, so only a bound; and a face that comes to a point fits nothing
        return bend.Exact && bend.Radius > tolerance
            ? error.WithValue(DiagnosticValue.Limit, bend.Radius)
            : error.WithValue(DiagnosticValue.Bound, bend.Radius > tolerance ? bend.Radius : 0);
    }

    /// <summary>Whether <paramref name="face"/> is a cone's side that comes to its apex, thickened by <paramref name="thickness"/>
    /// towards its axis: refused by <see cref="Thickening"/> as nothing fits, but built in two halves along the cone (decision
    /// 2818).</summary>
    internal static bool PointedTowardsItsAxis(Face face, double thickness) =>
        Of(face, thickness, sample: false) is { Whole: false, Exact: true } bend
        && bend.Radius <= Math.Max(Tolerances.Linear, Tool.Tolerance(face))
        && Apexes(face).Any();

    // How far a cone's side that comes to its apex can be thickened towards its axis: the normal at the wide end's rim meets the
    // axis its radius over cos(α) away
    private static double WideEnd(Face face)
    {
        var surface = new FaceSurfaceAdaptor(face);
        Cone3D cone = surface.Cone();
        BrepTools.UVBounds(face, out _, out _, out double v0, out double v1);
        double sin = Math.Sin(cone.SemiAngle.Radians), cos = Math.Cos(cone.SemiAngle.Radians);
        return Math.Max(Math.Abs(cone.ReferenceRadius + v0 * sin), Math.Abs(cone.ReferenceRadius + v1 * sin)) / cos;
    }

    /// <summary>The thickness to build a cone's side that comes to its apex with, where <paramref name="thickness"/> is within
    /// the face's tolerance of its wide end's limit, or null: a tenth of that tolerance under the limit, the same way, as at
    /// the limit itself the rim's offset closes to a point on the axis, which the halves can't make (decision 2818).</summary>
    internal static double? PointedAtItsWideEnd(Face face, double thickness)
    {
        double wide = WideEnd(face), tolerance = Math.Max(Tolerances.Linear, Tool.Tolerance(face));
        return Math.Abs(Math.Abs(thickness) - wide) <= tolerance ? Math.Sign(thickness) * (wide - tolerance / 10) : null;
    }

    /// <summary>The error if a cone's side that comes to its apex, thickened by <paramref name="thickness"/> towards its axis,
    /// passes the axis at its wide end, or null: the normal at the wide end's rim meets the axis its radius over cos(α) away,
    /// and past that the whole offset is turned inside out (decision 2818). Within the face's tolerance of it, it builds (as
    /// a tenth of that tolerance under it, <see cref="PointedAtItsWideEnd"/>).</summary>
    internal static Diagnostic? PointedPastItsWideEnd(Face face, double thickness)
    {
        double wide = WideEnd(face);
        double asked = Math.Abs(thickness);
        if (asked <= wide + Math.Max(Tolerances.Linear, Tool.Tolerance(face)))
        {
            return null;
        }
        string size = asked.ToString("G6", CultureInfo.CurrentCulture);
        size = size == wide.ToString("G6", CultureInfo.CurrentCulture) ? asked.ToString("G15", CultureInfo.CurrentCulture) : size;
        return Diagnostic.Error(OffsetDiagnostics.TooLarge,
                                $"The thickness of {size} is too large for the conical face: the most that fits is "
                                + $"{wide.ToString("G12", CultureInfo.CurrentCulture)}, where its wide end closes to a point on its axis.")
                         .WithShapes([face])
                         // Under it the halves are built and checked, but not proved to build for every thickness: a bound
                         .WithValue(DiagnosticValue.Bound, wide);
    }

    /// <summary>The error for a cone's side that comes to its apex, thickened towards its axis, where built in two halves it
    /// failed or came out wrong (decision 2818): <c>offset.cone-apex</c>, as nothing was found too large. It gives no size:
    /// thinner may build, or may not.</summary>
    internal static Diagnostic PointedRefused(Face face) =>
        Diagnostic.Error(OffsetDiagnostics.ConeApex,
                         "The conical face comes to a point on its axis, and thickened towards its axis it couldn't be built, even "
                         + "split in two halves along the cone. A thick cone can be made as one cone less another.")
                  .WithShapes([face]);

    /// <summary>
    /// The error if the result of offsetting <paramref name="input"/>'s faces by <paramref name="distance"/>, <paramref name="result"/>, whose history <paramref name="images"/> gives, still
    /// holds a face that closes up whole short of that distance, or null. Such a face can only go, as a box's rounded edges go
    /// when it's offset inwards past their radius; one still there was offset past its centre and turned inside out.
    /// </summary>
    internal static Diagnostic? Remains(Shape input, double distance, Shape result, Func<Shape, IEnumerable<Shape>> images, string what)
    {
        double asked = Math.Abs(distance);
        foreach (Face face in input.AllFaces())
        {
            // At the limit the face goes to a line or a point, which OCCT can leave as an image that's no wrong (a rounded box's
            // edges offset by their radius)
            if (Of(face, distance, sample: false) is not { Whole: true } bend
                || asked <= bend.Radius + Math.Max(Tolerances.Linear, Tool.Tolerance(face)))
            {
                continue;
            }
            if (images(face).Any(image => image.Type == ShapeKind.Face && !image.IsSame(face) && !KeptAsItWas((Face)image, face)
                                          && result.AllFaces().Any(f => f.IsSame(image))))
            {
                return Turned(face, bend, asked, what);
            }
        }
        return null;
    }

    // Points a side of a face's parameters tried for its being turned inside out
    private const int TurnedSteps = 5;

    /// <summary>
    /// As <see cref="Remains"/>, of a result with no history, as one repaired is: the error if <paramref name="result"/>, the right
    /// way out, still holds a face of <paramref name="input"/> moved past the centre it closes up on, or null (decision 75006).
    /// </summary>
    /// <remarks>
    /// A point of such a face, moved, lies past the centre, nearer to the rest of the face it came from than the distance, so no
    /// face the offset makes rightly passes there square to the way the point moved. Which way that face faces doesn't matter, as a
    /// repair can turn it over. Points on the input's own faces, which a wall keeps, are passed over: moved by twice the radius, a
    /// face comes to lie on its own surface again. Moved so, a face can also be put back where it came from, so of a wall
    /// only the one it keeps may pass through a point of the face itself. (An offset that leaves a face where it was lacks material
    /// there, which <see cref="OffsetReach"/> says.)
    /// </remarks>
    internal static Diagnostic? TurnedOver(Shape input, IReadOnlyCollection<Face> openings, double distance, Shape result, string what)
    {
        double asked = Math.Abs(distance);
        Face[] faces = [.. input.AllFaces()];
        Face[]? made = null;
        BoundingBox[] boxes = [];
        foreach (Face face in faces)
        {
            if (openings.Any(o => o.IsSame(face)) || Of(face, distance, sample: false) is not { Whole: true } bend
                || asked <= bend.Radius + Math.Max(Tolerances.Linear, Tool.Tolerance(face)))
            {
                continue;
            }
            made ??= [.. result.AllFaces()];
            boxes = boxes.Length > 0 ? boxes : [.. made.Select(static f => f.BoundsOrThrow(optimal: false).Enlarged(Tool.Tolerance(f) + Tolerances.Linear))];
            BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
            var within = new FClass2d(face, Tolerances.Linear);
            FaceSurfaceAdaptor on = new(face, false);
            for (int i = 0; i < TurnedSteps * TurnedSteps; i++)
            {
                var at = new Point2D(u0 + (i % TurnedSteps + 0.5) * (u1 - u0) / TurnedSteps, v0 + (i / TurnedSteps + 0.5) * (v1 - v0) / TurnedSteps);
                if (within.Perform(at) != Containment.In || Normal(face, at) is not { } normal)
                {
                    continue;
                }
                Point3D point = on.Value(at.X, at.Y), moved = point + normal * distance;
                if (openings.Count > 0 && made.Where((f, k) => Passes(f, boxes[k], point, normal)).Count() > 1
                    || made.Where((f, k) => Passes(f, boxes[k], moved, normal)).Any() && !Array.Exists(faces, f => Passes(f, null, moved, null)))
                {
                    return Turned(face, bend, asked, what);
                }
            }
        }
        return null;

        // Whether a face passes through a point, square to a given way if one is given
        static bool Passes(Face face, BoundingBox? box, Point3D p, Vector3D? along) =>
            (box is not { } b || p.X >= b.Minimum.X && p.X <= b.Maximum.X && p.Y >= b.Minimum.Y && p.Y <= b.Maximum.Y && p.Z >= b.Minimum.Z && p.Z <= b.Maximum.Z)
            && Tool.Surface(face)!.TryProjectNearest(p, out var foot) && foot.Point.DistanceTo(p) <= Tool.Tolerance(face) + 10 * Tolerances.Linear
            && (along is not { } way || Normal(face, new Point2D(foot.U, foot.V)) is { } normal && Math.Abs(normal.Dot(way)) > 0.99)
            && new FClass2d(face, Tolerances.Linear).Perform(new Point2D(foot.U, foot.V)) is var state && (state == Containment.In || along is null && state == Containment.On);
    }

    // No size as a value: the face can rightly go, as a rounded box's edges do offset past their radius, so its radius isn't where
    // the operation stops working, only where this face turns inside out
    private static Diagnostic Turned(Face face, Bend bend, double asked, string what) =>
        Diagnostic.Error(OffsetDiagnostics.TooLarge,
            $"{what} is wrong: {bend.Face} was moved {asked.ToString("G6", CultureInfo.CurrentCulture)} towards its centre of curvature, past it, "
            + $"and is still there, turned inside out; the most that fits is {bend.Radius.ToString("G12", CultureInfo.CurrentCulture)}, where {bend.Where}.").WithShapes([face]);

    // Where a mitre's reach can't be worked out from the faces' normals (four faces or more at a vertex, or three whose
    // normals don't fix a point), the reach a mitre is allowed: an apex of half-angle 0.06 degrees, as an offset's (decision 1918)
    private const double MitreFallback = 1000;

    // Points along an edge between two faces at which their angle is read
    private const int EdgeSamples = 9;

    // Below this the cosine of half a mitre's angle, or the determinant of a corner's normals, doesn't fix the mitre's point
    // well (a millionth: a mitre a million times the thickness); the fallback stands for it, so no allowance passes a thousand
    // times the thickness unless the geometry proves it
    private const double WellFixed = 1e-6;

    /// <summary>
    /// How far a thickening of <paramref name="input"/> (a face or shell) by <paramref name="thickness"/> can reach from it,
    /// from its own geometry (decision 2709): the thickness with round joins, which stay within it; with mitred joins the
    /// thickness times the largest of 1, 1 / sin(α) for each cone whose apex a face comes to (α its half-angle: the offset
    /// cone's own tip), 1 / cos(φ / 2) along each edge between two faces whose normals are φ apart (the mitre of two faces,
    /// read at points along the edge), and, at a vertex three faces meet at, the distance of the point the three offsets share,
    /// per unit of thickness (the mitre of two where two of them are the same). Where four faces or more meet at a vertex, or
    /// a mitre's point isn't well fixed (two faces folded nearly flat back, three normals nearly coplanar), a thousand is
    /// allowed, as for an offset (<see cref="MitreFallback"/>), so nothing passes that unless the geometry proves it.
    /// </summary>
    internal static double ThickeningReach(Shape input, double thickness, JoinKind join)
    {
        double t = Math.Abs(thickness);
        if (join == JoinKind.Arc)
        {
            return t;
        }
        double factor = 1;
        var faces = input.AllFaces();
        foreach (var (_, cone) in Apexes(input))
        {
            factor = Math.Max(factor, 1 / Math.Sin(Math.Abs(cone.SemiAngle.Radians)));
        }
        // Each edge with the faces either side of it, and each vertex with the faces it's on
        var edgeFaces = new Dictionary<Shape, List<Face>>(global::Kerf.Engine.Topology.ShapeHasher.Instance);
        var vertexFaces = new Dictionary<Shape, List<Face>>(global::Kerf.Engine.Topology.ShapeHasher.Instance);
        foreach (Face face in faces)
        {
            foreach (Edge edge in face.AllEdges())
            {
                Add(edgeFaces, edge, face);
            }
            foreach (Vertex vertex in face.AllVertices())
            {
                Add(vertexFaces, vertex, face);
            }
        }
        foreach (var (shape, beside) in edgeFaces)
        {
            Edge edge = (Edge)shape;
            if (beside.Count != 2 || Tool.Degenerated(edge))
            {
                continue;
            }
            Curve2D? one = Tool.CurveOnSurface(edge, beside[0], out double first, out double last);
            Curve2D? two = Tool.CurveOnSurface(edge, beside[1], out _, out _);
            if (one is null || two is null)
            {
                factor = Math.Max(factor, MitreFallback);
                continue;
            }
            for (int k = 0; k < EdgeSamples; k++)
            {
                double at = first + (last - first) * k / (EdgeSamples - 1);
                if (Normal(beside[0], one.Value(at)) is not { } n1 || Normal(beside[1], two.Value(at)) is not { } n2)
                {
                    continue;
                }
                // Two planes offset by t meet t / cos(φ/2) from where they met, φ the angle between their normals
                double cosHalf = Math.Sqrt(Math.Max(0, (1 + n1.Dot(n2)) / 2));
                // Where the faces fold back on each other so far that the mitre isn't well fixed, the fallback stands for it
                factor = Math.Max(factor, cosHalf > WellFixed ? 1 / cosHalf : MitreFallback);
            }
        }
        foreach (var (shape, on) in vertexFaces)
        {
            if (on.Count < 3)
            {
                continue;
            }
            Vertex vertex = (Vertex)shape;
            factor = Math.Max(factor, on.Count == 3 ? Corner(vertex, on) : MitreFallback);
        }
        return t * factor;

        static void Add(Dictionary<Shape, List<Face>> map, Shape key, Face face)
        {
            if (!map.TryGetValue(key, out List<Face>? list))
            {
                map[key] = list = [];
            }
            if (!list.Any(f => f.IsSame(face)))
            {
                list.Add(face);
            }
        }
    }

    // The distance, per unit of thickness, from a vertex to the point the offsets of the three faces it's on share: d with
    // n_i · d = 1 for each face's normal there. Where two of the normals are the same (a face running on tangent into another
    // at the end of their edge, as a fillet's does), the three offsets meet as the two planes do, at the mitre of two; where
    // all three are, at the thickness. A vertex where a normal is undefined (a cone's apex), or whose normals don't fix a
    // point well, gets the fallback
    private static double Corner(Vertex vertex, List<Face> faces)
    {
        var n = new List<Vector3D>(3);
        for (int i = 0; i < 3; i++)
        {
            if (Normal(faces[i], Tool.Parameters(vertex, faces[i])) is not { } normal)
            {
                return MitreFallback;
            }
            // The same normal twice adds no plane
            if (!n.Any(m => m.Dot(normal) > 1 - Tolerances.AngularRadians))
            {
                n.Add(normal);
            }
        }
        if (n.Count == 1)
        {
            return 1;
        }
        if (n.Count == 2)
        {
            double cosHalf = Math.Sqrt(Math.Max(0, (1 + n[0].Dot(n[1])) / 2));
            return cosHalf > WellFixed ? 1 / cosHalf : MitreFallback;
        }
        double det = n[0].Dot(n[1].Cross(n[2]));
        if (Math.Abs(det) < WellFixed)
        {
            return MitreFallback;
        }
        // Cramer's rule, the right-hand side all ones
        Vector3D d = (n[1].Cross(n[2]) + n[2].Cross(n[0]) + n[0].Cross(n[1])) / det;
        return d.Magnitude;
    }

    // The face's outward normal (its orientation's) at a point of its parameters, unit length, or null where it is undefined
    private static Vector3D? Normal(Face face, Point2D uv)
    {
        var surface = new FaceSurfaceAdaptor(face);
        surface.D1(uv.X, uv.Y, out _, out Vector3D du, out Vector3D dv);
        Vector3D normal = du.Cross(dv);
        double length = normal.Magnitude;
        if (length < 1e-12)
        {
            return null;
        }
        return normal * ((face.Orientation == Orientation.Reversed ? -1 : 1) / length);
    }

    /// <summary>The faces of <paramref name="shape"/> that are part of a cone and come to its apex (a vertex of the face
    /// within its tolerance of it), each with its cone, placed.</summary>
    internal static IEnumerable<(Face Face, Cone3D Cone)> Apexes(Shape shape)
    {
        foreach (Face face in shape.AllFaces())
        {
            var surface = new FaceSurfaceAdaptor(face);
            if (surface.GetType() != SurfaceKind.Cone)
            {
                continue;
            }
            Cone3D cone = surface.Cone();
            Point3D apex = cone.Apex;
            if (face.AllVertices().Any(v => v.Point.DistanceTo(apex) <= Math.Max(Tolerances.Linear, Tool.Tolerance(v))))
            {
                yield return (face, cone);
            }
        }
    }

    /// <summary>
    /// The faces of <paramref name="shape"/> (but <paramref name="openings"/>, which aren't offset) whose offset by
    /// <paramref name="distance"/> with <paramref name="join"/> is cut or carried on at a point they come to, for the check of
    /// faces crossing: a cone's apex (<see cref="Apexes"/>); a pole of any other surface whose offset goes towards its axis
    /// there (<c>Offset.WayAtItsPoint</c>), where OCCT's offset is cut at the axis (review 3: a crater of revolution and a loft
    /// to a point came out with faces crossing, past a check that looked at cones only); and, with mitred joins, one whose
    /// offset goes away from its axis, where OCCT carries the face on to the axis along its own extension (review 4: a loft of
    /// coaxial circles offset 0.3 mitred came out with faces crossing, on the base too). With round joins a pole read away is
    /// capped by a sphere, proved right by the reading (a circle, the face not bending within the offset), and checking it
    /// cost 17 to 33 s where the offset took 0.005 to 0.13 s (OCCT's checker on the round cap), so it isn't checked.
    /// </summary>
    internal static IEnumerable<Face> Pointed(Shape shape, double distance, JoinKind join, IReadOnlyCollection<Face> openings)
    {
        Face[] apexes = [.. Apexes(shape).Select(static a => a.Face)];
        foreach (Face face in shape.AllFaces())
        {
            if (openings.Any(o => o.IsSame(face)))
            {
                continue;
            }
            if (apexes.Any(a => a.IsSame(face))
                || (face.AllEdges().Any(static e => e.IsDegenerate)
                    && global::Kerf.Engine.Offsets.Offset.WayAtItsPoint(face, distance) is var way
                    && (way == global::Kerf.Engine.Offsets.PointWay.Towards
                        || (way == global::Kerf.Engine.Offsets.PointWay.Away && join != JoinKind.Arc))))
            {
                yield return face;
            }
        }
    }

    /// <summary>
    /// The refusal of offsetting <paramref name="shape"/>'s faces (but <paramref name="openings"/>) by
    /// <paramref name="distance"/> where one comes to a point OCCT's offset can't be trusted across
    /// (<c>Offset.WayAtItsPoint</c>, decision 2819): <c>offset.cone-apex</c>, naming the face and saying where the point is;
    /// null where there's none. Either the way its offset goes there can't be read soundly, and OCCT would take a way by the
    /// sign of the distance, which can be silently wrong; or the point isn't round enough (review 4): its offset isn't proved a
    /// circle about an axis through it, or the face bends more tightly near it than the offset, and OCCT's cap or offset there
    /// came out a valid solid of the wrong size.
    /// </summary>
    internal static Diagnostic? PointUnread(Shape shape, double distance, IReadOnlyCollection<Face> openings, string what)
    {
        foreach (Face face in shape.AllFaces())
        {
            if (openings.Any(o => o.IsSame(face)))
            {
                continue;
            }
            var way = global::Kerf.Engine.Offsets.Offset.WayAtItsPoint(face, distance);
            if (way is not (global::Kerf.Engine.Offsets.PointWay.Unread or global::Kerf.Engine.Offsets.PointWay.NotRound))
            {
                continue;
            }
            Edge? pole = face.AllEdges().FirstOrDefault(static e => e.IsDegenerate);
            string where = pole is { } e && e.AllVertices() is { Length: > 0 } ends
                ? $" at ({Number(ends[0].Point.X)}, {Number(ends[0].Point.Y)}, {Number(ends[0].Point.Z)})"
                : "";
            string why = way == global::Kerf.Engine.Offsets.PointWay.Unread
                ? $"{what} couldn't be built: a face comes to a point{where}, and which way its offset goes there, "
                  + "away from the axis it closes about or across it, can't be told for sure: the face turns over "
                  + "near the point, leaves it along that axis, or has no single normal there. It is refused rather "
                  + "than guessed, as the wrong way gives a solid of the wrong size."
                : $"{what} couldn't be built: a face comes to a point{where} that isn't round enough for an offset "
                  + "across it: the face isn't a cone or a surface of revolution about an axis through the point, or it "
                  + "bends more tightly near the point than the offset. The offset there can't be made right, so it is "
                  + "refused. A thick pointed shape can be made as one shape less another, as a thick cone is one cone "
                  + "less another, or the point can be rounded or cut off first.";
            return Diagnostic.Error(OffsetDiagnostics.ConeApex, why).WithShapes([face]);
        }
        return null;
    }

    /// <summary>
    /// Kerf (decision 2895): the refusal of a mitred offset of <paramref name="shape"/> by <paramref name="distance"/> whose
    /// straight mitre (the owner's decision 9: each face carried on along its tangent past its edge) can't be built exactly:
    /// <c>offset.miter-not-straight</c>, naming the face and edge; null where there is none, or the join isn't mitred. Where
    /// two faces part at an edge (convex for an outward offset, concave for an inward one, not tangent), each is carried on
    /// past it to meet the other's offset. The offset carries a face on past the bounds of its parameters, along each iso's
    /// tangent there: that is the straight mitre where the edge lies on such a bound and the iso across it is square to it
    /// (a surface of revolution's rim or meridian, a sector's side, a sphere's latitude), or where the face is straight
    /// across the edge anyway (a cylinder's or cone's lines, a plane). Elsewhere (a sphere cut by an oblique plane, a
    /// freeform face cut by a Boolean, a skewed spline's side) what lies between the edge and the bound is the face's own
    /// curved continuation, OCCT's mitre, not the straight one: refused, not built wrong. Round joins build them. At an
    /// opening's edge the wall is met by the opening's own face, which isn't offset: it is checked wherever its offset falls
    /// short of that face, whichever the edge's type (decision 2899).
    /// </summary>
    internal static Diagnostic? NotStraight(Shape shape, double distance, JoinKind join, double tolerance,
                                            IReadOnlyCollection<Face> openings, string what)
    {
        if (join != JoinKind.Intersection || distance == 0)
        {
            return null;
        }
        double tol = Math.Max(tolerance, global::Kerf.Engine.Foundation.Precision.Confusion());
        double angle = 4 * Math.Asin(Math.Min(tol / (Math.Abs(distance * 0.5) + global::Kerf.Engine.Foundation.Precision.Confusion()), 1.0));
        var analyse = new global::Kerf.Engine.Offsets.Analyse(shape, angle);
        var parting = distance > 0 ? global::Kerf.Engine.Fillets.Data.TypeOfConcavity.Convex : global::Kerf.Engine.Fillets.Data.TypeOfConcavity.Concave;
        foreach (Edge edge in shape.AllEdges())
        {
            if (edge.IsDegenerate)
            {
                continue;
            }
            var types = analyse.Type(edge);
            Face[] ancestors = [.. analyse.Ancestors(edge).Select(static a => (Face)a)];
            Face? opening = ancestors.Where(f => openings.Any(o => o.IsSame(f))).Select(static f => (Face?)f).FirstOrDefault();
            // Decision 2899: at an opening's edge the wall beside it isn't met by another offset face but by the opening's own
            // face, which stays where it is: the wall is carried on past its edge wherever its offset falls short of the
            // opening, whichever the edge's type (an inward wall below a convex rim, review 1's MUST 2), and trimmed back
            // within itself, nothing carried on, where its offset reaches past it
            if (opening is null ? types.IsEmpty() || !types.Any(i => i.Type() == parting) : !FallsShort(edge, ancestors, opening.Value, distance))
            {
                continue;
            }
            foreach (Face face in ancestors)
            {
                if (openings.Any(o => o.IsSame(face)) || Tool.IsClosed(edge, face))
                {
                    continue;
                }
                if (!global::Kerf.Engine.Offsets.OffsetTool.CarriedOnStraight(face, edge, opening is not null))
                {
                    return Diagnostic.Error(OffsetDiagnostics.MiterNotStraight,
                        $"{what} couldn't be built with mitred joins: a face meets another at an edge across which it is "
                        + "curved and where it can't be carried on straight, along its tangent, exactly: the edge doesn't run "
                        + "along the face's own lines there. It is refused rather than carried on round its own curve. Round "
                        + "joins build it.").WithShapes([face, edge]);
                }
            }
        }
        return null;
    }

    // Decision 2899: whether the offset by distance of a wall (the face of ancestors that isn't the opening) falls short of the
    // opening at the edge between them anywhere along it, so the wall must be carried on past the edge to reach the opening's
    // face: its edge moved along its outward normal n by distance goes inside the opening's face, d (n . m) < 0, m the
    // opening's outward normal. Unread normals count as short
    private static bool FallsShort(Edge edge, Face[] ancestors, Face opening, double distance)
    {
        foreach (Face wall in ancestors)
        {
            if (wall.IsSame(opening))
            {
                continue;
            }
            Curve2D? onWall = Tool.CurveOnSurface(edge, wall, out double first, out double last);
            Curve2D? onOpening = Tool.CurveOnSurface(edge, opening, out double first2, out double last2);
            if (onWall is null || onOpening is null)
            {
                return true;
            }
            const int samples = 9;
            for (int k = 0; k < samples; k++)
            {
                double t = first + (last - first) * k / (samples - 1);
                double t2 = first2 + (last2 - first2) * k / (samples - 1);
                if (Normal(wall, onWall.Value(t)) is not { } n || Normal(opening, onOpening.Value(t2)) is not { } m)
                {
                    return true;
                }
                if (distance * n.Dot(m) < -1e-9)
                {
                    return true;
                }
            }
        }
        return false;
    }

    /// <summary>
    /// The face of <paramref name="input"/> coming to a cone's apex that a thickening reaching past the input's box grown by
    /// <paramref name="reach"/> passed it at, with the apex, or null if none did: the one whose axis lies most along the way
    /// <paramref name="result"/>'s box goes past (a pointed cone's offset left open runs on along its axis); null where it
    /// goes past along no cone's axis.
    /// </summary>
    internal static (Face Face, Point3D Point)? ApexPassed(Shape input, Shape result, double reach)
    {
        BoundingBox inputBox = input.BoundsOrThrow(optimal: false), resultBox = result.BoundsOrThrow(optimal: false);
        // How far past, along each axis, either side
        Vector3D past = new(Math.Max(0, Math.Max(resultBox.Maximum.X - inputBox.Maximum.X, inputBox.Minimum.X - resultBox.Minimum.X) - reach),
                            Math.Max(0, Math.Max(resultBox.Maximum.Y - inputBox.Maximum.Y, inputBox.Minimum.Y - resultBox.Minimum.Y) - reach),
                            Math.Max(0, Math.Max(resultBox.Maximum.Z - inputBox.Maximum.Z, inputBox.Minimum.Z - resultBox.Minimum.Z) - reach));
        (Face Face, Point3D Point)? best = null;
        double along = -1;
        foreach (var (face, cone) in Apexes(input))
        {
            var axis = new Vector3D(cone.CoordinateSystem.ZDirection);
            double how = Math.Abs(axis.X) * past.X + Math.Abs(axis.Y) * past.Y + Math.Abs(axis.Z) * past.Z;
            if (how > along)
            {
                (best, along) = ((face, cone.Apex), how);
            }
        }
        // Where the result goes past along no cone's axis, no cone is to blame
        return along > 0 ? best : null;
    }

    // A face a thick solid keeps as a wall, in the result as what stands for it (written into, as an edge given a pcurve): its
    // history names it modified into that, but it is the face itself, on its own surface, not its offset
    private static bool KeptAsItWas(Face image, Face face) =>
        Tool.Surface(image, out Placement at) is { } surface && ReferenceEquals(surface, Tool.Surface(face, out Placement was)) && at.IsEqual(was);

    /// <summary>How far under the distance at which two faces meet a failure is still said to be theirs: a hundredth of it.</summary>
    private const double NearlyMeet = 0.01;

    /// <summary>
    /// The error if moving <paramref name="input"/>'s faces inwards by <paramref name="distance"/> (negative) brings two planar
    /// faces facing each other across the solid together, or one to an opening facing it, or to within a hundredth of that, or
    /// null: the pair that meets first, named, or a pair that has met with the whole solid between its planes, which says why
    /// nothing is left. Two faces count only where they're opposite (their outward normals opposed),
    /// the solid lies between them, and the centre of one, carried straight across, is on the other: what is checked, not
    /// proved of every point, so it's said only of a result already found wrong or not made.
    /// </summary>
    /// <remarks>
    /// Where they meet is a size the operation can't pass only if the whole solid lies between the two planes: then past it
    /// nothing is left between them, and so nothing at all. That is carried as a <see cref="DiagnosticValue.Bound"/>; and as a
    /// <see cref="DiagnosticValue.Limit"/> where the geometry proves that everything under it leaves a solid: a solid offset
    /// (not a <paramref name="wall"/>, whose check of volume can't see a cavity under a ten-thousandth of it, so fails just
    /// under), every face flat, the solid convex, and a ball of that radius halfway between the two faces inside every face's
    /// plane. Where the solid goes on past the planes (an L's thin arm), the operation may go on past where they meet, so no
    /// size is carried. Each pair costs a few products of vectors; the two classifications and the solid's extent are found
    /// once each, for the pair that meets first, and the convexity, a product for each face and vertex, only for a limit.
    /// </remarks>
    internal static Diagnostic? FacesMeet(Shape input, IReadOnlyCollection<Face> openings, double distance, string what, bool wall,
                                          CancellationToken cancellationToken)
    {
        try
        {
            return FacesMeetChecked(input, openings, distance, what, wall, cancellationToken);
        }
        catch (Kerf.Engine.Foundation.UndecidedPointException e)
        {
            // A point the check must classify that the classifier couldn't decide: it can't vouch for the offset (decision 2941)
            return e.Diagnostic;
        }
    }

    private static Diagnostic? FacesMeetChecked(Shape input, IReadOnlyCollection<Face> openings, double distance, string what, bool wall,
                                                CancellationToken cancellationToken)
    {
        if (distance >= 0 || input.AllSolids().Length == 0)
        {
            return null;
        }
        cancellationToken = Cancellation.Effective(cancellationToken);
        double asked = -distance;
        var planes = new List<(Face Face, Point3D Centre, Direction3D Outward, bool Open, double Tolerance)>();
        bool allPlanar = true;
        foreach (Face face in input.AllFaces())
        {
            var surface = new FaceSurfaceAdaptor(face);
            if (surface.GetType() != SurfaceKind.Plane)
            {
                allPlanar = false;
                continue;
            }
            Plane3D plane = surface.Plane();
            Direction3D normal = plane.CoordinateSystem.XDirection.Cross(plane.CoordinateSystem.YDirection);
            Direction3D outward = face.Orientation == Orientation.Reversed ? normal.Reversed() : normal;
            planes.Add((face, face.CenterOfAreaOrThrow(), outward, openings.Any(o => o.IsSame(face)),
                        Math.Max(Tolerances.Linear, Tool.Tolerance(face))));
        }

        // The opposite pairs near enough to have met, by where they meet; their facing is checked after, in that order, so the
        // classifications are made only until the first that faces
        var pairs = new List<(int A, int B, double Gap, double Limit)>();
        for (int i = 0; i < planes.Count; i++)
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            for (int j = i + 1; j < planes.Count; j++)
            {
                var (a, b) = (planes[i], planes[j]);
                if ((a.Open && b.Open) || a.Outward.Dot(b.Outward) > -1 + Tolerances.AngularRadians)
                {
                    continue;
                }
                // The solid between them: b lies behind a, against a's outward normal
                double gap = new Vector3D(b.Centre, a.Centre).Dot(new Vector3D(a.Outward));
                double tolerance = a.Tolerance + b.Tolerance;
                if (gap <= tolerance)
                {
                    continue;
                }
                // Both move, and meet halfway; a face and an opening, which stays, meet at the opening
                double limit = a.Open || b.Open ? gap : gap / 2;
                if (asked >= limit * (1 - NearlyMeet) - tolerance)
                {
                    pairs.Add((i, j, gap, limit));
                }
            }
        }
        pairs.Sort(static (x, y) => x.Limit.CompareTo(y.Limit));
        // The pair that meets first, unless a pair that has met holds the whole solid between its planes, so that nothing is
        // left: that says why, where the first may be a thin arm's, past which the rest goes on (an L shrunk until its block
        // has gone, not only its arm)
        (int A, int B, double Gap, double Limit)? first = null;
        foreach (var pair in pairs)
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            var (a, b) = (planes[pair.A], planes[pair.B]);
            double tolerance = a.Tolerance + b.Tolerance;
            if (!Facing(input, a.Centre, a.Outward, b.Face, pair.Gap, tolerance) && !Facing(input, b.Centre, b.Outward, a.Face, pair.Gap, tolerance))
            {
                continue;
            }
            first ??= pair;
            if (asked < pair.Limit - tolerance)
            {
                break;
            }
            if (Between(input, a.Centre, a.Outward, pair.Gap, tolerance))
            {
                first = pair;
                break;
            }
        }
        if (first is not { } meet)
        {
            return null;
        }

        var (one, two) = (planes[meet.A], planes[meet.B]);
        double slack = one.Tolerance + two.Tolerance;
        bool opening = one.Open || two.Open;
        bool met = asked >= meet.Limit - slack;
        string at = meet.Limit.ToString("G12", CultureInfo.CurrentCulture);
        // How far apart they are left, where they haven't quite met: both moved, or one to the opening
        string left = Number(opening ? meet.Limit - asked : 2 * (meet.Limit - asked));
        string happened = opening
            ? met ? $"a face {Number(meet.Gap)} from the opening facing it reaches the opening at {at}"
                  : $"a face {Number(meet.Gap)} from the opening facing it comes within {left} of it, too close to make (it reaches it at {at})"
            : met ? $"two faces facing each other {Number(meet.Gap)} apart meet at {at}"
                  : $"two faces facing each other {Number(meet.Gap)} apart come within {left} of each other, too close to make (they meet at {at})";
        var error = Diagnostic.Error(OffsetDiagnostics.FacesMeet, $"{what} can't be made: moved inwards by {Number(asked)}, {happened}")
                              .WithShapes([one.Face, two.Face]);
        if (!Between(input, one.Centre, one.Outward, meet.Gap, slack))
        {
            // The solid goes on past them, which can go on being offset after the material between them has gone
            return error with { Message = error.Message + "." };
        }
        // A limit only where nothing else can close up first: a convex solid of flat faces, which holds the ball of that radius
        // halfway between the two, holds it at every smaller distance too
        Point3D halfway = one.Centre.Translated(new Vector3D(one.Outward) * (-meet.Gap / 2));
        if (!wall && !opening && allPlanar && Holds(planes, input, halfway, meet.Limit, slack))
        {
            return (error with { Message = error.Message + ", so the most that fits is just under that." })
                .WithValue(DiagnosticValue.Limit, meet.Limit);
        }
        return (error with { Message = error.Message + ", so no more than that can fit, and less may not either." })
            .WithValue(DiagnosticValue.Bound, meet.Limit);
    }

    // Whether a convex solid of flat faces holds the ball of radius about centre, within tolerance: every vertex is behind every
    // face's plane, so the solid is the planes' half-spaces, and the centre is that far behind each
    private static bool Holds(List<(Face Face, Point3D Centre, Direction3D Outward, bool Open, double Tolerance)> planes, Shape input,
                              Point3D centre, double radius, double tolerance)
    {
        Point3D[] corners = [.. input.AllVertices().Select(static v => v.Point)];
        foreach (var plane in planes)
        {
            var outward = new Vector3D(plane.Outward);
            if (new Vector3D(plane.Centre, centre).Dot(outward) > -(radius - tolerance)
                || corners.Any(p => new Vector3D(plane.Centre, p).Dot(outward) > tolerance + plane.Tolerance))
            {
                return false;
            }
        }
        return true;
    }

    // Whether the whole of the solid lies between a face's plane and the one parallel to it gap behind, within tolerance: then
    // past where they meet nothing of it is left. A straight edge's extremes are its vertices; a curved edge or face is held to
    // its tight box's corners. That box is the extremes a numerical search found (sampled, then refined: decisions 2851 and
    // 2747), not a proved bound: it may understate a curve by the search's slack, and only so much of that as the two faces'
    // tolerances allow is absorbed here, so a curve the search undershoots by more could pass where it reaches past
    private static bool Between(Shape input, Point3D onPlane, Direction3D outward, double gap, double tolerance)
    {
        var inward = new Vector3D(outward) * -1;
        bool Within(Point3D p)
        {
            double depth = new Vector3D(onPlane, p).Dot(inward);
            return depth >= -tolerance && depth <= gap + tolerance;
        }
        bool BoxWithin(BoundingBox box) =>
            box.IsEmpty || (Within(box.Minimum) && Within(box.Maximum)
                            && Within(new Point3D(box.Minimum.X, box.Minimum.Y, box.Maximum.Z)) && Within(new Point3D(box.Minimum.X, box.Maximum.Y, box.Minimum.Z))
                            && Within(new Point3D(box.Maximum.X, box.Minimum.Y, box.Minimum.Z)) && Within(new Point3D(box.Maximum.X, box.Maximum.Y, box.Minimum.Z))
                            && Within(new Point3D(box.Maximum.X, box.Minimum.Y, box.Maximum.Z)) && Within(new Point3D(box.Minimum.X, box.Maximum.Y, box.Maximum.Z)));
        foreach (Edge edge in input.AllEdges())
        {
            bool straight = !edge.IsDegenerate && new EdgeCurveAdaptor(edge).GetType() == CurveKind.Line;
            if (straight ? !edge.AllVertices().All(v => Within(v.Point)) : !BoxWithin(edge.BoundsOrThrow(optimal: true)))
            {
                return false;
            }
        }
        foreach (Face face in input.AllFaces())
        {
            if (new FaceSurfaceAdaptor(face).GetType() != SurfaceKind.Plane && !BoxWithin(face.BoundsOrThrow(optimal: true)))
            {
                return false;
            }
        }
        return true;
    }

    // Whether the centre of a face, carried across the gap against its outward normal, lands on the other face, with the solid
    // between them at the halfway point
    private static bool Facing(Shape input, Point3D centre, Direction3D outward, Face to, double gap, double tolerance)
    {
        Vector3D inward = new Vector3D(outward) * -1;
        Point3D across = centre.Translated(inward * gap), halfway = centre.Translated(inward * (gap / 2));
        // Kerf (decision 3336): the face alone is in no shell, so the classifier never walked it and called the point off
        // it unless within 1e-12; LooseFaces tests it, and where it can't, the check can't vouch for the offset (2941)
        bool onTo = global::Kerf.Engine.Classification.LooseFaces.IsOn(to, across, tolerance)
                    ?? throw new Kerf.Engine.Foundation.UndecidedPointException(Diagnostic.Error(MeasurementDiagnostics.ClassificationUnknown,
                        "Whether a face's centre carried across the solid lands on the face facing it couldn't be decided: its distance from that face couldn't be computed."));
        return onTo && global::Kerf.Engine.Classification.KeptClassifiers.Decided(input, halfway, tolerance) == Containment.In;
    }

    // From a point to the nearest point of an axis
    private static Vector3D ToAxis(in Point3D point, in Point3D origin, in Direction3D direction)
    {
        Vector3D axis = new(direction);
        Vector3D from = new(origin, point);
        return (axis * from.Dot(axis)) - from;
    }

    internal static string Number(double value) => value.ToString("G6", CultureInfo.CurrentCulture);

    private static string Capital(string text) => char.ToUpperInvariant(text[0]) + text[1..];
}
