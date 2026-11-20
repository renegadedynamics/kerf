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
        Vector3D moving = du.Crossed(dv) * way;
        switch (kind)
        {
            case SurfaceKind.Cylinder:
            {
                Cylinder3D cylinder = surface.Cylinder();
                double radius = cylinder.Radius;
                return moving.Dot(ToAxis(point, cylinder.Position.Location, cylinder.Position.Direction)) > 0
                    ? new Bend(radius, Whole: true, Exact: true, $"the cylindrical face of radius {Number(radius)}", "it closes up on its axis")
                    : null;
            }
            case SurfaceKind.Sphere:
            {
                Sphere3D sphere = surface.Sphere();
                return moving.Dot(new Vector3D(point, sphere.Location)) > 0
                    ? new Bend(sphere.Radius, Whole: true, Exact: true, $"the spherical face of radius {Number(sphere.Radius)}", "it closes up at its centre")
                    : null;
            }
            case SurfaceKind.Cone:
            {
                Cone3D cone = surface.Cone();
                if (moving.Dot(ToAxis(point, cone.Position.Location, cone.Position.Direction)) <= 0)
                {
                    return null;
                }
                // The radius at v is RefRadius + v sin(α); the normal meets the axis at that over cos(α)
                double sin = Math.Sin(cone.SemiAngle), cos = Math.Cos(cone.SemiAngle);
                double r0 = cone.RefRadius + v0 * sin, r1 = cone.RefRadius + v1 * sin;
                double radius = r0 * r1 <= 0 ? 0 : Math.Min(Math.Abs(r0), Math.Abs(r1)) / cos;
                return new Bend(radius, Whole: false, Exact: true, "the conical face", "its narrow end closes to a point on its axis");
            }
            case SurfaceKind.Torus:
            {
                Torus3D torus = surface.Torus();
                double major = torus.MajorRadius, minor = torus.MinorRadius;
                Vector3D axis = new(torus.Position.Direction);
                Vector3D across = new Vector3D(torus.Location, point);
                across -= axis * across.Dot(axis);
                if (across.Magnitude > 1e-12)
                {
                    Point3D core = torus.Location.Translated(across * (major / across.Magnitude));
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
        double tolerance = Math.Max(Tolerances.Confusion, Tool.Tolerance(face));
        double sharpest = 0;
        Point3D at = default;
        var props = new SLProps(surface, 2, Tolerances.Confusion);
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
        double tolerance = Math.Max(Tolerances.Confusion, Tool.Tolerance(face));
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
        var error = Diagnostic.Error(OffsetOperations.TooLarge, message).WithShapes([face]);
        // The limit as a number where the surface's own geometry gives it; a freeform face's is only what the samples found
        return bend.Exact ? error.WithValue(DiagnosticValue.Limit, bend.Radius) : error;
    }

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
                || asked <= bend.Radius + Math.Max(Tolerances.Confusion, Tool.Tolerance(face)))
            {
                continue;
            }
            if (images(face).Any(image => image.Type == ShapeType.Face && !image.IsSame(face) && result.AllFaces().Any(f => f.IsSame(image))))
            {
                string most = bend.Radius.ToString("G12", CultureInfo.CurrentCulture);
                return Diagnostic.Error(OffsetOperations.TooLarge,
                    $"{what} is wrong: {bend.Face} was moved {asked.ToString("G6", CultureInfo.CurrentCulture)} towards its centre of curvature, past it, "
                    + $"and is still there, turned inside out; the most that fits is {most}, where {bend.Where}.").WithShapes([face])
                    .WithValue(DiagnosticValue.Limit, bend.Radius);
            }
        }
        return null;
    }

    /// <summary>
    /// The error if moving <paramref name="input"/>'s faces inwards by <paramref name="distance"/> (negative) brings two planar
    /// faces facing each other across the solid together, or one to an opening facing it, or null: the pair that meets first,
    /// named, with where it meets as the <see cref="DiagnosticValue.Limit"/>. Two faces count only where they're opposite
    /// (their outward normals opposed), the solid lies between them, and the centre of one, carried straight across, is on
    /// the other: what is checked, not proved of every point, so it's said only of a result already found wrong.
    /// </summary>
    internal static Diagnostic? FacesMeet(Shape input, IReadOnlyCollection<Face> openings, double distance, string what)
    {
        if (distance >= 0 || input.AllSolids().Length == 0)
        {
            return null;
        }
        double asked = -distance;
        var planes = new List<(Face Face, Point3D Centre, Direction3D Outward, bool Open, double Tolerance)>();
        foreach (Face face in input.AllFaces())
        {
            var surface = new FaceSurfaceAdaptor(face);
            if (surface.GetType() != SurfaceKind.Plane)
            {
                continue;
            }
            Plane3D plane = surface.Plane();
            Direction3D normal = plane.Position.XDirection.Crossed(plane.Position.YDirection);
            Direction3D outward = face.Orientation == Orientation.Reversed ? normal.Reversed() : normal;
            planes.Add((face, face.CentreOfArea(), outward, openings.Any(o => o.IsSame(face)),
                        Math.Max(Tolerances.Confusion, Tool.Tolerance(face))));
        }

        (int A, int B, double Gap, double Limit)? first = null;
        for (int i = 0; i < planes.Count; i++)
        {
            for (int j = i + 1; j < planes.Count; j++)
            {
                var (a, b) = (planes[i], planes[j]);
                if ((a.Open && b.Open) || a.Outward.Dot(b.Outward) > -1 + Tolerances.Angular)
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
                if (asked < limit - tolerance || (first is { } found && limit >= found.Limit)
                    || (!Facing(input, a.Centre, a.Outward, b.Face, gap, tolerance) && !Facing(input, b.Centre, b.Outward, a.Face, gap, tolerance)))
                {
                    continue;
                }
                first = (i, j, gap, limit);
            }
        }
        if (first is not { } meet)
        {
            return null;
        }
        var (one, two) = (planes[meet.A], planes[meet.B]);
        string most = meet.Limit.ToString("G12", CultureInfo.CurrentCulture);
        string message = one.Open || two.Open
            ? $"{what} can't be made: moved inwards by {Number(asked)}, a face {Number(meet.Gap)} from the opening facing it reaches the opening, so the most that fits is less than {most}."
            : $"{what} can't be made: moved inwards by {Number(asked)}, two faces facing each other {Number(meet.Gap)} apart meet at {most}, so the most that fits is less than that.";
        return Diagnostic.Error(OffsetOperations.FacesMeet, message).WithShapes([one.Face, two.Face]).WithValue(DiagnosticValue.Limit, meet.Limit);
    }

    // Whether the centre of a face, carried across the gap against its outward normal, lands on the other face, with the solid
    // between them at the halfway point
    private static bool Facing(Shape input, Point3D centre, Direction3D outward, Face to, double gap, double tolerance)
    {
        Vector3D inward = new Vector3D(outward) * -1;
        Point3D across = centre.Translated(inward * gap), halfway = centre.Translated(inward * (gap / 2));
        return to.IsOnFace(across, tolerance) && input.ClassifyPoint(halfway, tolerance) == Containment.In;
    }

    // From a point to the nearest point of an axis
    private static Vector3D ToAxis(in Point3D point, in Point3D origin, in Direction3D direction)
    {
        Vector3D axis = new(direction);
        Vector3D from = new(origin, point);
        return (axis * from.Dot(axis)) - from;
    }

    private static string Number(double value) => value.ToString("G6", CultureInfo.CurrentCulture);

    private static string Capital(string text) => char.ToUpperInvariant(text[0]) + text[1..];
}
