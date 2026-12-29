// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Healing;

namespace Kerf.Modeling;

/// <summary>
/// The shapes more than one object or operation builds the same way (decision 3039): the topology factories D3 deleted
/// from the public API whose code is shared, kept here, internal, so that no object copies another's (the owner's rule:
/// inline a factory into its one user, keep it where inlining would duplicate it). Each is named for what it makes.
/// The tests never call these: they use the public routes (an object's <c>Make</c>, an operation, a kernel factory), and
/// a guard reads the test assembly's metadata to keep it so, with one exception until K14, the twisted extrusion, which has
/// no public route in 0.11.0.
/// </summary>
internal static class ShapeBuilders
{
    // The sizes and distances at which the arithmetic of a plain primitive is far from the kernel's tolerance (1e-7): the
    // smallest is 10,000 of it, and at the largest a coordinate's rounding is 1e-11
    private const double LeastSize = 1e-3, MostSize = 1e5;

    /// <summary>Whether every size given is one a plain shape is right by construction at (kernel decision 88207).</summary>
    internal static bool OrdinarySizes(params ReadOnlySpan<double> sizes)
    {
        foreach (double size in sizes)
            if (!(size >= LeastSize && size <= MostSize))
                return false;
        return true;
    }

    /// <summary>
    /// <paramref name="made"/>, a plain primitive the step running made of the sizes given: where each is ordinary, it is right by
    /// construction (<see cref="WarningLog.ByConstruction"/>). Its faces are planes and quadrics bounded by the lines and circles they
    /// meet in, joined as the same few statements join them whatever the sizes, so no outline is left open; it has
    /// nothing fitted, so its tolerances are the least there are; and no two of its faces meet but along those edges.
    /// </summary>
    internal static T Plainly<T>(this T made, string what, params ReadOnlySpan<double> sizes)
    {
        if (OrdinarySizes(sizes))
        {
            (double least, double most) = (double.PositiveInfinity, 0.0);
            foreach (double size in sizes)
                (least, most) = (Math.Min(least, size), Math.Max(most, size));
            WarningLog.ByConstruction($"it is {what}, which how it is built can't give the fault", least, most);
        }
        return made;
    }

    /// <summary>As <see cref="Plainly{T}(T, string, ReadOnlySpan{double})"/>, where it is <paramref name="plain"/>.</summary>
    internal static T Plainly<T>(this T made, string what, bool plain, params ReadOnlySpan<double> sizes) =>
        plain ? made.Plainly(what, sizes) : made;

    /// <summary>
    /// How much of a turn a primitive swept about its axis is, for <see cref="Plainly{T}(T, string, bool, ReadOnlySpan{double})"/>: 1 for a whole one, or else
    /// the least of 1 and the angle, in radians, between its two ends, on either side of the axis; 0 where that is under a degree. The ends are flat and
    /// meet in the axis alone, or, where it isn't theirs (a ring's), nowhere, so they give no other two faces to go through each other; times the
    /// least distance from the axis, it says how far apart they stand.
    /// </summary>
    internal static double Spread(Angle? sweep)
    {
        double turn = sweep?.Degrees ?? 360;
        return IsWhole(sweep) ? 1 : turn is >= 1 and <= 359 ? Math.Min(1, Math.Min(turn, 360 - turn) * Constants.DegToRad) : 0;
    }

    /// <summary>Whether a primitive is swept all the way round its axis.</summary>
    internal static bool IsWhole(Angle? sweep) => sweep is null or { Degrees: 360 };

    /// <summary>
    /// The same of a ball of radius 1 cut off level at two latitudes, in degrees: the least of its cuts' radii and its height, or 0 where one is within a degree of
    /// a pole. A cut is flat and square to the axis, so two are apart, and each meets the ball in its own circle.
    /// </summary>
    internal static double Between(double least, double most)
    {
        if (!(least is -90 or >= -89 && most is 90 or <= 89 && most > least))
            return 0;
        double height = Math.Sin(most * Constants.DegToRad) - Math.Sin(least * Constants.DegToRad);
        return Math.Min(Math.Min(1, height), Math.Min(least == -90 ? 1 : Math.Cos(least * Constants.DegToRad), most == 90 ? 1 : Math.Cos(most * Constants.DegToRad)));
    }

    /// <summary>
    /// Whether a wedge is right by construction along one of its two ways, for <see cref="Plainly{T}(T, string, bool, ReadOnlySpan{double})"/>:
    /// <paramref name="size"/> at its foot, from <paramref name="least"/> to <paramref name="most"/> at its top, <paramref name="height"/> above. It is
    /// the hull of two level rectangles, so each of its faces is flat (two of its edges are parallel) and has the rest of it on one side: no two go through each
    /// other. None may lean past ten to one, nor two meet in a ridge sharper than one in a hundred, so that they part at once from the edge they share.
    /// </summary>
    internal static bool OrdinaryWedge(double size, double least, double most, double height) =>
        (most - least >= LeastSize || most == least && size >= 0.01 * height)
        && Math.Abs(least) <= 10 * height && Math.Abs(size - most) <= 10 * height && Math.Max(Math.Abs(least), Math.Abs(most)) <= MostSize;

    // Before D3, the public Edge.MakeLine
    /// <summary>A line between two points.</summary>
    internal static Edge LineEdge(Point3D point1, Point3D point2)
    {
        var p1 = point1;
        var p2 = point2;
        var line = Edge.Line(p1, p2);
        if (!line.TryKeep(out var edge))
            throw new LayerArgumentException($"Can't make a line from {point1} to {point2}: {line.Error!.Message}");
        return edge;
    }

    // Before D3, the public Edge.MakeCircle
    /// <summary>A circle, or an arc of one, centred on the plane's origin (default XY).</summary>
    /// <remarks>Left null, <paramref name="startAngle"/> 360° (2π radians), <paramref name="endAngle"/> 360° (2π radians).</remarks>
    internal static Edge CircularEdge(double radius, Frame3D? plane = null, Angle? startAngle = null, Angle? endAngle = null,
                                  AngularDirection angularDirection = AngularDirection.Counterclockwise)
    {
        Checks.Size(radius, "A circle's radius");
        Frame3D planeFrame = plane ?? Frame3D.XY;
        var ax2 = planeFrame;
        var circle = new Circle3D(ax2, radius);
        if ((startAngle?.Degrees ?? 360.0) == (endAngle?.Degrees ?? 360.0))   // a full circle
            return Failures.Get(Edge.Circle(circle), () => "circle");
        bool ccw = angularDirection == AngularDirection.Counterclockwise;
        var (start, end) = ccw ? ((startAngle?.Degrees ?? 360.0), (endAngle?.Degrees ?? 360.0)) : ((endAngle?.Degrees ?? 360.0), (startAngle?.Degrees ?? 360.0));
        var arc = Failures.Get(TrimmedCurve3D.Arc(circle, Angle.FromDegrees(start), Angle.FromDegrees(end), ccw), () => "arc of circle");
        return EdgeExtensions.FromCurve(arc);
    }

    // Before D3, the public Edge.MakeEllipse
    /// <summary>An ellipse, or an arc of one, centred on the plane's origin (default XY).</summary>
    /// <remarks>Left null, <paramref name="startAngle"/> 360° (2π radians), <paramref name="endAngle"/> 360° (2π radians).</remarks>
    internal static Edge EllipticalEdge(double xRadius, double yRadius, Frame3D? plane = null, Angle? startAngle = null, Angle? endAngle = null,
                                   AngularDirection angularDirection = AngularDirection.Counterclockwise)
    {
        Checks.Size(xRadius, "An ellipse's X radius");
        Checks.Size(yRadius, "An ellipse's Y radius");
        Frame3D planeFrame = plane ?? Frame3D.XY;
        var origin = planeFrame.Origin;
        var zDir = planeFrame.ZDirection.ToDirection();
        var ax1 = new Axis3D(origin, zDir);
        var ax2 = planeFrame;
        double correction;
        Ellipse3D ellipse;
        if (yRadius > xRadius)
        {
            // OCCT wants the major radius first: swap the radii and turn the ellipse a quarter turn
            correction = 90.0 * Constants.DegToRad;
            var swapped = new Ellipse3D(ax2, yRadius, xRadius);
            ellipse = swapped.Rotated(ax1, Angle.FromRadians(correction));
        }
        else
        {
            correction = 0.0;
            ellipse = new Ellipse3D(ax2, xRadius, yRadius);
        }
        {
            if ((startAngle?.Degrees ?? 360.0) == (endAngle?.Degrees ?? 360.0))   // a full ellipse
                return EdgeExtensions.FromCurve(new EllipseCurve3D(ellipse));
            double a1 = (startAngle?.Degrees ?? 360.0) * Constants.DegToRad - correction;
            double a2 = (endAngle?.Degrees ?? 360.0) * Constants.DegToRad - correction;
            double alpha1, alpha2;
            bool sense;
            if (angularDirection == AngularDirection.Counterclockwise)
            {
                if (a2 <= a1)
                    a2 += 2 * Math.PI;
                (sense, alpha1, alpha2) = (true, a1, a2);
            }
            else
            {
                if (a2 >= a1)
                    a2 -= 2 * Math.PI;
                (sense, alpha1, alpha2) = (false, a2, a1);
            }
            var arc = Failures.Get(TrimmedCurve3D.Arc(ellipse, Angle.FromRadians(alpha1), Angle.FromRadians(alpha2), sense), () => "arc of ellipse");
            return EdgeExtensions.FromCurve(arc);
        }
    }

    // Before D3, the public Edge.MakeSpline
    /// <summary>A spline interpolated through points.</summary>
    /// <param name="points">The points the spline passes through.</param>
    /// <param name="tangents">The start and end tangents, or one for each point (null where it isn't given).</param>
    /// <param name="periodic">Make a periodic curve.</param>
    /// <param name="parameters">The parameter at each point (one more if periodic).</param>
    /// <param name="scale">Scale the tangents to the derivative of the Lagrange interpolation, using only their direction.</param>
    /// <param name="tolerance">How close points and how short tangents may be.</param>
    internal static Edge SplineEdge(IReadOnlyList<Point3D> points, IReadOnlyList<Vector3D?>? tangents = null, bool periodic = false,
                                  IReadOnlyList<double>? parameters = null, bool scale = true, double tolerance = 1e-6) =>
        EdgeExtensions.FromCurve(SplineCurve(points, tangents, periodic, parameters, scale, tolerance));

    /// <summary>The curve of <see cref="SplineEdge"/>.</summary>
    internal static BSplineCurve3D SplineCurve(IReadOnlyList<Point3D> points, IReadOnlyList<Vector3D?>? tangents = null, bool periodic = false,
                                               IReadOnlyList<double>? parameters = null, bool scale = true, double tolerance = 1e-6)
    {
        var pnts = points.Select(p => p).ToArray();
        if (parameters is not null && parameters.Count != points.Count + (periodic ? 1 : 0))
            throw new LayerArgumentException(
                "There must be one parameter for each interpolation point (plus one if periodic), or none specified. "
                + $"Parameter count: {parameters.Count}, point count: {points.Count}");
        System.Collections.Immutable.ImmutableArray<Vector3D> tangentArray = [];
        if (tangents is { Count: > 0 })
        {
            if (tangents.Count == 2 && points.Count != 2)
                // The start and end tangents only
                tangentArray = [tangents[0] ?? Vector3D.Zero, tangents[1] ?? Vector3D.Zero];
            else
            {
                if (tangents.Count != points.Count)
                    throw new LayerArgumentException(
                        "There must be one tangent for each interpolation point, or just two end point tangents. "
                        + $"Tangent count: {tangents.Count}, point count: {points.Count}");
                // A missing tangent is a zero one, which the kernel leaves free
                tangentArray = [.. tangents.Select(t => t ?? Vector3D.Zero)];
            }
        }
        var options = new InterpolationOptions
        {
            Periodic = periodic,
            Tangents = tangentArray,
            ScaleTangents = scale,
            Parameters = parameters is null ? [] : [.. parameters],
            Tolerance = tolerance,
        };
        var interpolated = BSplineCurve3D.Interpolate(pnts, options);
        if (!interpolated.TryKeep(out var curve))
            throw Failures.Expected(ModelingDiagnostics.SplineFailed, "No B-spline passes through the points.", interpolated.Diagnostics);
        return curve;
    }

    // Before D3, the public Edge.MakeThreePointArc
    /// <summary>A circular arc through three points.</summary>
    internal static Edge ThreePointArcEdge(Point3D point1, Point3D point2, Point3D point3)
    {
        var p1 = point1;
        var p2 = point2;
        var p3 = point3;
        return EdgeExtensions.FromCurve(Failures.Get(TrimmedCurve3D.ArcThrough(p1, p2, p3), () => "three-point arc"));
    }

    // Before D3, the public Edge.MakeTangentArc
    /// <summary>A circular arc from <paramref name="start"/>, leaving in the direction of <paramref name="tangent"/>, to <paramref name="end"/>.</summary>
    internal static Edge TangentArcEdge(Point3D start, Vector3D tangent, Point3D end)
    {
        var p1 = start;
        var t = tangent;
        var p2 = end;
        return EdgeExtensions.FromCurve(Failures.Get(TrimmedCurve3D.ArcFromTangent(p1, t, p2), () => "tangent arc"));
    }

    // Before D3, the public Edge.MakeHelix
    /// <summary>
    /// A helix of a given pitch, height and radius, on a cylinder or, with a <paramref name="coneAngle"/>, on a cone. The pitch
    /// is measured along the axis, as the height is, on a cone too (decision 87602).
    /// </summary>
    internal static Edge HelixEdge(double pitch, double height, double radius, Point3D? center = null, Vector3D? normal = null,
                                 Angle coneAngle = default, bool leftHanded = false)
    {
        var c = (center ?? new Point3D(0, 0, 0));
        var n = (normal ?? new Vector3D(0, 0, 1)).ToDirection();
        var ax3 = new CoordinateSystem(c, n);
        // The surface the helix is wrapped around
        Surface surface = coneAngle.Degrees == 0.0
            ? new CylindricalSurface(ax3, radius)
            : new ConicalSurface(ax3, coneAngle, radius);
        // A segment in the surface's (u, v) domain. A cone's v runs along its slope, so both the pitch and the height, which
        // are along the axis, are longer there
        var cos = Math.Cos(coneAngle.Degrees * Constants.DegToRad);
        var lineDir = new Vector3D((leftHanded ? -1 : 1) * 2 * Math.PI, pitch / cos, 0).Normalized();
        var lineLength = height / lineDir.Y / cos;
        var origin2d = new Point2D(0, 0);
        var dir2d = new Direction2D(lineDir.X, lineDir.Y);
        var line = new LineCurve2D(origin2d, dir2d);
        var curve = new TrimmedCurve2D(line, 0, lineLength, true, true);
        // Wrap the segment around the surface, then give the edge its 3D curve
        var onSurface = Failures.Get(Edge.FromCurve(curve, surface, computeCurve3D: false), () => "helix");
        // Its 3D curve, as build123d builds it (whether or not that fully succeeds)
        var edge = Failures.Get(onSurface.WithCurves3D(1e-9, Continuity.C1, 14, 2000), () => "helix").Shape;
        return (Edge)edge;
    }

    // Before D3, the public Edge.FromAxis
    /// <summary>An infinite line along an axis.</summary>
    internal static Edge AxisEdge(Axis3D axis)
    {
        var pnt = axis.Origin;
        var dir = axis.Direction.ToDirection();
        var line = new LineCurve3D(pnt, dir);
        return EdgeExtensions.FromCurve(line);
    }

    // Before D3, the public Wire.MakeCircle
    /// <summary>A circle centred on the plane's origin (default XY).</summary>
    internal static Wire CircleWire(double radius, Frame3D? plane = null) => WireExtensions.MakeWireOrEmpty([ShapeBuilders.CircularEdge(radius, plane)]);

    // Before D3, the public Wire.MakePolygon
    /// <summary>A polygon through points, closed unless <paramref name="close"/> is false.</summary>
    internal static Wire PolygonWire(IEnumerable<Point3D> vertices, bool close = true)
    {
        var vectors = vertices.ToList();
        var gap = (vectors[0] - vectors[^1]).Magnitude;
        if (gap > Constants.Tolerance && close)
            vectors.Add(vectors[0]);
        else if (gap > 0 && close && vectors.Count > 2)
            vectors[^1] = vectors[0];   // ends within tolerance close at the first point, not left open (decision 1994)
        var points = vectors.Select(v => v).ToArray();
        return Failures.Get(Wire.Polygon(points), () => "polygon");
    }

    // Before D3, the public Wire.OrderChamferEdges
    /// <summary>The two edges at a chamfered corner, the reference edge first if there is one.</summary>
    internal static (Edge, Edge) ChamferEdgesInOrder(Edge? referenceEdge, (Edge, Edge) edges)
    {
        if (referenceEdge is null)
            return edges;
        var (edge1, edge2) = edges;
        if (referenceEdge is { } r1 && edge1.IsSame(r1))
            return (edge1, edge2);
        if (referenceEdge is { } r2 && edge2.IsSame(r2))
            return (edge2, edge1);
        throw new LayerArgumentException("The reference edge isn't one of the two edges that meet at a corner being chamfered: give an edge at each corner, or no reference.", "reference");
    }

    // Before D3, the public Face.MakeRect
    /// <summary>A rectangle centred on the plane's origin (default XY).</summary>
    internal static Face RectangleFace(double width, double height, Frame3D? plane = null)
    {
        Frame3D planeFrame = plane ?? Frame3D.XY;
        var pln = new Plane3D(new CoordinateSystem(planeFrame));
        var bounds = (new Interval(-width * 0.5, width * 0.5), new Interval(-height * 0.5, height * 0.5));
        return Failures.Get(Face.FromSurface(new PlaneSurface(pln), bounds), () => "rectangle");
    }

    /// <summary>
    /// A square of the plane that reaches at least <paramref name="reach"/> each way from the point of the plane nearest
    /// <paramref name="middle"/>: a stand-in for the plane beside something round <paramref name="middle"/>. A plane has no
    /// edges, so where its origin lies in it mustn't matter (decision 3651).
    /// </summary>
    internal static Face PlaneFaceAbout(Frame3D plane, Point3D middle, double reach)
    {
        var nearest = middle - plane.ZDirection * (middle - plane.Origin).Dot(plane.ZDirection);
        return RectangleFace(2 * reach, 2 * reach, plane.WithOrigin(nearest));
    }

    // Before D3, the public Shell.Sweep
    /// <summary>A 1D profile swept along a 1D path.</summary>
    internal static Shell SweptShell(Shape profile, Wire path, SweepOptions options)
    {
        var profileWire = WireExtensions.MakeWireOrEmpty(profile.Edges());
        var pathWire = WireExtensions.MakeWireOrEmpty(path.OrderEdges());
        // Not closed into a solid
        options = options with { MakeSolid = false };
        var built = Failures.GetSwept(Sweeps.Sweep(profileWire, pathWire, options), () => "sweep");
        return (Shell)CleanKeepingValid(built.Shape);
    }

    // A sweep's result, or an extrusion's or a revolution's up to a target, cleaned, unless cleaning would make it invalid (ACT review 2: a closed path whose closing join turns
    // below the join tolerance came back unorientable, a solid, or as one face, a shell, once its near-coplanar faces there
    // were unified); then as swept, saying it wasn't cleaned. Never an invalid shape as made: one that comes from the kernel
    // invalid is refused (kerf.invalid-result), solid or shell (review 3: the shell's own clean went unchecked)
    internal static Shape CleanKeepingValid(Shape swept)
    {
        var cleaned = swept.Clean();
        if (cleaned.IsValid)
            return cleaned;
        var report = swept.Validate();
        if (!report.IsValid)
            throw Failures.Invalid(swept, report, "the result");
        WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.NotCleaned,
            $"Unable to clean {swept.Describe()}: cleaning it made it invalid, so it is kept as it was made, with its extra faces").WithShapes(swept));
        return swept;
    }

    // Before D3, the public Solid.MakeBox
    /// <summary>A box from the plane's origin (default XY), extending along each of its positive axes.</summary>
    internal static Solid BoxSolid(double length, double width, double height, Frame3D? plane = null) =>
        Failures.Doing(() => $"box {Formatting.Number(length)} × {Formatting.Number(width)} × {Formatting.Number(height)}", () =>
        {
            var ax2 = (plane ?? Frame3D.XY);
            return Failures.Get(Solid.Box(length, width, height, ax2), () => "box").Shape;
        });

    // Before D3, the public Solid.MakeCone
    /// <summary>A full or partial cone from the plane's origin (default XY).</summary>
    /// <remarks>Left null, <paramref name="angle"/> 360° (2π radians).</remarks>
    internal static Solid ConeSolid(double bottomRadius, double topRadius, double height, Frame3D? plane = null, Angle? angle = null) =>
        Failures.Doing(() => $"cone of radii {Formatting.Number(bottomRadius)} and {Formatting.Number(topRadius)}, height {Formatting.Number(height)}", () =>
        {
            var ax2 = (plane ?? Frame3D.XY);
            return Failures.Get(Solid.Cone(bottomRadius, topRadius, height, ax2, Angle.FromDegrees((angle?.Degrees ?? 360))),
                                          () => "cone").Shape;
        });

    // Before D3, the public Solid.MakeCylinder
    /// <summary>A full or partial cylinder with its base centred on the plane's origin (default XY).</summary>
    /// <remarks>Left null, <paramref name="angle"/> 360° (2π radians).</remarks>
    internal static Solid CylinderSolid(double radius, double height, Frame3D? plane = null, Angle? angle = null) =>
        Failures.Doing(() => $"cylinder of radius {Formatting.Number(radius)}, height {Formatting.Number(height)}", () =>
        {
            var ax2 = (plane ?? Frame3D.XY);
            return Failures.Get(Solid.Cylinder(radius, height, ax2, Angle.FromDegrees((angle?.Degrees ?? 360))),
                                          () => "cylinder").Shape;
        });

    // Before D3, the public Solid.MakeSphere
    /// <summary>A full or partial sphere centred on the plane's origin (default XY).</summary>
    /// <remarks>Left null, <paramref name="minLatitude"/> -90° (−π/2 radians), <paramref name="maxLatitude"/> 90° (π/2 radians), <paramref name="sweepAngle"/> 360° (2π radians).</remarks>
    internal static Solid SphereSolid(double radius, Frame3D? plane = null, Angle? minLatitude = null, Angle? maxLatitude = null, Angle? sweepAngle = null) =>
        Failures.Doing(() => $"sphere of radius {Formatting.Number(radius)}", () =>
        {
            var ax2 = (plane ?? Frame3D.XY);
            var options = new SphereOptions
            {
                MinLatitude = Angle.FromDegrees((minLatitude?.Degrees ?? -90)),
                MaxLatitude = Angle.FromDegrees((maxLatitude?.Degrees ?? 90)),
                SweepAngle = Angle.FromDegrees((sweepAngle?.Degrees ?? 360)),
            };
            return Failures.Get(Solid.Sphere(radius, ax2, options), () => "sphere").Shape;
        });

    // Before D3, the public Solid.ExtrudeLinearWithRotation
    /// <summary>
    /// A "twisted prism": a section (a face, or a wire with optional holes) extruded along <paramref name="normal"/> while
    /// rotating through <paramref name="angle"/> about it.
    /// </summary>
    internal static Solid TwistedExtrusion(IShape2D section, Point3D center, Vector3D normal, Angle angle) =>
        section.AsShape().TryAs(out Face face)
            ? ShapeBuilders.TwistedExtrusion(face.OuterWire().ValueOrFailure(), center, normal, angle, face.InnerWires())
            : throw new LayerArgumentException("section must be a Face or a Wire");

    // Before D3, the public Solid.ExtrudeLinearWithRotation
    /// <inheritdoc cref="TwistedExtrusion(IShape2D, Point3D, Vector3D, Angle)"/>
    internal static Solid TwistedExtrusion(Wire section, Point3D center, Vector3D normal, Angle angle, IEnumerable<Wire>? innerWires = null) =>
        Failures.Doing(() => "extrude with rotation", () => SolidExtensions.ExtrudeLinearWithRotationCore(section, center, normal, angle.Degrees, innerWires));
}
