using Kerf.Measurement;
using Kerf.Offsets;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>
/// <c>Face.IsInside</c> and the kernel's <c>IsOnFace</c> on a face alone (kernel decision 89201): a point is on the face
/// where its distance from it is at most the tolerance. They classified the face as a solid, whose ray walks only shells'
/// faces, so a point more than 1e-12 off the face was off it whatever the tolerance (build123d's <c>Face.is_inside</c> still
/// does); that refused a full round far from the origin and missed an offset's faces meeting.
/// </summary>
public class FaceIsInsideTests
{
    private static Face CylinderSide(double scale = 1) =>
        new Cylinder(10 * scale, 20 * scale).Faces().First(f => f.GeometryKind == GeometryKind.Cylinder);

    [Fact]
    public void A_point_a_billionth_off_a_face_is_inside_it()
    {
        var side = CylinderSide();
        var p = new Point3D(10.000000001 * Math.Cos(0.7), 10.000000001 * Math.Sin(0.7), 3);
        Assert.True(side.IsInside(p));
        Assert.True(side.IsInside(p, 1e-3));
        Assert.True(side.IsOnFace(p, 1e-3).Value);
        Assert.Equal(Containment.On, side.ClassifyPoint(p, 1e-3).Value);
        Assert.False(side.IsInside(new Point3D(10.00001 * Math.Cos(0.7), 10.00001 * Math.Sin(0.7), 3)));

        var top = new Box(10, 10, 10).Faces().OrderBy(f => f.Center().Z).Last();
        Assert.True(top.IsInside(new Point3D(1, 2, 5 + 1e-9)));
        Assert.True(top.IsInside(new Point3D(1, 2, 5 + 0.05), 0.1));
        Assert.False(top.IsInside(new Point3D(1, 2, 5 + 0.05), 0.01));
    }

    [Fact]
    public void A_large_sphere_s_own_points_are_inside_it()
    {
        var face = new Sphere(1e4).Faces().First();
        for (double u = 0.05; u < 1; u += 0.1)
            for (double v = 0.05; v < 1; v += 0.1)
                Assert.True(face.IsInside(face.PositionAt(u, v)), $"({u}, {v})");
    }

    [Theory]
    [InlineData(1e4)]
    [InlineData(1e5)]
    public void A_large_turned_box_s_own_points_and_centres_are_inside_its_faces(double size)
    {
        var box = new Box(size, size, size).Moved(Placement.At(new Point3D(0.1 * size, 0.2 * size, 0.3 * size),
            Angle.FromDegrees(30), Angle.FromDegrees(20), Angle.FromDegrees(10)));
        foreach (var face in box.Faces())
        {
            Assert.True(face.IsInside(face.Center()));
            for (double u = 0.1; u < 1; u += 0.2)
                for (double v = 0.1; v < 1; v += 0.2)
                    Assert.True(face.IsInside(face.PositionAt(u, v)), $"({u}, {v})");
        }
    }

    [Theory]
    [InlineData(1e3)]
    [InlineData(1e4)]
    public void Points_by_a_large_holed_cylinder_s_seam_and_rims_are_placed_by_their_distance(double s)
    {
        // The 2D classifier's band about an edge is the larger of the two resolutions of a vertex's tolerance, 1e-7 radians
        // across the seam here (1e-3 at 1e3): its feet are placed by the side of the nearest edge (kernel decision 89203)
        var face = (new Cylinder(10 * s, 20 * s) - new Cylinder(2 * s, 30 * s).Rotated(Axis3D.XAxis, Angle.FromDegrees(90)))
            .Faces().First(f => f.GeometryKind == GeometryKind.Cylinder && f.Area > 100 * s * s);
        double r = 10 * s, tol = 1e-7;
        foreach (double along in new[] { 1e-4, 1e-3, 1e-2 })
        {
            double a = along / r;
            Assert.True(face.IsInside(new Point3D((r + 5e-8) * Math.Cos(a), (r + 5e-8) * Math.Sin(a), 0.26 * r), tol), $"{along} in from the seam");
            foreach (var (x, inside) in new[] { (2 * s + along, true), (2 * s - along, false) })
            {
                double y = Math.Sqrt(r * r - x * x);
                var p = new Point3D(x, y, 0) + new Vector3D(x, y, 0) / r * 5e-8;
                Assert.True(face.IsInside(p, tol) == inside, $"{along} {(inside ? "out of" : "into")} the hole");
            }
        }
    }

    [Fact]
    public void A_full_round_far_from_the_origin_is_made()
    {
        // Refused before as lying outside the face: its own points, 1e-12 off the turned plane there, were off it
        var rect = new Rectangle(20, 10).Moved(Placement.At(new Point3D(3e4, 2e4, 1e4), Angle.FromDegrees(30), Angle.FromDegrees(20)));
        var edge = rect.Edges().OrderBy(e => e.Length).First();
        var rounded = Operations.FullRound(edge, rect);
        Assert.True(rounded.IsSuccess, rounded.Error?.Message);
        Assert.Equal(189.26991, rounded.Value.Area, 1e-5);
    }

    [Fact]
    public void An_offset_whose_faces_meet_far_from_the_origin_says_so()
    {
        // The face's centre carried across the plate landed 7.3e-12 off the face facing it, which was off it, so the faces'
        // meeting wasn't seen and the kernel's offset failed with words of its own
        var plate = new Box(10, 10, 1).Moved(Placement.At(new Point3D(2e5, 1e5, 5e4), Angle.FromDegrees(30), Angle.FromDegrees(20), Angle.FromDegrees(10)));
        var offset = Operations.Offset(plate, -0.6);
        Assert.False(offset.IsSuccess);
        Assert.Equal(OffsetDiagnostics.FacesMeet, offset.Error!.Code);
    }

    [Fact]
    public void A_point_inside_a_hole_whose_rim_touches_the_seam_is_off_the_face()
    {
        // Four edge ends meet where the rim touches the seam: the side of the nearest edge couldn't be told from two of them,
        // and the 2D classifier, untrusted that close to an edge, called a point 1e-4 inside the hole on (kernel decision 89203)
        double beta = Math.Asin(0.1);
        var hole = new Cylinder(1, 30).Rotated(Axis3D.YAxis, Angle.FromDegrees(90)).Rotated(Axis3D.ZAxis, Angle.FromRadians(-beta));
        var face = (new Cylinder(10, 20) - hole).Faces().First(f => f.GeometryKind == GeometryKind.Cylinder && f.Area > 100);
        var p = new Point3D(10, -1.0000000000199827e-4, 4.94165934570093e-08);
        var on = face.IsOnFace(p, 1e-7);
        Assert.True(on.IsSuccess, on.Error?.Message);
        Assert.False(on.Value);
        Assert.True(face.IsOnFace(new Point3D(10 * Math.Cos(1e-4), 10 * Math.Sin(1e-4), 3), 1e-7).Value);
    }

    [Fact]
    public void A_point_just_past_where_a_line_meets_an_arc_tangentially_is_on_the_face()
    {
        // The arc's nearest point lay within the projection's tolerance of its end, so only the ends (1.07e-7 away) were seen
        Sketch sk = new Rectangle(16, 4);
        sk = sk + new Circle(2).Moved(Placement.Translation(8, 0, 0));
        sk = sk + new Circle(2).Moved(Placement.Translation(-8, 0, 0));
        var face = sk.Faces().First();
        foreach (var (angle, radius) in new[] { (4.75e-8, 2 + 5e-8), (2.5e-8, 2 + 9e-8) })
        {
            double a = (Math.PI / 2) + angle;
            var p = new Point3D(-8 + (radius * Math.Cos(a)), radius * Math.Sin(a), 0);
            foreach (var f in new[] { face, (Face)(-face) })
            {
                var on = f.IsOnFace(p, 1e-7);
                Assert.True(on.IsSuccess && on.Value, $"{angle}: {on.Error?.Message ?? "off"}");
            }
        }
        var lifted = face.IsOnFace(new Point3D(-8.000000095, 2, 5e-8), 1e-7);
        Assert.True(lifted.IsSuccess && lifted.Value, lifted.Error?.Message ?? "off");
    }

    [Fact]
    public void A_point_on_a_dome_by_its_pole_across_from_the_seam_is_on_it()
    {
        // The seam's two copies meet at the pole with the degenerate pole edge between them; taken as a corner of their own,
        // they put a point on the sphere off it (kernel decision 89203)
        var n = new Vector3D(Math.Sin(0.3), 0, Math.Cos(0.3));
        var dome = Operations.Split(new Sphere(10), new Frame3D(new Point3D(0, 0, 7), new Direction3D(n.X, n.Y, n.Z)), Keep.Top).Value
            .Faces().First(f => f.GeometryKind == GeometryKind.Sphere);
        foreach (double polar in new[] { 1.5e-7, 2e-7, 1e-6, 1e-5 })
            foreach (double azimuth in new[] { Math.PI - 1e-6, Math.PI + 1e-6, Math.PI - 1e-12, Math.PI })
            {
                double a = polar / 10;
                var p = new Point3D(10 * Math.Sin(a) * Math.Cos(azimuth), 10 * Math.Sin(a) * Math.Sin(azimuth), 10 * Math.Cos(a));
                var on = dome.IsOnFace(p, 1e-7);
                Assert.True(on.IsSuccess && on.Value, $"{polar} from the pole at {azimuth}: {on.Error?.Message ?? "off"}");
            }
    }

    [Fact]
    public void A_tolerance_finer_than_the_coordinates_can_tell_leaves_a_point_by_the_face_undecided()
    {
        // At 3e9 a coordinate's last place is 4.8e-7: a tolerance of 1e-7 can't be told from a distance of 0 or 1e-6, so a
        // point by the surface is undecided, not off (28 points on the face were off); one clearly off is off, and a
        // tolerance past the resolution decides
        var side = new Cylinder(10, 20).Moved(Placement.Translation(3e9, -2e9, 1e9)).Faces().First(f => f.GeometryKind == GeometryKind.Cylinder);
        var on = side.PositionAt(0.3, 0.4);
        Assert.False(side.IsOnFace(on, 1e-7).IsSuccess);
        Assert.False(side.IsOnFace(on, 1e-6).IsSuccess);
        Assert.True(side.IsOnFace(on, 1e-4).Value);
        Assert.False(side.IsOnFace(on + (side.NormalAt(on) * 1e-3), 1e-7).Value);
        // Near the origin a tolerance of none still tells a point 1e-9 off
        Assert.False(CylinderSide().IsOnFace(new Point3D(10.000000001 * Math.Cos(0.7), 10.000000001 * Math.Sin(0.7), 3), 0).Value);
    }

    // ---- The sweep: every kind of face, at five scales, against its distance as a referee ----

    private static (Shape Shape, Func<Shape, Face> Pick, (double U, double V)[] Points) Case(string name, double s) => name switch
    {
        "plane" => (new Box(10 * s, 10 * s, 10 * s), sh => sh.Faces().OrderBy(f => f.Center().Z).Last(), [(0.3, 0.4), (0.5, 1e-5), (0.0, 0.4), (0.0, 0.0)]),
        "cylinder" => (new Cylinder(10 * s, 20 * s), sh => sh.Faces().First(f => f.GeometryKind == GeometryKind.Cylinder), [(0.3, 0.4), (0.0, 0.4), (0.3, 1e-5), (0.3, 0.0)]),
        "cone" => (new Cone(10 * s, 5 * s, 20 * s), sh => sh.Faces().First(f => f.GeometryKind == GeometryKind.Cone), [(0.3, 0.4), (0.0, 0.4), (0.3, 0.0)]),
        "sphere" => (new Sphere(10 * s), sh => sh.Faces().First(), [(0.3, 0.4), (0.0, 0.4), (0.3, 1e-5)]),
        "torus" => (new Torus(10 * s, 3 * s), sh => sh.Faces().First(), [(0.3, 0.4), (0.0, 0.4), (0.3, 0.0)]),
        "bspline" => (Operations.Loft(new IShape[] { new Circle(10 * s), new Ellipse(12 * s, 8 * s).Moved(Placement.Translation(0, 0, 20 * s)) }).Value.Part,
                      sh => sh.Faces().First(f => f.GeometryKind == GeometryKind.BSpline), [(0.3, 0.4), (0.0, 0.4), (0.3, 0.0)]),
        "holed plane" => (new Box(10 * s, 10 * s, 10 * s) - new Cylinder(2 * s, 20 * s),
                          sh => sh.Faces().Where(f => f.GeometryKind == GeometryKind.Plane).OrderBy(f => f.Center().Z).Last(), [(0.25, 0.25), (0.5, 0.5)]),
        "quarter cylinder" => (new Cylinder(10 * s, 20 * s, Angle.FromDegrees(90)), sh => sh.Faces().First(f => f.GeometryKind == GeometryKind.Cylinder),
                               [(0.3, 0.4), (1e-5, 0.4), (0.0, 0.4)]),
        // A side with two holes through it isn't the whole of its parameters' box: its feet are classified
        "holed cylinder" => (new Cylinder(10 * s, 20 * s) - new Cylinder(2 * s, 30 * s).Rotated(Axis3D.XAxis, Angle.FromDegrees(90)),
                             sh => sh.Faces().First(f => f.GeometryKind == GeometryKind.Cylinder && f.Area > 100 * s * s), [(0.1, 0.3), (0.25, 0.35), (0.0, 0.4)]),
        _ => throw new ArgumentException(name),
    };

    // Whether the surface's nearest point is a point of the face, exactly: in the closed box of the face's parameters (each
    // face here but the holed ones is the whole of its box), a parameter a period off brought back, and not in a hole (each
    // a cylinder of radius 2s, along z through the holed plane, along y through the holed cylinder)
    private static bool FootOnFace(string name, double s, Face face, double u, double v, Point3D foot)
    {
        var (u0, u1, v0, v1) = face.ParameterRange();
        double period = Math.Abs(u1 - u0 - 2 * Math.PI) < 1e-9 ? u1 - u0
            : face.GeometryKind is GeometryKind.Cylinder or GeometryKind.Cone or GeometryKind.Sphere or GeometryKind.Torus ? 2 * Math.PI : 0;
        if (period > 0)
            u = u0 + ((u - u0) % period + period) % period;
        if (Math.Abs(v1 - v0 - 2 * Math.PI) < 1e-9)
            v = v0 + ((v - v0) % (v1 - v0) + (v1 - v0)) % (v1 - v0);
        return u >= u0 && u <= u1 && v >= v0 && v <= v1 && name switch
        {
            "holed plane" => Math.Sqrt(foot.X * foot.X + foot.Y * foot.Y) >= 2 * s,
            "holed cylinder" => Math.Sqrt(foot.X * foot.X + foot.Z * foot.Z) >= 2 * s,
            _ => true,
        };
    }

    public static TheoryData<string, double> Sweeps()
    {
        var data = new TheoryData<string, double>();
        foreach (double s in new[] { 1e-3, 1, 1e3, 1e4, 1e5 })
            foreach (var name in new[] { "plane", "cylinder", "cone", "sphere", "torus", "bspline", "holed plane", "quarter cylinder", "holed cylinder" })
                data.Add(name, s);
        return data;
    }

    /// <summary>
    /// Points on the face, off it each way from 1e-12 to 3e-3, at points inside, near edges and on seams, and round each edge's
    /// ends and middle in random directions, each with the tolerances 1e-7, 1e-6 and 1e-4: <c>IsOnFace</c> agrees with the
    /// distance from the face within the tolerance but in one band, a point within an edge's own tolerance of that edge (the
    /// loft's edges at 1e5 are 1.35e-5), or a vertex's of that vertex, which is on, as the solid classifier has it. The distance is the least of <c>face.DistanceTo(p)</c>
    /// and, where the surface's nearest point to it is a point of the face (known exactly here: in the face's parameter box,
    /// out of its holes), the gap to that point: both bound it from above. The distance alone misses a foot by a boundary,
    /// giving the edge's distance (a point 5e-8 off a cylinder 1e-8 radians round from its seam: 1.12e-7; a point 4.1e-5 off
    /// a quarter cylinder of radius 1e5, its foot 2.2e-3 in from the straight edge: 2.2e-3, as for the foot itself). Where
    /// the distance is warned unproved the point isn't judged.
    /// </summary>
    [Theory]
    [MemberData(nameof(Sweeps))]
    public void IsOnFace_agrees_with_the_distance_from_the_face(string name, double scale)
    {
        double[] offsets = [0, 1e-12, 3e-12, 1e-10, 1e-9, 3e-8, 3e-7, 3e-6, 3e-5, 3e-3];
        double[] tolerances = [1e-7, 1e-6, 1e-4];
        var (shape, pick, uvs) = Case(name, scale);
        var face = pick(shape);
        var rnd = new Random(11);
        var points = new List<(Point3D Point, string Where)>();
        foreach (var (u, v) in uvs)
        {
            var q = face.PositionAt(u, v);
            var n = face.NormalAt(u, v);
            foreach (double d in offsets)
                foreach (double sign in d == 0 ? new[] { 1.0 } : [1.0, -1.0])
                    points.Add((q + n * (sign * d), $"({u}, {v}) {sign * d:G2} off"));
        }
        foreach (var e in face.Edges())
            foreach (double t in new[] { 0.0, 0.37, 0.5 })
                foreach (double d in offsets.Skip(1))
                {
                    var dir = new Vector3D(rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5, rnd.NextDouble() - 0.5);
                    points.Add((e.PositionAt(t) + dir / dir.Magnitude * d, $"{d:G2} from {e.GeometryKind} at {t}"));
                }

        var wrong = new List<string>();
        foreach (var (p, where) in points)
        {
            double distance;
            try
            {
                distance = face.DistanceTo(p);
                if (face.AsSurface().TryProjectNearest(p, out var foot) && FootOnFace(name, scale, face, foot.U, foot.V, foot.Point))
                    distance = Math.Min(distance, foot.Distance);
            }
            catch (ModelingException)
            {
                // Warned unproved: not judged
                continue;
            }
            foreach (double tolerance in tolerances)
            {
                // At the tolerance itself the referee's own accuracy decides
                if (Math.Abs(distance - tolerance) < 0.05 * tolerance)
                    continue;
                bool on = face.IsOnFace(p, tolerance).Value;
                if (on == distance <= tolerance)
                    continue;
                if (on && WithinOwnTolerance(face, p))
                    continue;
                wrong.Add($"{where}, tolerance {tolerance:G1}: IsOnFace {on}, distance {distance:G3}");
            }
        }
        Assert.True(wrong.Count == 0, string.Join("\n", wrong));
    }

    // Within an edge's own tolerance of that edge, or a vertex's of that vertex: on, whatever the tolerance asked
    private static bool WithinOwnTolerance(Face face, Point3D p) =>
        face.Edges().Any(e => EdgeDistance(e, p) <= e.Tolerance) || face.Vertices().Any(v => v.Point.DistanceTo(p) <= v.Tolerance);

    // An edge's distance, sampled (uniformly, and log-spaced by its ends to 1e-17 of its range) and refined about the best
    // sample: Edge.DistanceTo misses the nearest point of a closed edge just past its seam vertex (giving the vertex's)
    private static double EdgeDistance(Edge e, Point3D p)
    {
        // On the edge's own curve, by its parameter (the edge's PositionAt goes by length, slow on a B-spline)
        var curve = e.AsCurve();
        double lo = curve.Range.Minimum, span = curve.Range.Maximum - curve.Range.Minimum;
        double At(double t) => curve.Evaluate(lo + (t * span)).DistanceTo(p);
        double d = double.PositiveInfinity, bestT = 0, w = 0;
        const int n = 4000;
        for (int i = 0; i <= n; i++)
        {
            double x = At((double)i / n);
            if (x < d)
                (d, bestT, w) = (x, (double)i / n, 1.0 / n);
        }
        for (int k = 0; k <= 1000; k++)
        {
            double f = Math.Pow(10, -17 + (15.0 * k / 1000));
            foreach (double t in new[] { f, 1 - f })
            {
                double x = At(t);
                if (x < d)
                    (d, bestT, w) = (x, t, Math.Max(1e-17, Math.Min(t, 1 - t)));
            }
        }
        double a = Math.Max(0, bestT - w), b = Math.Min(1, bestT + w);
        for (int i = 0; i < 150; i++)
        {
            double c = a + ((b - a) / 3), c2 = b - ((b - a) / 3);
            if (At(c) < At(c2))
                b = c2;
            else
                a = c;
        }
        return Math.Min(d, At(0.5 * (a + b)));
    }

    // The cone's distance to its nappe below the apex, where that nearest point is in the face: by the apex the surface's
    // nearest point can be on the other nappe (above the apex, no point of the face), which hides this one
    private static double ConeNappe(Point3D p, double s, Func<Point3D, bool> inside)
    {
        var apex = new Point3D(0, 0, 10 * s);
        var w = new Vector3D(apex, p);
        double rho = Math.Sqrt((w.X * w.X) + (w.Y * w.Y));
        var radial = rho > 0 ? new Vector3D(w.X / rho, w.Y / rho, 0) : new Vector3D(1, 0, 0);
        double alpha = Math.Atan(0.5);
        var generator = (radial * Math.Sin(alpha)) + new Vector3D(0, 0, -Math.Cos(alpha));
        double t = w.Dot(generator);
        if (t <= 0)
            return double.PositiveInfinity;
        var foot = apex + (generator * t);
        return inside(foot) ? foot.DistanceTo(p) : double.PositiveInfinity;
    }

    // The face's normal at a point of it, or null at a point with none (a cone's apex)
    private static Vector3D? NormalOrNull(Face face, Point3D at)
    {
        try
        {
            return face.NormalAt(at);
        }
        catch (InvalidOperationException)
        {
            return null;
        }
    }

    // ---- Faces whose boundary isn't an iso line of their surface, against a closed-form test of the face ----

    // A face, and whether a point of its surface is in it, worked out from the solids it was cut from (review 1's families)
    private static (Face Face, Func<Point3D, bool> Inside) Trimmed(string name, double s)
    {
        switch (name)
        {
            case "slanted cylinder":
            case "slanted cylinder reversed":
            {
                var n = new Vector3D(Math.Sin(0.4), 0, Math.Cos(0.4));
                var cut = Operations.Split(new Cylinder(10 * s, 20 * s), new Frame3D(Point3D.Origin, new Direction3D(n.X, n.Y, n.Z)), Keep.Bottom).Value;
                var f = cut.Faces().First(x => x.GeometryKind == GeometryKind.Cylinder);
                return (name.EndsWith("reversed") ? (Face)(-f) : f, q => q.X * n.X + q.Y * n.Y + q.Z * n.Z <= 0 && q.Z >= -10 * s);
            }
            case "slanted cylinder moved":
            {
                // Far off and turned, so the face carries a placement
                double th = 0.7;
                var n = new Vector3D(Math.Sin(0.4), 0, Math.Cos(0.4));
                var t = new Vector3D(3e4 * s, -2e4 * s, 1e4 * s);
                var cut = Operations.Split(new Cylinder(10 * s, 20 * s), new Frame3D(Point3D.Origin, new Direction3D(n.X, n.Y, n.Z)), Keep.Bottom).Value
                    .Rotated(Axis3D.ZAxis, Angle.FromRadians(th)).Moved(Placement.Translation(t.X, t.Y, t.Z));
                var f = cut.Faces().First(x => x.GeometryKind == GeometryKind.Cylinder);
                return (f, q =>
                {
                    double x = q.X - t.X, y = q.Y - t.Y, z = q.Z - t.Z, c = Math.Cos(-th), sn = Math.Sin(-th);
                    return (c * x - sn * y) * n.X + z * n.Z <= 0 && z >= -10 * s;
                });
            }
            case "slanted loft":
            {
                // Closed round but not periodic: its sides compared within its closed span
                var n = new Vector3D(0.3, 0.1, 1);
                n = n / n.Magnitude;
                var c = new Point3D(0, 0, 10 * s);
                var loft = Operations.Loft(new IShape[] { new Circle(10 * s), new Ellipse(12 * s, 8 * s).Moved(Placement.Translation(0, 0, 20 * s)) }).Value.Part;
                var f = Operations.Split(loft, new Frame3D(c, new Direction3D(n.X, n.Y, n.Z)), Keep.Bottom).Value.Faces().First(x => x.GeometryKind == GeometryKind.BSpline);
                return (f, q => (q.X - c.X) * n.X + (q.Y - c.Y) * n.Y + (q.Z - c.Z) * n.Z <= 0);
            }
            case "cylinder holed across its seam":
            {
                // One hole straddling the seam (+x), and one whose rim comes 0.01 radians short of it from the other side
                double r = 10 * s, rh = 0.5 * s, beta = (rh / r) + 0.01;
                var h1 = new Cylinder(rh, 30 * s).Rotated(Axis3D.YAxis, Angle.FromDegrees(90)).Moved(Placement.Translation(0, 0, 4 * s));
                var h2 = new Cylinder(rh, 30 * s).Rotated(Axis3D.YAxis, Angle.FromDegrees(90)).Rotated(Axis3D.ZAxis, Angle.FromRadians(-beta))
                    .Moved(Placement.Translation(0, 0, -4 * s));
                var f = (new Cylinder(r, 20 * s) - h1 - h2).Faces().First(x => x.GeometryKind == GeometryKind.Cylinder && x.Area > 100 * s * s);
                return (f, q =>
                {
                    if (Math.Abs(q.Z) > 10 * s)
                        return false;
                    foreach (var (dir, zc) in new[] { (new Vector3D(1, 0, 0), 4 * s), (new Vector3D(Math.Cos(-beta), Math.Sin(-beta), 0), -4 * s) })
                    {
                        var w = new Vector3D(q.X, q.Y, q.Z - zc);
                        double along = w.Dot(dir);
                        if (w.Dot(w) - (along * along) < rh * rh)
                            return false;
                    }
                    return true;
                });
            }
            case "sphere holed off its pole":
            {
                double rh = 3 * s;
                var hd = new Vector3D(Math.Sin(0.3), 0, Math.Cos(0.3));
                var f = (new Sphere(10 * s) - new Cylinder(rh, 30 * s).Rotated(Axis3D.YAxis, Angle.FromRadians(0.3))).Faces().First(x => x.GeometryKind == GeometryKind.Sphere);
                return (f, q =>
                {
                    var w = new Vector3D(q.X, q.Y, q.Z);
                    double along = w.Dot(hd);
                    return w.Dot(w) - (along * along) >= rh * rh;
                });
            }
            case "cone to its apex cut slanted":
            {
                var n = new Vector3D(Math.Sin(0.5), 0, Math.Cos(0.5));
                var c = new Point3D(0, 0, 2 * s);
                var f = Operations.Split(new Cone(10 * s, 0, 20 * s), new Frame3D(c, new Direction3D(n.X, n.Y, n.Z)), Keep.Top).Value
                    .Faces().First(x => x.GeometryKind == GeometryKind.Cone);
                return (f, q => (q.X - c.X) * n.X + (q.Y - c.Y) * n.Y + (q.Z - c.Z) * n.Z >= 0 && q.Z <= 10 * s * (1 + 1e-15));
            }
            default:
                throw new ArgumentException(name);
        }
    }

    public static TheoryData<string, double> TrimmedSweeps()
    {
        var data = new TheoryData<string, double>();
        foreach (double s in new[] { 1e-3, 1, 1e3, 1e5 })
            foreach (var name in new[] { "slanted cylinder", "slanted cylinder reversed", "slanted cylinder moved", "slanted loft", "cylinder holed across its seam",
                         "sphere holed off its pole", "cone to its apex cut slanted" })
            {
                // Moved to 3e9 at 1e5, where a coordinate's last place is 4.8e-7: past what these tolerances can tell
                if (name != "slanted cylinder moved" || s < 1e5)
                    data.Add(name, s);
            }
        return data;
    }

    /// <summary>
    /// Points by each edge's ends and middle, across it (in the tangent plane, and along the surface) and along it past its
    /// ends, at 0.5 to 1000 times the tolerance, each lifted off the surface by up to 0.97 of it: <c>IsOnFace</c> agrees with
    /// the distance from the face, the least of the edges' and vertices' distances and, where the surface's nearest point is in
    /// the face by a closed-form test of the face, the gap to it. A point within an edge's own tolerance of that edge, or a
    /// vertex's of that vertex, is on (as the solid classifier has it), whatever the distance; nothing else is excused.
    /// The classifier's polygons sag across a boundary that isn't an iso line by more than these tolerances, so these feet are
    /// placed by the side of the nearest edge (kernel decision 89203).
    /// </summary>
    [Theory]
    [MemberData(nameof(TrimmedSweeps))]
    public void IsOnFace_agrees_with_a_closed_form_test_of_a_trimmed_face(string name, double scale)
    {
        var (face, inside) = Trimmed(name, scale);
        var surface = face.AsSurface();
        double[] across = [0, 0.5, -0.5, 0.95, -0.95, 1.1, -1.1, 2, -2, 1000, -1000];
        double[] lifts = [0, 0.97, -0.97];
        var wrong = new List<string>();
        var undecided = new List<string>();
        int checks = 0;
        foreach (double tolerance in new[] { 1e-7, 1e-6 })
            foreach (var e in face.Edges())
                foreach (double t in new[] { 0.0, 0.5, 0.77, 1.0 })
                {
                    Point3D b = e.PositionAt(t);
                    Vector3D tangent = e.TangentAt(t);
                    tangent = tangent / tangent.Magnitude;
                    Vector3D normal;
                    try
                    {
                        normal = face.NormalAt(b);
                    }
                    catch (InvalidOperationException)
                    {
                        // A cone's apex has no normal
                        continue;
                    }
                    normal = normal / normal.Magnitude;
                    Vector3D side = tangent.Cross(normal);
                    if (side.Magnitude < 1e-9)
                        continue;
                    side = side / side.Magnitude;
                    var points = new List<(Point3D Point, string Where)>();
                    foreach (double a in across)
                        foreach (double lift in lifts)
                        {
                            points.Add((b + (side * (a * tolerance)) + (normal * (lift * tolerance)), $"{e.GeometryKind} at {t}, {a} across, {lift} off"));
                            if (a != 0 && surface.TryProjectNearest(b + (side * (a * tolerance)), out var moved)
                                && NormalOrNull(face, moved.Point) is { } up)
                                points.Add((moved.Point + (up / up.Magnitude * (lift * tolerance)), $"{e.GeometryKind} at {t}, {a} along the surface, {lift} off"));
                            if (t is 0.0 or 1.0 && a != 0)
                                points.Add((b + (tangent * (a * tolerance)) + (normal * (lift * tolerance)), $"{e.GeometryKind} at {t}, {a} along it, {lift} off"));
                        }

                    foreach (var (p, where) in points)
                    {
                        double Referee(Func<Edge, double> edgeDistance)
                        {
                            double least = face.Edges().Min(edgeDistance);
                            foreach (var v in face.Vertices())
                                least = Math.Min(least, v.Point.DistanceTo(p));
                            if (surface.TryProjectNearest(p, out var foot) && inside(foot.Point))
                                least = Math.Min(least, foot.Distance);
                            return name.StartsWith("cone") ? Math.Min(least, ConeNappe(p, scale, inside)) : least;
                        }

                        double distance = Referee(x => x.DistanceTo(p));
                        var on = face.IsOnFace(p, tolerance);
                        if (on.IsSuccess && on.Value != distance <= tolerance)
                            distance = Referee(x => EdgeDistance(x, p));
                        // At the tolerance itself the referee's own accuracy decides
                        if (Math.Abs(distance - tolerance) < 0.02 * tolerance)
                            continue;
                        checks++;
                        if (!on.IsSuccess)
                        {
                            // Loud, not wrong: by a cone's apex at 1e5 the search can't always settle
                            undecided.Add($"{where}, tolerance {tolerance:G1}: {on.Error?.Message}, distance {distance:G3}");
                            continue;
                        }
                        if (on.Value == distance <= tolerance || (on.Value && WithinOwnTolerance(face, p)))
                            continue;
                        wrong.Add($"{where}, tolerance {tolerance:G1}: IsOnFace {on.Value}, distance {distance:G3}");
                    }
                }
        Assert.True(wrong.Count == 0, $"{wrong.Count} wrong:\n" + string.Join("\n", wrong.Take(40)));
        Assert.True(undecided.Count <= checks / 100, $"{undecided.Count} undecided of {checks}:\n" + string.Join("\n", undecided.Take(40)));
    }
}
