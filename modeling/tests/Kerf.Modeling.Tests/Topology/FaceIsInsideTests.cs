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

    // ---- The sweep: every kind of face, at five scales, against its distance as a referee ----

    private static (Shape Shape, Func<Shape, Face> Pick, (double U, double V)[] Points) Case(string name, double s) => name switch
    {
        "plane" => (new Box(10 * s, 10 * s, 10 * s), sh => sh.Faces().OrderBy(f => f.Center().Z).Last(), [(0.3, 0.4), (0.5, 1e-5), (0.0, 0.4), (0.0, 0.0)]),
        "cylinder" => (new Cylinder(10 * s, 20 * s), sh => sh.Faces().First(f => f.GeometryKind == GeometryKind.Cylinder), [(0.3, 0.4), (0.0, 0.4), (0.3, 1e-5), (0.3, 0.0)]),
        "cone" => (new Cone(10 * s, 5 * s, 20 * s), sh => sh.Faces().First(f => f.GeometryKind == GeometryKind.Cone), [(0.3, 0.4), (0.0, 0.4), (0.3, 0.0)]),
        "sphere" => (new Sphere(10 * s), sh => sh.Faces().First(), [(0.3, 0.4), (0.0, 0.4), (0.3, 1e-5)]),
        "torus" => (new Torus(10 * s, 3 * s), sh => sh.Faces().First(), [(0.3, 0.4), (0.0, 0.4), (0.3, 0.0)]),
        "bspline" => (Operations.Loft(new IShape[] { new Circle(10 * s), new Ellipse(12 * s, 8 * s).Moved(Placement.Translation(0, 0, 20 * s)) }).Value,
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
    /// distance from the face within the tolerance but in one band, a point within an edge's own tolerance (the loft's edges
    /// at 1e5 are 1.35e-5), which is on, as the solid classifier has it. The distance is the least of <c>face.DistanceTo(p)</c>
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

        double edgeTolerance = face.Edges().Max(e => e.Tolerance);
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
                if (on && face.Edges().Min(e => e.DistanceTo(p)) <= Math.Max(tolerance, edgeTolerance))
                    continue;
                wrong.Add($"{where}, tolerance {tolerance:G1}: IsOnFace {on}, distance {distance:G3}");
            }
        }
        Assert.True(wrong.Count == 0, string.Join("\n", wrong));
    }
}
