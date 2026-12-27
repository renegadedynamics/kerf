// A mesh is closed, wound one way, and within the deflection asked, or says that it isn't, with the true figure (kernel,
// decisions 84401 to 84405; issues 149, 178 and 131, and internal edges on a sphere or a torus). Each figure is measured here
// apart from the mesher's own check: from the turned part's profile, and by volume.
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Library;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Exchange;
using Kerf.Meshing;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Exchange;

using Kerf.Modeling;
using Wire = Kerf.Topology.Wire;

public class MeshStraysTests
{
    private const string Code = "mesh.deflection-exceeded";

    // looseToAsked: a face with loose edges made again to the deflection asked, as by default; most tests here turn it off, to look at the coarser mesh and its warning (decision 84401)
    private static Result<ShapeMesh> Meshed(Shape shape, double deflection, double degrees = 15, bool looseToAsked = false) =>
        shape.Mesh(new MeshOptions { LinearDeflection = deflection, AngularDeflection = Angle.FromDegrees(degrees), LooseFacesToAsked = looseToAsked });

    // A turned part's side: the distance of (r, z) from the polyline of an edge's points in the half plane, taken finely
    private sealed class Profile
    {
        private readonly (double R, double Z)[] _points;

        // past: how far it is carried straight on past its ends
        public Profile(Edge edge, int count = 1000, double past = 0)
        {
            List<(double R, double Z)> points = [.. Enumerable.Range(0, count + 1).Select(i => edge.PositionAt(i / (double)count)).Select(p => (Math.Sqrt(p.X * p.X + p.Y * p.Y), p.Z)).OrderBy(p => p.Z)];
            if (past > 0)
            {
                points.Insert(0, Past(points[1], points[0], past));
                points.Add(Past(points[^2], points[^1], past));
            }
            _points = [.. points];
        }

        private static (double R, double Z) Past((double R, double Z) from, (double R, double Z) end, double past)
        {
            double length = Math.Sqrt((end.R - from.R) * (end.R - from.R) + (end.Z - from.Z) * (end.Z - from.Z));
            return (end.R + past * (end.R - from.R) / length, end.Z + past * (end.Z - from.Z) / length);
        }

        public double Distance(double x, double y, double z)
        {
            double r = Math.Sqrt(x * x + y * y), nearest = double.MaxValue;
            int low = 0, high = _points.Length - 1;
            while (high - low > 1)
            {
                int middle = (low + high) / 2;
                (low, high) = _points[middle].Z <= z ? (middle, high) : (low, middle);
            }

            // Out from the place at the same height, until the height alone is further
            for (int i = low; i >= 0 && _points[i + 1].Z >= z - nearest; i--)
                nearest = Math.Min(nearest, Segment(i, r, z));
            for (int i = low + 1; i < _points.Length - 1 && _points[i].Z <= z + nearest; i++)
                nearest = Math.Min(nearest, Segment(i, r, z));
            return nearest;
        }

        private double Segment(int i, double r, double z)
        {
            var (a, b) = (_points[i], _points[i + 1]);
            double u = b.R - a.R, w = b.Z - a.Z, length = u * u + w * w;
            double t = length == 0 ? 0 : Math.Clamp(((r - a.R) * u + (z - a.Z) * w) / length, 0, 1);
            double dr = r - a.R - t * u, dz = z - a.Z - t * w;
            return Math.Sqrt(dr * dr + dz * dz);
        }
    }

    // The furthest a face's triangles are from where they should be, over a grid of points on each
    private static double Furthest(FaceMesh face, Func<Point3D, double> distance, int steps = 4)
    {
        var nodes = face.ToNodeArray();
        double worst = 0;
        foreach (var t in face.ToTriangleArray())
        {
            var (a, b, c) = (nodes[t.A], nodes[t.B], nodes[t.C]);
            for (int i = 0; i <= steps; i++)
                for (int j = 0; i + j <= steps; j++)
                {
                    double u = i / (double)steps, v = j / (double)steps, w = 1 - u - v;
                    worst = Math.Max(worst, distance(new Point3D(u * a.X + v * b.X + w * c.X, u * a.Y + v * b.Y + w * c.Y, u * a.Z + v * b.Z + w * c.Z)));
                }
        }
        return worst;
    }

    private static double Volume(ShapeMesh mesh)
    {
        var p = mesh.ToPointArray();
        return mesh.ToPointTriangleArray().Sum(t => new Vector3D(p[t.A].X, p[t.A].Y, p[t.A].Z)
            .Dot(new Vector3D(p[t.B].X, p[t.B].Y, p[t.B].Z).Cross(new Vector3D(p[t.C].X, p[t.C].Y, p[t.C].Z))) / 6);
    }

    // Every side of a triangle run once each way: closed, and wound one way
    private static void AssertClosed(ShapeMesh mesh)
    {
        var sides = new HashSet<(int, int)>();
        foreach (var t in mesh.ToPointTriangleArray())
        {
            Assert.True(sides.Add((t.A, t.B)) && sides.Add((t.B, t.C)) && sides.Add((t.C, t.A)));
        }
        Assert.All(sides, s => Assert.Contains((s.Item2, s.Item1), sides));
    }

    // Every triangle wound one way in its face's parameters: a fold along the surface keeps the mesh closed, its volume and its
    // distance from the surface, and shows only so. One no wider than rounding may come out either way
    private static void AssertUnfolded(ShapeMesh mesh)
    {
        foreach (var face in mesh.Faces)
        {
            var at = face.ToSurfaceParameterArray();
            double way = face.Face.Orientation == Orientation.Reversed ? -1 : 1;
            Assert.All(face.ToTriangleArray(), t =>
            {
                var (a, b, c) = (at[t.A], at[t.B], at[t.C]);
                double longest = Math.Max(a.DistanceSquaredTo(b), Math.Max(b.DistanceSquaredTo(c), c.DistanceSquaredTo(a)));
                Assert.True(way * ((b.X - a.X) * (c.Y - a.Y) - (b.Y - a.Y) * (c.X - a.X)) >= -1e-9 * longest);
            });
        }
    }

    // How many triangles face against their surface, and their area, a triangle at a cone's tip seen from its other corners
    private static (int Count, double Area) Against(ShapeMesh mesh)
    {
        int count = 0;
        double area = 0;
        foreach (var face in mesh.Faces)
        {
            var (nodes, at) = (face.ToNodeArray(), face.ToSurfaceParameterArray());
            var surface = new FaceSurfaceAdaptor(face.Face);
            double way = face.Face.Orientation == Orientation.Reversed ? -1 : 1;
            foreach (var t in face.ToTriangleArray())
            {
                int[] corners = [.. new[] { t.A, t.B, t.C }.Where(i => face.Kind != SurfaceKind.Cone || !IsTip(surface.Cone(), nodes[i]))];
                surface.D1(corners.Average(i => at[i].X), corners.Average(i => at[i].Y), out _, out Vector3D alongU, out Vector3D alongV);
                var normal = new Vector3D(nodes[t.A], nodes[t.B]).Cross(new Vector3D(nodes[t.A], nodes[t.C]));
                double longest = Math.Max(nodes[t.A].DistanceTo(nodes[t.B]), Math.Max(nodes[t.B].DistanceTo(nodes[t.C]), nodes[t.C].DistanceTo(nodes[t.A])));
                if (normal.Magnitude > 1e-6 * longest * longest && way * normal.Dot(alongU.Cross(alongV)) < 0)
                {
                    count++;
                    area += normal.Magnitude / 2;
                }
            }
        }

        return (count, area);

        static bool IsTip(in Cone3D cone, in Point3D p) => p.DistanceTo(cone.Apex) < 1e-9;
    }

    private static double Value(Diagnostic warning, string name) => warning.Values.Single(v => v.Name == name).Value;

    private static Sketch CircleAt(double radius, double z) => Placement.Translation(0, 0, z) * new Circle(radius);

    // Issue 149's part, made here: a loft through circles of radius 30, 33 and 20 hollowed by 2, open at the bottom
    private static (Part Loft, Part Hollow) HollowedLoft()
    {
        Part loft = Loft([CircleAt(30, 0), CircleAt(33, 12), CircleAt(20, 30)]).Value.Part;
        return (loft, Offset(loft, -2, new ModelOffsetOptions { Openings = [loft.Faces().OrderBy(Axis3D.ZAxis).First()] }).Value);
    }

    // The inner wall's faces, 2 in from the loft's side (carried straight on past its foot, as the hollow's wall is), and the furthest any of their triangles is from there
    private static double InnerWall(Part loft, ShapeMesh mesh, out int walls)
    {
        var side = new Profile(loft.Edges().First(e => Math.Abs(e.PositionAt(0).Z - e.PositionAt(1).Z) > 1), 1600, past: 3);
        double worst = 0;
        walls = 0;
        foreach (var face in mesh.Faces.Where(f => f.Kind == SurfaceKind.OffsetSurface))
        {
            walls++;
            worst = Math.Max(worst, Furthest(face, p => Math.Abs(side.Distance(p.X, p.Y, p.Z) - 2), 8));
        }
        return worst;
    }

    [Theory]
    [InlineData(0.05)]
    [InlineData(0.01)]
    [InlineData(0.002)]
    public void A_hollowed_lofts_inner_wall_past_the_deflection_asked_is_said_to_be(double deflection)
    {
        // It is 0.11 off at any deflection, as its edges' tolerances raise its own to twice 0.0579, and the check on the mesh
        // was made against that raised figure, so nothing was said
        var (loft, hollow) = HollowedLoft();
        var meshed = Meshed(hollow.Shape, deflection);

        var warning = Assert.Single(meshed.Diagnostics);
        Assert.Equal(Code, warning.Code.Value);
        Assert.Contains("2 faces", warning.Message);
        Assert.Contains("Its edges' tolerances raise the deflection it is made to, to 0.11", warning.Message);
        Assert.Equal(deflection, Value(warning, "tolerance"), 12);
        // The figure is true: about the furthest measured here, and the bound no less than it
        double worst = InnerWall(loft, meshed.Value, out int walls);
        Assert.InRange(worst, 0.09, 0.12);
        Assert.InRange(Value(warning, "measured"), worst * 0.9, worst * 1.02);
        Assert.True(Value(warning, "largest") >= worst * 0.98);
        Assert.Equal(2, walls);
        AssertClosed(meshed.Value);
    }

    [Theory]
    [InlineData(0.05)]
    [InlineData(0.01)]
    public void A_hollowed_lofts_inner_wall_made_to_the_deflection_asked_is_within_it(double deflection)
    {
        var (loft, hollow) = HollowedLoft();
        var meshed = Meshed(hollow.Shape, deflection, looseToAsked: true);

        Assert.Empty(meshed.Diagnostics);
        Assert.InRange(InnerWall(loft, meshed.Value, out int walls), 0, deflection * 1.05);
        Assert.Equal(2, walls);
        AssertClosed(meshed.Value);

        // And it is what a user gets who only says the deflection, from the mesher and from a writer
        var asked = hollow.Shape.Mesh(new MeshOptions { LinearDeflection = deflection, AngularDeflection = Angle.FromDegrees(15) });
        Assert.Empty(asked.Diagnostics);
        Assert.Equal(meshed.Value.ToPointArray(), asked.Value.ToPointArray());
        var written = Exporters3D.ExportStl(hollow, new MemoryStream(), new StlWriteOptions { LinearDeflection = deflection, AngularDeflection = Angle.FromDegrees(15) });
        Assert.True(written.IsSuccess);
        Assert.Empty(written.Diagnostics);
    }

    [Fact]
    public void Where_a_hollows_edges_are_off_its_surface_the_warning_gives_how_far()
    {
        // Its edges are 0.004 from the inner wall: no mesh that meets the faces beside is nearer, and the warning says so
        var (loft, hollow) = HollowedLoft();
        var meshed = Meshed(hollow.Shape, 0.002, looseToAsked: true);

        var warning = Assert.Single(meshed.Diagnostics);
        Assert.Equal(Code, warning.Code.Value);
        Assert.Contains("Its edges are up to", warning.Message);
        double worst = InnerWall(loft, meshed.Value, out _);
        Assert.InRange(worst, 0, 0.005);
        Assert.InRange(Value(warning, "measured"), worst * 0.95, 0.005);
        AssertClosed(meshed.Value);
    }

    private static Part Turned(double[] radii, out Profile side)
    {
        Point3D[] points = [.. radii.Select((r, i) => new Point3D(r, 0, 8 * i))];
        var spline = new Spline(points);
        side = new Profile(spline.Edges()[0]);
        double top = 8 * (radii.Length - 1);
        return Revolve(FillOutline([spline, new Polyline(points[^1], new Point3D(0, 0, top), new Point3D(0, 0, 0), points[0])]).Value, Axis3D.ZAxis).Value;
    }

    [Theory]
    [InlineData(new[] { 12, 12.6, 12.8, 12.6, 12 }, 0.1)] // bulging: 0.42 off
    [InlineData(new[] { 12, 12.6, 12.8, 12.6, 12 }, 0.01)]
    [InlineData(new[] { 12, 12.15, 12, 11.85, 12 }, 0.1)] // S-shaped: 0.40 off
    [InlineData(new[] { 12, 12.15, 12, 11.85, 12 }, 0.01)] // 0.22 off
    [InlineData(new[] { 12.0, 13, 12, 11, 12 }, 0.01)]
    [InlineData(new[] { 12.0, 13, 12, 11, 12 }, 0.002)]
    public void A_turned_spline_is_within_the_deflection_asked(double[] radii, double deflection)
    {
        var part = Turned(radii, out var side);
        var meshed = Meshed(part.Shape, deflection);

        Assert.Empty(meshed.Diagnostics);
        double worst = meshed.Value.Faces.Where(f => f.Kind != SurfaceKind.Plane).Max(f => Furthest(f, p => side.Distance(p.X, p.Y, p.Z)));
        Assert.InRange(worst, 0, deflection * 1.02);
        AssertClosed(meshed.Value);
        Assert.InRange(Volume(meshed.Value) / part.Volume, 0.985, 1.0001);
    }

    [Theory]
    [InlineData(0.01)]
    [InlineData(0.002)]
    public void A_straight_turned_spline_a_cylinder_is_not_warned_of(double deflection)
    {
        // Its mesh, 0.005 off at 0.01, was said to be up to 0.034 off: the bound took the profile's speed along the axis for
        // speed across it
        var part = Turned([12, 12, 12, 12, 12], out _);
        var meshed = Meshed(part.Shape, deflection);

        Assert.Empty(meshed.Diagnostics);
        Assert.InRange(meshed.Value.Faces.Where(f => f.Kind != SurfaceKind.Plane).Max(f => Furthest(f, p => Math.Abs(Math.Sqrt(p.X * p.X + p.Y * p.Y) - 12))), 0, deflection);
    }

    public static TheoryData<double, double, double> PartCones => new()
    {
        { 10, 0, 270 }, { 10, 0, 180 }, { 10, 0, 90 }, { 10, 0, 30 }, { 0, 10, 90 },
    };

    [Theory]
    [MemberData(nameof(PartCones))]
    public void A_part_cone_has_no_triangle_of_no_width_at_its_tip(double bottom, double top, double degrees)
    {
        // It had eight, their three corners on one straight side
        var cone = new Cone(bottom, top, 20, Angle.FromDegrees(degrees));
        var meshed = cone.Shape.Mesh(new MeshOptions { LinearDeflection = 0.01 });

        Assert.Empty(meshed.Diagnostics);
        var p = meshed.Value.ToPointArray();
        Assert.All(meshed.Value.ToPointTriangleArray(), t =>
        {
            var (a, b, c) = (p[t.A], p[t.B], p[t.C]);
            double longest = Math.Max(a.DistanceTo(b), Math.Max(b.DistanceTo(c), c.DistanceTo(a)));
            Assert.True(new Vector3D(a, b).Cross(new Vector3D(a, c)).Magnitude / longest > 1e-6);
        });
        AssertClosed(meshed.Value);
        Assert.InRange(Volume(meshed.Value) / cone.Volume, 0.99, 1.0);
    }

    // The solid with three edges drawn on its one face, internal to it, from one place, in one wire, at random
    private static Shape WithInternalEdges(Shape solid, int seed)
    {
        var random = new Random(seed);
        Face face = solid.Faces()[0];
        var surface = Tool.Surface(face)!;
        var builder = new BrepBuilder();
        BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        Point2D Inside() => new(u0 + (u1 - u0) * (0.1 + 0.8 * random.NextDouble()), v0 + (v1 - v0) * (0.1 + 0.8 * random.NextDouble()));
        Vertex At(Point2D p)
        {
            Vertex vertex = new();
            builder.MakeVertex(ref vertex, surface.Value(p.X, p.Y), 1e-7);
            return vertex;
        }

        Point2D hub = Inside();
        Vertex middle = At(hub);
        Shape made = ((Shape)face).Oriented(Orientation.Forward).EmptyCopied();
        Wire inner = new();
        builder.MakeWire(ref inner);
        foreach (Shape wire in ((Shape)face).TShape()!._shapes)
            builder.Add(made, wire.MovedAsPlacement(((Shape)face).Placement));
        for (int i = 0; i < 3; i++)
        {
            Point2D end = Inside();
            Edge edge = new();
            builder.MakeEdge(ref edge);
            builder.UpdateEdge(edge, new LineCurve2D(hub, new Direction2D(end.X - hub.X, end.Y - hub.Y)), face, 1e-7);
            builder.Add(edge, ((Shape)middle).Oriented(Orientation.Forward));
            builder.Add(edge, ((Shape)At(end)).Oriented(Orientation.Reversed));
            builder.Range(edge, 0, hub.DistanceTo(end));
            BrepLibrary.BuildCurves3d((Shape)edge);
            builder.Add(inner, ((Shape)edge).Oriented(Orientation.Internal));
        }

        builder.Add(made, inner);
        return Solid.Create([Shell.Create([(Face)made.Oriented(((Shape)face).Orientation)])]);
    }

    [Theory]
    [InlineData(false)]
    [InlineData(true)]
    public void Internal_edges_on_a_sphere_or_a_torus_take_nothing_from_its_mesh(bool torus)
    {
        // The three edges' outline was taken as a hole: a third to a half of the volume went, with only the deflection's warning.
        // Nor may a hole be left beside them, as the triangulator left one in nine of these 60 tori
        Shape solid = torus ? new Torus(8, 3).Shape : new Sphere(5).Shape;
        double volume = torus ? 2 * Math.PI * Math.PI * 8 * 9 : 4.0 / 3 * Math.PI * 125;
        for (int seed = 0; seed < 60; seed++)
        {
            var meshed = Meshed(WithInternalEdges(solid, seed), 0.05, 17);
            Assert.True(meshed.IsSuccess);
            Assert.InRange(Volume(meshed.Value) / volume, 0.97, 1.0);
            Assert.Empty(meshed.Diagnostics);
            AssertClosed(meshed.Value);
            AssertUnfolded(meshed.Value);
        }
    }

    // A loft with one to five internal edges on one of its faces, straight in its parameters, from a vertex of its outline or a
    // point inside, in one wire or in one each
    private static Shape LoftWithLines(Shape loft, bool fromCorner, int seed)
    {
        var random = new Random(seed * 7 + 1);
        var faces = loft.Faces();
        Face face = faces[random.Next(faces.Count)];
        var surface = Tool.Surface(face)!;
        var builder = new BrepBuilder();
        Shape forward = ((Shape)face).Oriented(Orientation.Forward), made = forward.EmptyCopied();
        foreach (Shape wire in forward.TShape()!._shapes)
            builder.Add(made, wire.MovedAsPlacement(forward.Placement));
        BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        Point2D Inside() => new(u0 + (u1 - u0) * (0.5 + 0.5 * (random.NextDouble() - 0.5)), v0 + (v1 - v0) * (0.5 + 0.5 * (random.NextDouble() - 0.5)));
        Point2D from;
        Vertex start = new();
        if (fromCorner)
        {
            var sides = forward.Wires()[0].Edges();
            Edge side = sides[random.Next(sides.Count)];
            from = Tool.CurveOnSurface(side, face, out double first, out _)!.Value(first);
            Exploration.Vertices((Edge)((Shape)side).Oriented(Orientation.Forward), out start, out _);
        }
        else
        {
            from = Inside();
            builder.MakeVertex(ref start, surface.Value(from.X, from.Y), 1e-7);
        }

        int count = 1 + random.Next(5);
        bool oneWire = random.Next(2) == 0;
        Wire lines = new();
        builder.MakeWire(ref lines);
        for (int i = 0; i < count; i++)
        {
            Point2D to = Inside();
            Vertex end = new();
            builder.MakeVertex(ref end, surface.Value(to.X, to.Y), 1e-7);
            Edge line = new();
            builder.MakeEdge(ref line);
            builder.UpdateEdge(line, new LineCurve2D(from, new Direction2D(to.X - from.X, to.Y - from.Y)), face, 1e-7);
            builder.Add(line, ((Shape)start).Oriented(Orientation.Forward));
            builder.Add(line, ((Shape)end).Oriented(Orientation.Reversed));
            builder.Range(line, 0, from.DistanceTo(to));
            Assert.True(BrepLibrary.BuildCurves3d((Shape)line));
            builder.Add(lines, ((Shape)line).Oriented(Orientation.Internal));
            if (!oneWire || i == count - 1)
            {
                builder.Add(made, lines);
                lines = new();
                builder.MakeWire(ref lines);
            }
        }

        return Solid.Create([Shell.Create(faces.Select(f => ((Shape)f).IsSame(face) ? (Face)made.Oriented(((Shape)face).Orientation) : f))]);
    }

    [Fact]
    public void Internal_edges_on_a_lofts_face_leave_its_mesh_closed_or_said_not_to_be()
    {
        // Of these 40, 6 were open without a word. With the first mend the sixth had a side four triangles shared, as the
        // corners of the hole beside its lines were cut off along a side there already
        Shape loft = Loft([new Rectangle(8, 6), new Circle(2).Located(Placement.Translation(1, 0, 4)), new Rectangle(5, 7).Located(Placement.Translation(0, 0, 9))]).Value.Part.Shape.Solids()[0];
        double volume = Volume(Meshed(loft, 0.05, 17).Value);
        int lost = 0;
        for (int seed = 0; seed < 40; seed++)
        {
            var meshed = Meshed(LoftWithLines(loft, fromCorner: true, seed), 0.05, 17);
            Assert.True(meshed.IsSuccess);
            if (meshed.Diagnostics.Any(d => d.Code.Value == "mesh.faces-not-meshed"))
            {
                lost++;
                continue;
            }

            Assert.InRange(Volume(meshed.Value) / volume, 0.99, 1.01);
            AssertClosed(meshed.Value);
            AssertUnfolded(meshed.Value);
        }

        // One the triangulator can't mesh, nor could before
        Assert.True(lost <= 1, $"{lost}");
    }

    [Fact]
    public void A_face_whose_internal_edges_the_triangulator_cannot_take_nodes_about_is_not_lost()
    {
        // Four lines in one wire: with the nodes about them the triangulator fails, and the face would be left out. It is
        // meshed with none inside their outline, as before this change, and then split until it is within the deflection
        Shape loft = Loft([new Rectangle(8, 6), new Circle(3).Located(Placement.Translation(1, 0, 9))]).Value.Part.Shape.Solids()[0];
        var meshed = Meshed(LoftWithLines(loft, fromCorner: false, 22), 0.05, 17);
        Assert.DoesNotContain(meshed.Diagnostics, d => d.Code.Value == "mesh.faces-not-meshed");
        Assert.InRange(Volume(meshed.Value) / Volume(Meshed(loft, 0.05, 17).Value), 0.99, 1.01);
        AssertClosed(meshed.Value);
        AssertUnfolded(meshed.Value);
    }

    // The solid with a ring of three to seven internal edges, or a chain of four, on one of its curved faces
    private static Shape WithRingOrChain(Shape solid, bool ring, int seed)
    {
        var random = new Random(seed * 911 + 5);
        var faces = solid.Faces();
        var curved = faces.Where(f => new FaceSurfaceAdaptor(f).GetType() != SurfaceKind.Plane).ToArray();
        Face face = curved[random.Next(curved.Length)];
        var surface = Tool.Surface(face)!;
        var builder = new BrepBuilder();
        Shape forward = ((Shape)face).Oriented(Orientation.Forward), made = forward.EmptyCopied();
        foreach (Shape wire in forward.TShape()!._shapes)
            builder.Add(made, wire.MovedAsPlacement(forward.Placement));
        BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        List<Point2D> points = [];
        if (ring)
        {
            int n = 3 + random.Next(5);
            double turned = random.NextDouble();
            for (int i = 0; i < n; i++)
            {
                double angle = turned + 2 * Math.PI * i / n, share = 0.08 + 0.2 * random.NextDouble();
                points.Add(new(u0 + (u1 - u0) * (0.5 + share * Math.Cos(angle)), v0 + (v1 - v0) * (0.5 + share * Math.Sin(angle))));
            }
        }
        else
        {
            for (int i = 0; i < 5; i++)
                points.Add(new(u0 + (u1 - u0) * (0.2 + 0.6 * random.NextDouble()), v0 + (v1 - v0) * (0.2 + 0.14 * i)));
        }

        Vertex[] vertices = [.. points.Select(p =>
        {
            Vertex vertex = new();
            builder.MakeVertex(ref vertex, surface.Value(p.X, p.Y), 1e-7);
            return vertex;
        })];
        int count = ring ? points.Count : 4;
        bool oneWire = random.Next(2) == 0;
        Wire lines = new();
        builder.MakeWire(ref lines);
        for (int i = 0; i < count; i++)
        {
            int j = (i + 1) % points.Count;
            Edge line = new();
            builder.MakeEdge(ref line);
            builder.UpdateEdge(line, new LineCurve2D(points[i], new Direction2D(points[j].X - points[i].X, points[j].Y - points[i].Y)), face, 1e-7);
            builder.Add(line, ((Shape)vertices[i]).Oriented(Orientation.Forward));
            builder.Add(line, ((Shape)vertices[j]).Oriented(Orientation.Reversed));
            builder.Range(line, 0, points[i].DistanceTo(points[j]));
            Assert.True(BrepLibrary.BuildCurves3d((Shape)line));
            builder.Add(lines, ((Shape)line).Oriented(Orientation.Internal));
            if (!oneWire || i == count - 1)
            {
                builder.Add(made, lines);
                lines = new();
                builder.MakeWire(ref lines);
            }
        }

        return Solid.Create([Shell.Create(faces.Select(f => ((Shape)f).IsSame(face) ? (Face)made.Oriented(((Shape)face).Orientation) : f))]);
    }

    [Theory]
    [InlineData("torus", 0.134)] // with the first mend, 48 triangles of seed 18 and 6 of seed 85 lay folded on the surface
    [InlineData("loft", 0.097)] // 9 of seed 58
    [InlineData("turned", 0.087)] // 6 of seed 38
    public void Internal_edges_in_a_ring_or_a_chain_leave_no_fold(string part, double deflection)
    {
        Shape solid = (part switch
        {
            "torus" => new Torus(9, 3),
            "loft" => Loft([CircleAt(6, 0), CircleAt(8, 6), CircleAt(6, 12)]).Value.Part,
            _ => Revolve(FillOutline([new Spline([new(6, 0, 0), new(7, 0, 5), new(5, 0, 10)]), new Polyline(new Point3D(5, 0, 10), new Point3D(0, 0, 10), new Point3D(0, 0, 0), new Point3D(6, 0, 0))]).Value, Axis3D.ZAxis).Value,
        }).Shape.Solids()[0];
        var options = new MeshOptions { LinearDeflection = deflection, AngularDeflection = Angle.FromRadians(0.3) };
        double volume = Volume(solid.Mesh(options).Value);
        for (int seed = 0; seed < 90; seed++)
        {
            if (seed % 4 is 0 or 3)
            {
                continue;
            }

            var meshed = WithRingOrChain(solid, ring: seed % 4 == 2, seed).Mesh(options);
            Assert.True(meshed.IsSuccess);
            Assert.DoesNotContain(meshed.Diagnostics, d => d.Code.Value == "mesh.faces-not-meshed");
            Assert.InRange(Volume(meshed.Value) / volume, 0.98, 1.02);
            AssertClosed(meshed.Value);
            AssertUnfolded(meshed.Value);
        }
    }

    [Theory]
    [InlineData(0.003, 0.5)]
    [InlineData(0.0005, 0.2)]
    public void Splitting_a_cut_cones_mesh_turns_no_triangle_over(double share, double angle)
    {
        // The cut passes near the tip. Splitting folded up to 30 triangles there: the tip's own parameters are those of one side
        // of the cone, and halfway to there isn't on a link that comes to it
        var cone = new Cone(10, 0, 20);
        Part[] parts = [cone - Placement.Translation(5.2, 5, 0) * new Box(10, 10, 60), cone - Placement.Translation(3.2, 2, 0) * new Cylinder(1.8, 60)];
        foreach (var part in parts)
        {
            double deflection = share * 34;
            var meshed = part.Shape.Mesh(new MeshOptions { LinearDeflection = deflection, AngularDeflection = Angle.FromRadians(angle) });
            AssertClosed(meshed.Value);
            AssertUnfolded(meshed.Value);
            Assert.Equal((0, 0.0), Against(meshed.Value));
        }
    }

    // How many triangles have three sides and no width
    private static int WithoutWidth(ShapeMesh mesh) => mesh.Faces.Sum(face =>
    {
        var nodes = face.ToNodeArray();
        return face.ToTriangleArray().Count(t =>
        {
            var (a, b, c) = (nodes[t.A], nodes[t.B], nodes[t.C]);
            double ab = a.DistanceTo(b), bc = b.DistanceTo(c), ca = c.DistanceTo(a), longest = Math.Max(ab, Math.Max(bc, ca));
            return Math.Min(ab, Math.Min(bc, ca)) > 1e-9 && new Vector3D(a, b).Cross(new Vector3D(a, c)).Magnitude <= 1e-6 * longest * longest;
        });
    });

    // A cone with a box cut from beside its tip, or a cylinder through it, of a size from 1 to 10,000 by the seed
    private static (Part Part, double Radius, double Height) CutCone(int seed, bool box)
    {
        var random = new Random(seed * 13 + 1);
        double k = Math.Pow(10, -1 + 4 * random.NextDouble()), height = k * (5 + 30 * random.NextDouble());
        var cone = new Cone(k * 10, 0, height);
        return (box ? cone - Placement.Translation(k * (5 + random.NextDouble()), k * 5, 0) * new Box(k * 10, k * 10, k * 120)
                    : cone - Placement.Translation(k * (2 + 3 * random.NextDouble()), k * 2, 0) * new Cylinder(k * (1 + 2 * random.NextDouble()), k * 120), k * 10, height);
    }

    // The furthest the mesh of such a cone is from it, its base being the lowest of the part
    private static double FromCone(ShapeMesh mesh, double radius, double height)
    {
        double foot = mesh.Faces.Min(f => f.ToNodeArray().Min(p => p.Z));
        return mesh.Faces.Where(f => f.Kind == SurfaceKind.Cone)
            .Max(f => Furthest(f, p => Math.Abs(Math.Sqrt(p.X * p.X + p.Y * p.Y) - radius * (1 - (p.Z - foot) / height)) * height / Math.Sqrt(radius * radius + height * height)));
    }

    [Theory]
    [InlineData(-1, 30.68, 420)]
    [InlineData(236, 0.01445, 240)]
    [InlineData(516, 4.811, 250)]
    public void Splitting_a_cut_cones_mesh_comes_within_the_deflection_and_piles_no_nodes_on_one_spot(int seed, double deflection, int most)
    {
        // Splits that made halves of no width were let by, and split again at the same spot until the limit: 1,984 triangles,
        // 1,518 of them of no width, and still 94 from the cone where 30.68 was asked; and 1,638 and 1,592 triangles
        var random = new Random(7);
        var (part, radius, height) = seed >= 0 ? CutCone(seed, box: true)
            : (new Cone(3000, 0, 6000) - Placement.Translation(300 * (2 + 3 * random.NextDouble()), 600, 0) * new Cylinder(300 * (1 + 2 * random.NextDouble()), 18000), 3000, 6000);
        var meshed = part.Shape.Mesh(new MeshOptions { LinearDeflection = deflection, AngularDeflection = Angle.FromRadians(0.5) });
        var mesh = meshed.Value;
        // The second's points are all within it, and only the bound isn't: that isn't said as if refining it had been tried
        Assert.Equal(seed == 236 ? ["No point of it was measured past that, and the mesher doesn't refine a mesh for its bound alone."] : [],
            meshed.Diagnostics.Select(d => d.Message[d.Message.IndexOf("No point", StringComparison.Ordinal)..]));
        Assert.Equal(0, WithoutWidth(mesh));
        Assert.Equal((0, 0.0), Against(mesh));
        Assert.InRange(FromCone(mesh, radius, height), 0, deflection * 1.0001);
        Assert.InRange(mesh.TriangleCount, 100, most);
        AssertClosed(mesh);
    }

    [Theory]
    [InlineData(0.01)]
    [InlineData(0.003)]
    [InlineData(0.0005)]
    public void Splitting_cut_cones_meshes_makes_no_triangle_of_no_width(double share)
    {
        List<string> past = [];
        for (int seed = 0; seed < 120; seed++)
        {
            var (part, radius, height) = CutCone(seed, box: seed % 2 == 0);
            double deflection = share * 2.5 * Math.Max(radius, height);
            var meshed = part.Shape.Mesh(new MeshOptions { LinearDeflection = deflection, AngularDeflection = Angle.FromRadians(0.5) });
            Assert.True(WithoutWidth(meshed.Value) == 0, $"{seed}: {WithoutWidth(meshed.Value)}");
            AssertClosed(meshed.Value);
            if (FromCone(meshed.Value, radius, height) > deflection * 1.0001)
            {
                Assert.Contains(meshed.Diagnostics, d => d.Code.Value == Code);
                past.Add(FormattableString.Invariant($"{seed}: {FromCone(meshed.Value, radius, height) / deflection:F3}"));
            }
        }

        // (a few come a little over it, and say so)
        Assert.True(past.Count <= 12, string.Join(", ", past));
    }

    [Fact]
    public void A_mesh_further_off_than_its_loose_edges_account_for_says_so()
    {
        // An S-shaped side whose edges have a tolerance of 0.006: it is made to 0.012, and left 0.06 off. The message gave the
        // 0.012 alone, as if that were how far off it was
        Shape loose = new Copy(Turned([12, 13, 12, 11, 12], out var side).Shape).InternalShape();
        var builder = new BrepBuilder();
        foreach (Edge edge in loose.SubShapes<Edge>())
            builder.UpdateEdge(edge, 0.006);
        var meshed = Meshed(loose, 0.01);
        double worst = meshed.Value.Faces.Where(f => f.Kind != SurfaceKind.Plane).Max(f => Furthest(f, p => side.Distance(p.X, p.Y, p.Z)));
        var warning = Assert.Single(meshed.Diagnostics);
        Assert.Contains("raise the deflection it is made to, to 0.012.", warning.Message);
        Assert.True(worst > 0.013 == warning.Message.Contains("That doesn't account for all of it: the mesher couldn't refine it further."), $"{worst}: {warning.Message}");
        Assert.InRange(worst, 0.013, 0.07);
    }

    [Fact]
    public void A_face_with_loose_edges_is_split_to_the_deflection_they_raise_and_the_figure_is_that_one()
    {
        // The S-shaped side's edges with a tolerance of 0.006: it is made to 0.012 where 0.01 is asked. The figure said was the
        // furthest distance the last pass left, 0.27, and the same figure kept the mesh from being split, so it stayed 0.21 off
        var part = Turned([12, 12.15, 12, 11.85, 12], out var side);
        Shape loose = new Copy(part.Shape).InternalShape();
        var builder = new BrepBuilder();
        foreach (Edge edge in loose.SubShapes<Edge>())
            builder.UpdateEdge(edge, 0.006);
        var meshed = Meshed(loose, 0.01);

        double worst = meshed.Value.Faces.Where(f => f.Kind != SurfaceKind.Plane).Max(f => Furthest(f, p => side.Distance(p.X, p.Y, p.Z)));
        Assert.InRange(worst, 0, 0.0121);
        Assert.All(meshed.Diagnostics, d => Assert.Contains("raise the deflection it is made to, to 0.012.", d.Message));
        AssertClosed(meshed.Value);

        // And on hollows, whose edges come out loose: twice the largest tolerance of the face's edges and their vertices
        var (_, hollow) = HollowedLoft();
        var warning = Assert.Single(Meshed(hollow.Shape, 0.01).Diagnostics);
        double raised = warning.Shapes.Max(face => 2 * Math.Max(face.SubShapes<Edge>().Max(e => Tool.Tolerance(e)), face.SubShapes<Vertex>().Max(v => Tool.Tolerance(v))));
        Assert.Contains(FormattableString.Invariant($"raise the deflection it is made to, to {raised:G4}."), warning.Message);
    }

    // The solid with internal edges on its first face, straight in the face's parameters, each from its own point within the
    // tolerance of one vertex, and every edge given a tolerance
    private static Shape WithSpokes(Shape solid, bool oneWire, double tolerance, Point2D hub, params (Point2D End, double Start)[] lines)
    {
        var faces = solid.Faces();
        Face face = faces[0];
        var surface = Tool.Surface(face)!;
        var builder = new BrepBuilder();
        Shape forward = ((Shape)face).Oriented(Orientation.Forward), made = forward.EmptyCopied();
        foreach (Shape wire in forward.TShape()!._shapes)
            builder.Add(made, wire.MovedAsPlacement(forward.Placement));
        Vertex middle = new();
        builder.MakeVertex(ref middle, surface.Value(hub.X, hub.Y), 1e-3);
        Wire spokes = new();
        builder.MakeWire(ref spokes);
        for (int i = 0; i < lines.Length; i++)
        {
            var (end, start) = lines[i];
            Vertex far = new();
            builder.MakeVertex(ref far, surface.Value(end.X, end.Y), 1e-7);
            Edge line = new();
            builder.MakeEdge(ref line);
            builder.UpdateEdge(line, new LineCurve2D(hub, new Direction2D(end.X - hub.X, end.Y - hub.Y)), face, 1e-7);
            builder.Add(line, ((Shape)middle).Oriented(Orientation.Forward));
            builder.Add(line, ((Shape)far).Oriented(Orientation.Reversed));
            builder.Range(line, start, hub.DistanceTo(end));
            Assert.True(BrepLibrary.BuildCurves3d((Shape)line));
            builder.Add(spokes, ((Shape)line).Oriented(Orientation.Internal));
            if (!oneWire || i == lines.Length - 1)
            {
                builder.Add(made, spokes);
                spokes = new();
                builder.MakeWire(ref spokes);
            }
        }

        Shape loose = new Copy(Solid.Create([Shell.Create(faces.Select((f, i) => i == 0 ? (Face)made.Oriented(((Shape)face).Orientation) : f))])).InternalShape();
        foreach (Edge edge in loose.SubShapes<Edge>())
            builder.UpdateEdge(edge, tolerance);
        return loose;
    }

    // Issues 246 and 250: a pot of a cone 8 to 12 and a cylinder of 12, 10 high each, with walls 1 thick, whose inner edge between the
    // two has a tolerance of 0.105. The faces beside it are made to twice that at any deflection, and nothing said so
    [Theory]
    [InlineData(0.1, 0.3)]
    [InlineData(0.01, 0.3)]
    [InlineData(0.003, 0.3)]
    [InlineData(0.03, 0.5)]
    [InlineData(0.003, 0.05)]
    public void A_pot_with_one_loose_inner_edge_is_said_to_be_off_with_the_edges_tolerance(double deflection, double angle)
    {
        var up = new Alignment(Align.Center, Align.Center, Align.Minimum);
        Part body = new Cone(8, 12, 10, align: up) + (Part)(Placement.Translation(0, 0, 10) * new Cylinder(12, 10, align: up));
        // The cone's inside is its side moved in by 1 across it, so the two insides meet at a radius of 11, a little below the join
        double slope = 0.4, across = Math.Sqrt(1 + slope * slope), foot = 8 + slope - across, join = (11 - 8 + across) / slope;
        Part inside = (Part)(Placement.Translation(0, 0, 1) * new Cone(foot, 11, join - 1, align: up)) + (Part)(Placement.Translation(0, 0, join) * new Cylinder(11, 20 - join, align: up));
        (double R, double Z)[] walls = [(0, 0), (8, 0), (12, 10), (12, 20), (11, 20), (11, join), (foot, 1), (0, 1)];
        double Off(Point3D p)
        {
            double r = Math.Sqrt(p.X * p.X + p.Y * p.Y), nearest = double.MaxValue;
            for (int i = 1; i < walls.Length; i++)
            {
                var (a, b) = (walls[i - 1], walls[i]);
                double u = b.R - a.R, w = b.Z - a.Z, t = Math.Clamp(((r - a.R) * u + (p.Z - a.Z) * w) / (u * u + w * w), 0, 1);
                nearest = Math.Min(nearest, Math.Sqrt(Math.Pow(r - a.R - t * u, 2) + Math.Pow(p.Z - a.Z - t * w, 2)));
            }
            return nearest;
        }

        foreach (double tolerance in new[] { 1e-7, 0.105 })
        {
            Shape pot = new Copy((body - inside).Shape.AsShape()).InternalShape();
            var loosened = pot.SubShapes<Edge>().Where(e => new[] { 0.3, 0.7 }.All(t => e.PositionAt(t) is var p && Math.Abs(p.Z - join) < 1e-6 && Math.Abs(p.X * p.X + p.Y * p.Y - 121) < 1e-4)).ToList();
            Assert.NotEmpty(loosened);
            foreach (Edge edge in loosened)
                new BrepBuilder().UpdateEdge(edge, tolerance);
            foreach (bool toAsked in new[] { false, true })
            {
                var meshed = pot.Mesh(new MeshOptions { LinearDeflection = deflection, AngularDeflection = Angle.FromRadians(angle), LooseFacesToAsked = toAsked });
                AssertClosed(meshed.Value);
                double worst = meshed.Value.Faces.Max(f => Furthest(f, Off, 8));
                if (tolerance < 0.1 || toAsked)
                {
                    Assert.InRange(worst, 0, deflection * 1.01);
                    Assert.Empty(meshed.Diagnostics);
                    continue;
                }
                var warnings = meshed.Diagnostics.Where(d => d.Code.Value == Code).ToList();
                Assert.True(worst <= deflection || warnings.Count == 1, $"{worst} off, nothing said");
                Assert.True(angle < 0.1 || warnings.Count == 1);
                foreach (var warning in warnings)
                {
                    Assert.Contains("raise the deflection it is made to, to 0.21. The largest is 0.105.", warning.Message);
                    Assert.InRange(Value(warning, "measured"), worst * 0.97, worst * 1.02);
                }
            }
        }
    }
    // A prism whose outline is a hexagon of radius 14 with its corners rounded, its y scaled by 1 - gap / 14
    private static Part RoundedPrism(double gap)
    {
        Point3D[] corners = [.. Enumerable.Range(0, 7).Select(i => (i % 6) * Math.PI / 3).Select(a => new Point3D(14 * Math.Cos(a), (1 - gap / 14) * 14 * Math.Sin(a), 0))];
        Sketch outline = FillOutline([new Polyline(corners)]).Value;
        return (Part)Extrude(Fillet(outline, outline.Vertices(), 1.68).Value, 5).Value;
    }

    [Theory]
    [InlineData(1e-3)]
    [InlineData(4.9e-5)]
    [InlineData(1e-4)]
    public void A_flat_face_with_a_ring_of_internal_edges_just_inside_its_outline_is_meshed_whole(double gap)
    {
        // The top of a prism with the outline of one a little smaller on it, whole or but for one edge: what a Boolean can leave
        // where two prisms' ends lie so near. The nodes of the two can be one, and the outline as the triangulator's links have it
        // is then no closed line, so the face was left out, though its mesh was sound (decision 84450)
        Part part = RoundedPrism(0);
        Shape solid = part.Shape.Solids()[0];
        Face top = solid.Faces().Single(f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane && f.Edges().All(e => Math.Abs(e.PositionAt(0.5).Z - 5) < 1e-9));
        Shape smaller = (Placement.Translation(0, 0, 5) * RoundedPrism(gap)).Shape.Solids()[0];
        Edge[] ring = [.. smaller.Faces().Single(f => f.Edges().All(e => Math.Abs(e.PositionAt(0.5).Z - 5) < 1e-9)).Edges()];
        Assert.Equal(12, ring.Length);
        List<string> wrong = [];
        for (int missing = -1; missing < ring.Length; missing++)
        {
            var builder = new BrepBuilder();
            Shape forward = ((Shape)top).Oriented(Orientation.Forward), made = forward.EmptyCopied();
            foreach (Shape wire in forward.TShape()!._shapes)
                builder.Add(made, wire.MovedAsPlacement(forward.Placement));
            Wire lines = new();
            builder.MakeWire(ref lines);
            for (int i = 0; i < ring.Length; i++)
                if (i != missing)
                    builder.Add(lines, ((Shape)ring[i]).Oriented(Orientation.Internal));
            builder.Add(made, lines);
            Shape with = Solid.Create([Shell.Create(solid.Faces().Select(f => ((Shape)f).IsSame(top) ? (Face)made.Oriented(((Shape)top).Orientation) : f))]);

            foreach (double deflection in new[] { 0.1, 0.01 })
            {
                var meshed = Meshed(with, deflection);
                Assert.True(meshed.IsSuccess);
                if (meshed.Diagnostics.Any())
                {
                    wrong.Add($"without {missing}, at {deflection}: {string.Join(" ", meshed.Diagnostics.Select(d => d.Message))}");
                    continue;
                }

                AssertClosed(meshed.Value);
                Assert.InRange(Volume(meshed.Value) / part.Volume, 0.995, 1.0001);
            }
        }

        Assert.True(wrong.Count == 0, string.Join("\n", wrong));
    }

    [Theory]
    [InlineData(4.9e-5)]
    [InlineData(1e-4)]
    public void Two_prisms_whose_ends_nearly_meet_are_meshed_whole(double gap)
    {
        // The sum is valid and its volume right, but the lower prism's whole top is left in it, with 4 to 11 internal edges, and the
        // other's bottom. So some edges have three faces, and the volume shows that both faces are meshed
        Part sum = RoundedPrism(0) + Placement.Translation(0, 0, 5) * RoundedPrism(gap);
        foreach (double deflection in new[] { 0.1, 0.01 })
        {
            var meshed = Meshed(sum.Shape, deflection);
            Assert.Empty(meshed.Diagnostics);
            Assert.InRange(Volume(meshed.Value) / sum.Volume, 0.995, 1.0001);
        }
    }

    [Fact]
    public void Triangles_folded_about_internal_edges_are_kept_and_said_where_the_face_would_have_none()
    {
        // A round post with one on it that dips in from its circle fifteen times by 0.001. The sum leaves internal edges on a flat
        // face, whose mesh is folded and can't be made again: the face was left out, a sixth of the part's volume (decision 84453)
        const double radius = 4.455987572882319;
        Point3D At(double angle)
        {
            double r = radius - 0.0010708661308098234 * Math.Pow(0.5 - 0.5 * Math.Cos(15 * angle), 1.087119749787785);
            return new(r * Math.Cos(angle), r * Math.Sin(angle), 0);
        }

        Part under = (Part)Extrude(new Circle(radius), 5).Value;
        Part over = (Part)Extrude(FillOutline([new Spline(Enumerable.Range(0, 120).Select(i => At(2 * Math.PI * i / 120)), true)]).Value, 5).Value;
        Part sum = under + Placement.Translation(0, 0, 5) * over;
        var meshed = sum.Shape.Mesh(new MeshOptions { LinearDeflection = 0.026051143424499885, AngularDeflection = Angle.FromRadians(0.5) });
        Assert.InRange(Volume(meshed.Value) / sum.Volume, 0.995, 1.0);
        Assert.Single(meshed.Diagnostics, d => d.Code.Value == "mesh.faces-not-meshed");
        Assert.All(meshed.Value.Faces, f => Assert.True(f.TriangleCount > 0));
    }

    // Issue 253: a drilled cone was up to 4.1 times its deflection off, with a warning on nearly every one
    [Theory]
    [InlineData(5, 0.1)]
    [InlineData(5, 0.03)]
    [InlineData(5, 0.01)]
    [InlineData(5, 0.003)]
    [InlineData(2.5, 0.01)]
    [InlineData(2.5, 0.003)]
    public void A_cone_with_a_hole_through_its_side_is_within_the_deflection_asked(double radius, double deflection)
    {
        var up = new Alignment(Align.Center, Align.Center, Align.Minimum);
        Part drilled = new Cone(30, 35, 60, align: up)
            - (Part)(Placement.Translation(0, 0, 30) * Placement.Rotation(Angle.FromDegrees(0), Angle.FromDegrees(90), Angle.FromDegrees(0)) * new Cylinder(radius, 60, align: up));
        var meshed = drilled.Shape.Mesh(new MeshOptions { LinearDeflection = deflection, AngularDeflection = Angle.FromRadians(0.1) });
        Assert.Empty(meshed.Diagnostics);
        AssertClosed(meshed.Value);
        double across = 60 / Math.Sqrt(60 * 60 + 5 * 5);
        double worst = Furthest(Assert.Single(meshed.Value.Faces, f => f.Kind == SurfaceKind.Cone), p => Math.Abs(Math.Sqrt(p.X * p.X + p.Y * p.Y) - 30 - p.Z / 12) * across, 12);
        Assert.InRange(worst, deflection / 10, deflection * 1.001);
    }

    [Fact]
    public void A_face_meshed_at_a_second_try_is_measured_against_the_deflection_asked()
    {
        // Neither face can be meshed until its internal edges' ends are joined (decision 3734). The second try's mesh was then
        // measured against the 0.06 its edges' tolerance raises it to, and the loft's face, 0.055 off at 0.05, said nothing
        Shape loft = Loft([new Rectangle(8, 6), new Circle(3).Located(Placement.Translation(1, 0, 9))]).Value.Part.Shape.Solids()[0];
        Shape Lofted(double tolerance) => WithSpokes(loft, oneWire: false, tolerance, new(0.6536300668509817, 0.3064036735130491),
            (new(0.3985074701013544, 0.33696395977724525), 7.836071232255894E-05), (new(0.4510557992388754, 0.6026698650571842), 8.69553716202225E-05),
            (new(0.4990424792044994, 0.7139903651382729), 7.1801030504248894E-06));
        Shape Ball(double tolerance) => WithSpokes(new Sphere(5).Shape, oneWire: true, tolerance, new(4.267919602993814, -0.5218104624540933),
            (new(2.090309869617712, -0.01840990239776019), 4.8522579191323856E-05), (new(1.2536158433097915, 0.21795201042613233), 0.00013972140675511235),
            (new(2.6545399069822637, 0.5897566968242662), 0.0001917853257885034), (new(5.498682587673387, 0.138703197239207), 7.701809074882862E-05),
            (new(2.6139598889444464, -0.2506670929638686), 5.8656750409534826E-05));
        var options = new MeshOptions { LinearDeflection = 0.05, AngularDeflection = Angle.FromRadians(0.3), LooseFacesToAsked = false };

        var meshed = Lofted(0.03).Mesh(options);
        AssertClosed(meshed.Value);
        var warning = Assert.Single(meshed.Diagnostics, d => d.Code.Value == Code);
        Assert.Contains(warning.Shapes, f => f.SubShapes<Edge>().Count() > 4);
        Assert.Contains("raise the deflection it is made to, to 0.06.", warning.Message);
        Assert.Equal(0.05, warning.Values.Single(v => v.Name == "tolerance").Value, 1e-12);
        Assert.Empty(Lofted(1e-7).Mesh(options).Diagnostics);

        // And at a relative deflection, that of the face's size: 0.025 for the sphere. Within it with sound edges, and nothing
        // is said of it then; 0.045 off with loose ones, and said to be
        var relative = options with { LinearDeflection = 0.005, IsRelative = true };
        var sound = Ball(1e-7).Mesh(relative);
        Assert.DoesNotContain(sound.Diagnostics, d => d.Code.Value == Code);
        AssertClosed(sound.Value);
        double far = Furthest(Assert.Single(sound.Value.Faces), p => Math.Abs(5 - p.DistanceTo(Point3D.Origin)));
        Assert.InRange(far, 0, 0.02501);
        var loose = Ball(0.03).Mesh(relative);
        warning = Assert.Single(loose.Diagnostics, d => d.Code.Value == Code);
        far = Furthest(Assert.Single(loose.Value.Faces), p => Math.Abs(5 - p.DistanceTo(Point3D.Origin)), 12);
        Assert.Equal(far, warning.Values.Single(v => v.Name == "measured").Value, 0.002);
        Assert.Equal(0.025, warning.Values.Single(v => v.Name == "tolerance").Value, 1e-6);
    }
}
