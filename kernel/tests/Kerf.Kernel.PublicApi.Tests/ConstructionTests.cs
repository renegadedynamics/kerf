// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>Construction (docs/api/construction.md; unit 10L2): primitives, sweeps, lofts, shapes from geometry,
/// transforms and projections.</summary>
public class ConstructionTests
{
    internal static Wire Square(double size, double z = 0) =>
        Wire.Polygon([new(0, 0, z), new(size, 0, z), new(size, size, z), new(0, size, z)], closed: true).Value;

    private static double MaxZ(Shape shape) => shape.AllVertices().Max(v => v.Point.Z);

    [Fact]
    public void Primitives_are_solids_of_their_sizes()
    {
        Solid box = Solid.Box(80, 60, 10).Value;
        Assert.Equal(6, box.AllFaces().Length);
        Assert.Equal(8, box.AllVertices().Length);
        Assert.Equal(10, MaxZ(box), 12);
        Assert.Equal(3, Solid.Cylinder(5, 30).Value.Shape.AllFaces().Length);
        Assert.Equal(40, MaxZ(Solid.Cylinder(5, 30, new Frame3D(new Point3D(0, 0, 10), Direction3D.UnitZ)).Value.Shape), 12);
        Assert.Equal(2, Solid.Cone(5, 0, 10).Value.Shape.AllFaces().Length);
        Assert.Single(Solid.Sphere(3).Value.Shape.AllFaces());
        Assert.Single(Solid.Torus(10, 2).Value.Shape.AllFaces());
        Assert.Equal(6, Solid.Wedge(10, 10, 10, new WedgeOptions { TopLengthX = 5 }).Value.Shape.AllFaces().Length);
        Assert.Equal(6, Primitives.Box(new Point3D(1, 1, 1), new Point3D(0, 0, 0)).Value.Shape.AllFaces().Length);
        Assert.Equal(ShapeKind.Solid, Solid.HalfSpace(box.AllFaces()[0], new Point3D(40, 30, 5)).Value.Shape.Type);
    }

    [Fact]
    public void A_primitives_misuse_throws()
    {
        KernelAssert.Throws<ArgumentOutOfRangeException>(() => Solid.Box(0, 1, 1));
        KernelAssert.Throws<ArgumentOutOfRangeException>(() => Solid.Cylinder(-1, 1));
        KernelAssert.Throws<ArgumentException>(() => Solid.Box(1, 1, 1, default(Frame3D)));
        KernelAssert.Throws<ArgumentException>(() => Solid.Cone(2, 2, 1));
        KernelAssert.Throws<ArgumentException>(() => Solid.Wedge(1, 1, 1, new WedgeOptions()));
    }

    [Fact]
    public void Shapes_are_made_from_geometry_and_their_failures_carry_the_builders_status()
    {
        Edge line = Edge.Line(new(0, 0, 0), new(1, 0, 0)).Value;
        Assert.Equal(2, line.AllVertices().Length);
        Assert.Equal("construction.line-through-identical-points", Edge.Line(Point3D.Origin, Point3D.Origin).Error!.Code.Value);
        Assert.Single(Edge.Circle(new Circle3D(Frame3D.XY, 1)).Value.AllVertices());
        Assert.Equal(2, Edge.Arc(new Circle3D(Frame3D.XY, 1), Angle.FromRadians(0), Angle.FromRadians(Math.PI)).Value.AllVertices().Length);
        Assert.Equal(new Point3D(2, 0, 0), Vertex.VertexAt(new Point3D(2, 0, 0)).Point);

        Edge far = Edge.Line(new(5, 5, 0), new(6, 5, 0)).Value;
        var broken = Wire.FromEdges([line, far]);
        Assert.False(broken.IsSuccess);
        Assert.Equal("construction.wire-not-connected", broken.Error!.Code.Value);

        Wire square = Square(10);
        Face face = Face.FromWire(square).Value;
        Assert.True(square.TryGetPlane(out Plane3D plane));
        Assert.True(plane.Axis.Direction.IsParallel(Direction3D.UnitZ, Angle.FromRadians(1e-9)));
        Assert.True(face.TryFindSurface(-1, out Surface? surface) && surface is PlaneSurface);

        Wire hole = Wire.Polygon([new(2, 2, 0), new(2, 4, 0), new(4, 4, 0), new(4, 2, 0)], closed: true).Value;
        Assert.Equal(2, Face.FromWires(square, [hole]).Value.AllWires().Length);

        Wire skew = Wire.Polygon([new(0, 0, 0), new(1, 0, 0), new(1, 1, 1), new(0, 1, 0)], closed: true).Value;
        Assert.Equal("construction.not-planar", Face.FromWire(skew, planarOnly: true).Error!.Code.Value);

        var sphere = new SphericalSurface(new Sphere3D(CoordinateSystem.World, 1));
        Assert.Equal(ShapeKind.Face, Face.FromSurface(sphere).Value.Type);
        Assert.Equal(ShapeKind.Shell, Shell.FromSurface(sphere).Value.Type);
        Face onPlane = Face.FromPlane(new Plane3D(Point3D.Origin, Direction3D.UnitZ), square).Value;
        Assert.Equal(4, onPlane.AllEdges().Length);
        KernelAssert.Throws<ArgumentException>(() => Wire.Polygon([Point3D.Origin]));
        KernelAssert.Throws<ArgumentException>(() => Solid.FromShells([]));
    }

    [Fact]
    public void A_shell_of_polygons_shares_its_corners_and_edges()
    {
        // A unit cube's six squares, each anticlockwise about its outward normal (decision 1995)
        Point3D[] corners = [new(0, 0, 0), new(1, 0, 0), new(1, 1, 0), new(0, 1, 0), new(0, 0, 1), new(1, 0, 1), new(1, 1, 1), new(0, 1, 1)];
        (Plane3D, int[]) Side(Direction3D normal, double offset, params int[] loop) =>
            (new Plane3D(new Point3D(0, 0, 0) + new Vector3D(normal) * offset, normal), loop);
        var sides = new[]
        {
            Side(new Direction3D(0, 0, -1), 0, 0, 3, 2, 1), Side(Direction3D.UnitZ, 1, 4, 5, 6, 7),
            Side(new Direction3D(0, -1, 0), 0, 0, 1, 5, 4), Side(Direction3D.UnitY, 1, 2, 3, 7, 6),
            Side(new Direction3D(-1, 0, 0), 0, 0, 4, 7, 3), Side(Direction3D.UnitX, 1, 1, 2, 6, 5),
        };
        Shell shell = Shell.FromPolygons(corners, sides).Value;
        Assert.Equal(6, shell.AllFaces().Length);
        Assert.Equal(12, shell.AllEdges().Length);
        Assert.Equal(8, shell.AllVertices().Length);
        Solid solid = Solid.FromShells([shell]).Value;
        Assert.Equal(1, solid.IntegrateVolume().Value, 12);

        // Each face is as given: its normal the plane's, nothing turned round
        Assert.All(shell.AllFaces(), f => Assert.Equal(Orientation.Forward, f.Orientation));
        // A polygon crossing itself is refused
        var wrong = sides.ToArray();
        wrong[0] = Side(new Direction3D(0, 0, -1), 0, 0, 2, 3, 1);
        Assert.False(Shell.FromPolygons(corners, wrong).IsSuccess);
        KernelAssert.Throws<ArgumentException>(() => Shell.FromPolygons(corners, [(sides[0].Item1, new[] { 0, 1 })]));
        KernelAssert.Throws<ArgumentException>(() => Shell.FromPolygons(corners, [(sides[0].Item1, new[] { 0, 1, 8 })]));
    }

    [Fact]
    public void An_edge_on_a_surface_gets_its_3D_curve()
    {
        var plane = new PlaneSurface(new Plane3D(Point3D.Origin, Direction3D.UnitZ));
        var segment = new LineCurve2D(new Line2D(Point2D.Origin, Direction2D.UnitX));
        Edge edge = Edge.FromCurve(segment, plane, new Interval(0, 2)).Value;
        Assert.True(edge.TryGetCurve(out _, out _));
        Assert.Equal(2, edge.AllVertices().Max(v => v.Point.X), 9);
    }

    [Fact]
    public void An_extrusion_carries_its_history()
    {
        Face face = Face.FromWire(Square(10)).Value;
        ShapeWithHistory<Shape> prism = face.Extrude(new Vector3D(0, 0, 15)).Value;
        Assert.Equal(ShapeKind.Solid, prism.Shape.Type);
        Assert.Equal(15, MaxZ(prism.Shape), 12);
        Edge bottomEdge = face.AllEdges()[0];
        // the side face it swept, then its top edge (the caps, decision 1560)
        Assert.Equal(2, prism.History.Generated(bottomEdge).Count);
        Assert.Equal(ShapeKind.Face, prism.History.Generated(bottomEdge)[0].Type);
        KernelAssert.Throws<ArgumentException>(() => face.Extrude(Vector3D.Zero));
    }

    [Fact]
    public void An_extrusions_and_a_revolutions_caps_are_in_their_histories()
    {
        Face face = Face.FromWire(Square(10)).Value;
        ShapeWithHistory<Shape> prism = face.Extrude(new Vector3D(0, 0, 15)).Value;
        // the top cap is generated beside the solid; the bottom cap is the profile, or what stands for it
        IReadOnlyList<Shape> generated = prism.History.Generated(face);
        Assert.Equal([ShapeKind.Solid, ShapeKind.Face], generated.Select(g => g.Type));
        Assert.Equal(15, generated[1].AllVertices().Min(v => v.Point.Z), 9);
        Shape bottom = prism.History.Modified(face) is [var modified] ? modified : face;
        Assert.Contains(prism.Shape.AllFaces(), f => f.IsSame(bottom));
        Assert.Equal(0, bottom.AllVertices().Max(v => v.Point.Z), 9);
        Vertex corner = face.AllVertices()[0];
        Assert.Contains(prism.History.Generated(corner), g => g.Type == ShapeKind.Vertex && Math.Abs(((Vertex)g).Point.Z - 15) < 1e-9);

        Face section = Face.FromWire(Wire.Polygon([new(5, 0, 0), new(6, 0, 0), new(6, 0, 1), new(5, 0, 1)], closed: true).Value).Value;
        ShapeWithHistory<Shape> quarter = section.Revolve(Axis3D.ZAxis, Angle.FromRadians(Math.PI / 2)).Value;
        Shape end = Assert.Single(quarter.History.Generated(section), g => g.Type == ShapeKind.Face);
        Assert.Equal(5, end.AllVertices().Min(v => v.Point.Y), 9);
        // a whole turn ends where it starts: no cap
        ShapeWithHistory<Shape> ring = section.Revolve(Axis3D.ZAxis).Value;
        Assert.DoesNotContain(ring.History.Generated(section), g => g.Type == ShapeKind.Face);
    }

    [Fact]
    public void A_revolution_of_a_face_is_a_solid()
    {
        Face face = Face.FromWire(Wire.Polygon([new(5, 0, 0), new(6, 0, 0), new(6, 0, 1), new(5, 0, 1)], closed: true).Value).Value;
        ShapeWithHistory<Shape> ring = face.Revolve(Axis3D.ZAxis).Value;
        Assert.Equal(ShapeKind.Solid, ring.Shape.Type);
        Assert.Single(ring.History.Generated(face.AllEdges()[0]));
        KernelAssert.Throws<ArgumentOutOfRangeException>(() => face.Revolve(Axis3D.ZAxis, Angle.FromRadians(0)));
    }

    [Fact]
    public void A_revolution_shares_the_profile_and_answers_for_every_edge()
    {
        Face face = Face.FromWire(Wire.Polygon([new(5, 0, 0), new(6, 0, 0), new(6, 0, 1), new(5, 0, 1)], closed: true).Value).Value;
        foreach (double angle in new[] { Math.PI / 2, 2 * Math.PI })
        {
            ShapeWithHistory<Shape> revolved = face.Revolve(Axis3D.ZAxis, Angle.FromRadians(angle)).Value;
            // no copy of the profile: its vertices are the result's own
            Assert.All(face.AllVertices(), v => Assert.Contains(revolved.Shape.AllVertices(), r => r.IsSame(v)));
            // every edge swept a face of the result, even those a whole turn leaves out (decision 1558)
            foreach (Edge edge in face.AllEdges())
            {
                Shape swept = Assert.Single(revolved.History.Generated(edge), g => g.Type == ShapeKind.Face);
                Assert.Contains(revolved.Shape.AllFaces(), f => f.IsSame(swept));
            }
        }
    }

    [Fact]
    public void A_filling_spans_its_boundary_and_passes_through_its_points()
    {
        Wire square = Square(10);
        FillConstraint[] boundary = [.. square.AllEdges().Select(e => new FillConstraint(e))];
        ShapeWithHistory<Face> flat = Surfaces.Fill(boundary).Value;
        Assert.Equal(4, flat.Shape.AllEdges().Length);
        Assert.Equal(0, flat.Shape.AllVertices().Max(v => Math.Abs(v.Point.Z)), 6);
        Assert.Single(flat.History.Generated(square.AllEdges()[0]));

        ShapeWithHistory<Face> domed = Surfaces.Fill(boundary, new FillOptions { Points = [new Point3D(5, 5, 2)] }).Value;
        Assert.True(domed.Shape.TryFindSurface(-1, out Surface? surface));
        Assert.NotNull(surface);
        Assert.Equal(2, MaxZOfSurface(surface!), 1);

        KernelAssert.Throws<ArgumentException>(() => Surfaces.Fill([]));
        KernelAssert.Throws<ArgumentException>(() => Surfaces.Fill([new FillConstraint(square.AllEdges()[0], Continuity.C2)]));
    }

    [Fact]
    public void A_filling_whose_boundary_leaves_its_plate_undetermined_fails_carrying_the_face()
    {
        // a saddle ring z = 2 cos 2t over a circle: the degree-3 plate's quadratic x^2 + y^2 - r^2 vanishes on the
        // boundary, so its middle is left to rounding (OCCT's face: 12.7 below the ring, where symmetry puts it at 0)
        Point3D[] ring = [.. Enumerable.Range(0, 24).Select(k =>
        {
            double t = 2 * Math.PI * k / 24;
            return new Point3D(10 * Math.Cos(t), 10 * Math.Sin(t), 2 * Math.Cos(2 * t));
        })];
        Edge edge = ShapeFactory.FromCurve(GeometryOperations.Interpolate(ring, new InterpolationOptions { Periodic = true }).Value).Value;
        Result<ShapeWithHistory<Face>> undetermined = Surfaces.Fill([new FillConstraint(edge)]);
        Assert.False(undetermined.IsSuccess);
        Diagnostic error = Assert.Single(undetermined.Diagnostics, d => d.IsError);
        Assert.Equal(ConstructionDiagnostics.FillUndetermined, error.Code);
        Assert.True(error.TryGetValue("spread", out double spread) && spread > 100 * 1e-4, $"spread {spread}");
        Assert.True(error.TryGetValue("allowed", out double allowed) && allowed > 0);
        Assert.True(error.TryGetValue("realized", out double realized) && realized > allowed, $"realized {realized}");
        Assert.True(undetermined.TryGetInvalid(out ShapeWithHistory<Face>? face) && face is not null);

        // degree 2's free polynomial is linear, which a ring determines: the same boundary fills, its middle near 0
        ShapeWithHistory<Face> flat = Surfaces.Fill([new FillConstraint(edge)], new FillOptions { Degree = 2 }).Value;
        Assert.True(flat.Shape.TryFindSurface(-1, out Surface? surface));
        Assert.True(surface!.TryProjectNearest(new Point3D(0, 0, 0), out SurfacePoint nearest));
        Assert.Equal(0, nearest.Point.Z, 2);
    }

    [Fact]
    public void A_boundary_going_on_straight_while_its_slope_jumps_fails_at_degree_3_and_fills_at_degree_2()
    {
        // a square whose two opposite sides are each two straight pieces meeting in line, rising then falling: they go on
        // straight in the plate's parameters (its plane) while bending in space, and a degree-3 plate is smooth there
        Edge[] edges =
        [
            ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(5, 0, 1)).Value,
            ShapeFactory.Line(new Point3D(5, 0, 1), new Point3D(10, 0, 0)).Value,
            ShapeFactory.Line(new Point3D(10, 0, 0), new Point3D(10, 10, 0)).Value,
            ShapeFactory.Line(new Point3D(10, 10, 0), new Point3D(5, 10, 1)).Value,
            ShapeFactory.Line(new Point3D(5, 10, 1), new Point3D(0, 10, 0)).Value,
            ShapeFactory.Line(new Point3D(0, 10, 0), new Point3D(0, 0, 0)).Value,
        ];
        Result<ShapeWithHistory<Face>> kinked = Surfaces.Fill([.. edges.Select(e => new FillConstraint(e))]);
        Assert.False(kinked.IsSuccess);
        Diagnostic error = Assert.Single(kinked.Diagnostics, d => d.IsError);
        Assert.Equal(ConstructionDiagnostics.FillSlopeKink, error.Code);
        Assert.True(error.TryGetValue("bend", out double bend));
        Assert.Equal(2 * Math.Atan(0.2), bend, 6);
        Assert.True(error.TryGetValue("turn", out double turn) && turn < 1e-9);

        // degree 2 is only continuous across it, and fills
        Assert.True(Surfaces.Fill([.. edges.Select(e => new FillConstraint(e))], new FillOptions { Degree = 2 }).IsSuccess);
    }

    [Fact]
    public void A_joint_that_turns_on_the_initial_surface_given_fills_at_degree_3()
    {
        // a loop on the lower half of the cylinder x^2 + z^2 = 100 (axis y), with V-joints at (10, 0, 0) and (-10, 0, 0):
        // straight in the loop's mean plane, but corners on the cylinder, whose parameters the plate is solved in
        const double R = 10, L = 20, phi = 0.5;
        static Point3D On(double theta, double y) => new(R * Math.Cos(theta), y, R * Math.Sin(theta));
        static Point3D[] Path(Func<double, (double Theta, double Y)> at)
            => [.. Enumerable.Range(0, 17).Select(k => { (double t, double y) = at(k / 16.0); return On(t, y); })];
        Point3D[][] parts =
        [
            Path(t => (-phi * (1 - t), -L * (1 - t))),
            Path(t => (-phi * t, L * t)),
            Path(t => (-phi - (Math.PI - 2 * phi) * t, L)),
            Path(t => (-(Math.PI - phi) - phi * t, L * (1 - t))),
            Path(t => (-Math.PI + phi * t, -L * t)),
            Path(t => (-(Math.PI - phi) + (Math.PI - 2 * phi) * t, -L)),
        ];
        for (int i = 0; i < parts.Length; i++)
        {
            parts[i][^1] = parts[(i + 1) % parts.Length][0];
        }
        FillConstraint[] loop = [.. parts.Select(p => new FillConstraint(ShapeFactory.FromCurve(GeometryOperations.Interpolate(p).Value).Value))];
        Shape cylinder = Primitives.Cylinder(R, 4 * L, new Frame3D(new Point3D(0, -2 * L, 0), Direction3D.UnitY)).Value.Shape;
        Face lateral = cylinder.AllFaces().Single(f => !f.TryFindSurface(1e-7, out _, planarOnly: true));
        Result<ShapeWithHistory<Face>> onCylinder = Surfaces.Fill(loop, new FillOptions { InitialSurface = lateral });
        Assert.True(onCylinder.IsSuccess, onCylinder.Error?.Message);
        Assert.True(onCylinder.Value.Shape.TryGetSurface(out Surface? surface));
        Assert.True(surface!.TryProjectNearest(new Point3D(0, 0, -20), out SurfacePoint bottom));
        Assert.Equal(-R, bottom.Point.Z, 1);
    }

    [Fact]
    public void A_joint_that_turns_on_a_stretched_initial_surface_fills_at_degree_3()
    {
        // a five-edge polygon on a cylinder of radius 1,000 (axis z), 10 by 20 along the arc, its top side two pieces
        // turning 0.02 rad at the middle, filled on that cylinder: the cylinder's u is an angle, so the joint's turn is
        // 2e-5 in raw parameters, and judged there it was refused; it is judged in the surface's metric (review 2)
        const double R = 1000;
        static Point3D On(double s, double z) => new(R * Math.Cos(s / R), R * Math.Sin(s / R), z);
        (double S, double Z)[] corners = [(0, 0), (10, 0), (10, 20), (5, 20.05), (0, 20)];
        FillConstraint[] loop = [.. Enumerable.Range(0, corners.Length).Select(i =>
        {
            (double s0, double z0) = corners[i];
            (double s1, double z1) = corners[(i + 1) % corners.Length];
            Point3D[] points = [.. Enumerable.Range(0, 17).Select(k => On(s0 + (s1 - s0) * k / 16, z0 + (z1 - z0) * k / 16))];
            return new FillConstraint(ShapeFactory.FromCurve(GeometryOperations.Interpolate(points).Value).Value);
        })];
        Shape cylinder = Primitives.Cylinder(R, 40, new Frame3D(new Point3D(0, 0, -10), Direction3D.UnitZ)).Value.Shape;
        Face lateral = cylinder.AllFaces().Single(f => !f.TryFindSurface(1e-7, out _, planarOnly: true));
        Result<ShapeWithHistory<Face>> filled = Surfaces.Fill(loop, new FillOptions { InitialSurface = lateral });
        Assert.True(filled.IsSuccess, filled.Error?.Message);
    }

    [Fact]
    public void A_sphere_caps_rim_filled_tangent_to_it_fills_at_degree_3_as_the_plates_paraboloid()
    {
        // the rim at z0 = 6 of a sphere of radius 10, G1 to it: the degree-3 plate's energy is zero on the quadratic
        // z0 + (rho^2 - r^2) / (2 z0), which meets every value and slope exactly, so it is the plate, determined; its slope
        // rows are judged as precisely as a value over the half side (decision 89001), where at the angular tolerance
        // alone the quadratic counted as free and the cap failed undetermined
        Shape cap = Primitives.Sphere(10, new SphereOptions { MinLatitude = Angle.FromRadians(Math.Asin(0.6)) }).Value.Shape;
        Face flat = cap.AllFaces().Single(f => f.TryFindSurface(1e-7, out _, planarOnly: true));
        Face sphere = cap.AllFaces().Single(f => !f.IsSame(flat));
        Edge rim = flat.AllEdges().Single(e => !e.IsDegenerate);
        Result<ShapeWithHistory<Face>> filled = Surfaces.Fill([new FillConstraint(rim, Continuity.G1) { AdjacentFace = sphere }]);
        Assert.True(filled.IsSuccess, filled.Error?.Message);
        Assert.True(filled.Value.Shape.TryGetSurface(out Surface? surface));
        Assert.True(surface!.TryProjectNearest(new Point3D(0, 0, 20), out SurfacePoint top));
        Assert.Equal(6 + 64 / 12.0, top.Point.Z, 2);
        // symmetric about the axis, to a tenth of the tolerance
        double Gap(double x, double y) => surface.TryProjectNearest(new Point3D(x, y, 20), out SurfacePoint p) ? p.Point.DistanceTo(new Point3D(x, y, 20)) : double.NaN;
        double reference = Gap(4, 0);
        foreach ((double x, double y) in new[] { (0.0, 4.0), (-4.0, 0.0), (0.0, -4.0), (4 / Math.Sqrt(2), 4 / Math.Sqrt(2)) })
        {
            Assert.Equal(reference, Gap(x, y), 5);
        }
    }

    [Fact]
    public void A_long_narrow_strip_fills_at_degree_3()
    {
        // 3,000 by 1: the measure's polynomials, scaled by one half side, put the short side's v^2 and v^4 below rounding
        // and it couldn't be computed, which failed the fill with an infinite value; scaled by each side it measures
        // the strip (review 1)
        const double A = 3000;
        static Point3D At(double x, double y) => new(x, y, 0.1 * Math.Sin(6 * Math.PI * x / A) + 0.05 * y);
        Point3D[][] sides =
        [
            [.. Enumerable.Range(0, 25).Select(k => At(-A / 2 + A * k / 24, -0.5))],
            [.. Enumerable.Range(0, 5).Select(k => At(A / 2, -0.5 + k / 4.0))],
            [.. Enumerable.Range(0, 25).Select(k => At(A / 2 - A * k / 24, 0.5))],
            [.. Enumerable.Range(0, 5).Select(k => At(-A / 2, 0.5 - k / 4.0))],
        ];
        Result<ShapeWithHistory<Face>> strip = Surfaces.Fill([.. sides.Select(p => new FillConstraint(ShapeFactory.FromCurve(GeometryOperations.Interpolate(p).Value).Value))]);
        Assert.True(strip.IsSuccess, strip.Error?.Message);
        Assert.DoesNotContain(strip.Diagnostics, d => d.Code == ConstructionDiagnostics.FillUnmeasured);
    }

    [Fact]
    public void A_flat_circle_fills_though_its_plate_leaves_the_quadratic_free()
    {
        // the same ring flat, tilted: the degree-3 plate's quadratic is as free, but nothing pulls the plate along it, so
        // the face is the circle's plane and fills
        Point3D[] ring = [.. Enumerable.Range(0, 24).Select(k =>
        {
            double t = 2 * Math.PI * k / 24;
            return new Point3D(10 * Math.Cos(t), 10 * Math.Sin(t) * Math.Cos(0.3), 5 + 10 * Math.Sin(t) * Math.Sin(0.3));
        })];
        Edge edge = ShapeFactory.FromCurve(GeometryOperations.Interpolate(ring, new InterpolationOptions { Periodic = true }).Value).Value;
        ShapeWithHistory<Face> cap = Surfaces.Fill([new FillConstraint(edge)]).Value;
        Assert.True(cap.Shape.TryFindSurface(-1, out Surface? surface));
        Assert.True(surface!.TryProjectNearest(new Point3D(0, 0, 5), out SurfacePoint nearest));
        Assert.Equal(0, nearest.Point.DistanceTo(new Point3D(0, 0, 5)), 6);
    }

    private static double MaxZOfSurface(Surface surface)
    {
        double max = double.MinValue;
        for (int i = 0; i <= 10; i++)
        {
            for (int j = 0; j <= 10; j++)
            {
                (Interval u, Interval v) = surface.Bounds;
                max = Math.Max(max, surface.Evaluate(u.Minimum + (u.Maximum - u.Minimum) * i / 10, v.Minimum + (v.Maximum - v.Minimum) * j / 10).Z);
            }
        }
        return max;
    }

    [Fact]
    public void A_helix_rises_by_its_pitch()
    {
        Wire helix = Sweeps.Helix(5, 2, 10).Value;
        Point3D[] ends = [.. helix.AllVertices().Select(v => v.Point)];
        Assert.Contains(ends, p => p.DistanceTo(new Point3D(5, 0, 0)) < 1e-6);
        Assert.Contains(ends, p => p.DistanceTo(new Point3D(5, 0, 10)) < 1e-6);

        Wire cone = Sweeps.Helix(new Frame3D(new Point3D(0, 0, 1), Direction3D.UnitZ), 5, 2, 10, new HelixOptions { EndRadius = 2 }).Value;
        Assert.Contains(cone.AllVertices(), v => v.Point.DistanceTo(new Point3D(2, 0, 11)) < 1e-6);

        KernelAssert.Throws<ArgumentOutOfRangeException>(() => Sweeps.Helix(5, 0, 10));
        KernelAssert.Throws<ArgumentOutOfRangeException>(() => Sweeps.Helix(5, 2, 10, new HelixOptions { EndRadius = -1 }));
    }

    // Upstream 3f3d32d9f3 (decision 2353): a taper under 1e-4 radians was taken for none, so the helix ended at its
    // start radius; every point of a conical helix is at the radius its height gives
    [Theory]
    [InlineData(10.0, 10.005)]
    [InlineData(10.0, 10.0 - 0.002)]
    [InlineData(5.0, 2.0)]
    [InlineData(2.0, 6.0)]
    public void A_conical_helix_is_at_the_radius_its_height_gives(double radius, double endRadius)
    {
        const double height = 100, pitch = 10;
        Wire helix = Sweeps.Helix(radius, pitch, height, new HelixOptions { EndRadius = endRadius }).Value;
        Assert.Contains(helix.AllVertices(), v => v.Point.DistanceTo(new Point3D(endRadius, 0, height)) < 1e-6);
        double worst = 0;
        foreach (Edge edge in helix.AllEdges())
        {
            EdgeCurve curve = edge.ToCurve();
            for (int i = 0; i <= 50; i++)
            {
                Point3D p = curve.Evaluate(curve.Range.Minimum + (curve.Range.Maximum - curve.Range.Minimum) * i / 50);
                double expected = radius + (endRadius - radius) * p.Z / height;
                worst = Math.Max(worst, Math.Abs(Math.Sqrt(p.X * p.X + p.Y * p.Y) - expected));
            }
        }
        Assert.True(worst < 1e-4, $"{worst} from the cone");
    }

    [Fact]
    public void A_sweep_follows_its_spine()
    {
        Wire profile = Wire.FromEdges([Edge.Circle(new Circle3D(Frame3D.XY, 1)).Value]).Value;
        Wire spine = Wire.FromEdges([Edge.Line(Point3D.Origin, new Point3D(0, 0, 20)).Value]).Value;
        ShapeWithHistory<Shape> tube = Sweeps.Sweep(profile, spine).Value;
        Assert.Equal(ShapeKind.Solid, tube.Shape.Type);
        Assert.Equal(20, MaxZ(tube.Shape), 9);
        ShapeWithHistory<Shape> open = Sweeps.Sweep(profile, spine, new SweepOptions { MakeSolid = false, Frame = SweepFrame.Frenet }).Value;
        Assert.NotEqual(ShapeKind.Solid, open.Shape.Type);
        KernelAssert.Throws<ArgumentException>(() => Sweeps.Sweep(profile, spine, new SweepOptions { Frame = SweepFrame.Binormal }));
    }

    // OCCT #304 and #302 (decision 2357): FreeCAD wrote the profile's vertex with a tolerance of 2e8; the sweep made
    // its two ends one vertex and threw from BuildEdge, saying nothing of why. It now refuses the profile and says so,
    // and the same profile with a sane tolerance sweeps into the solid it should
    [Fact]
    public void A_sweep_refuses_a_profile_whose_tolerance_is_past_its_size()
    {
        Point3D[] poles =
        [
            new(229.056446632, 196.610742917, 211.513), new(199.755909066, 166.946766054, 211.513),
            new(150.934005737, 117.519287109, 211.513000488), new(167.296920776, 120.491096497, 215.253005981),
            new(109.373835318, 98.0903250257, 215.253), new(57.488822937, 78.0246734619, 215.253005981),
        ];
        Wire spine = Wire.FromEdges([Edge.FromCurve(new BezierCurve3D(poles)).Value]).Value;
        var frame = new Frame3D(poles[0], new Direction3D(new Vector3D(poles[0], poles[1])));
        Wire profile = Wire.FromEdges([Edge.Circle(new Circle3D(frame, 7.275)).Value]).Value;
        ShapeWithHistory<Shape> tube = Sweeps.Sweep(profile, spine).Value;
        Assert.Equal(ShapeKind.Solid, tube.Shape.Type);
        double volume = Kerf.Measurement.MeasureOperations.IntegrateVolume(tube.Shape).Value;
        Assert.True(volume > 0.99 * Math.PI * 7.275 * 7.275 * 211.5, $"volume {volume}");

        // the profile as FreeCAD wrote it: the same circle, its vertex's tolerance 198472167.324529
        using var stream = new MemoryStream();
        Assert.True(Kerf.Exchange.Brep.Write(profile, stream).IsSuccess);
        string text = System.Text.Encoding.UTF8.GetString(stream.ToArray());
        int vertex = text.IndexOf("\nVe\n", StringComparison.Ordinal);
        int line = text.IndexOf('\n', vertex + 4);
        text = text[..(vertex + 4)] + "198472167.324529" + text[line..];
        Shape faulty = Kerf.Exchange.Brep.Read(new MemoryStream(System.Text.Encoding.UTF8.GetBytes(text))).Value;
        Result<ShapeWithHistory<Shape>> refused = Sweeps.Sweep(faulty, spine);
        Assert.False(refused.IsSuccess);
        Assert.Equal(DiagnosticCode.InvalidInput, refused.Error!.Code);
        Assert.Contains("tolerance of 1.98E+08", refused.Error.Message, StringComparison.Ordinal);
    }

    // OCCT #639 (decision 2358): two T-shaped profiles with a stem 0.007 wide along a spine with a corner of 19
    // degrees, with right or round corners. The sweeps' intersection at the corner merges the stem's sides into one vertex, and
    // OCCT failed with "command not done" from an edge's maker; Kerf still fails, and now says why. The transformed transition makes it
    [Fact]
    public void A_right_corner_too_tight_for_its_profile_fails_saying_why()
    {
        Wire spine = Fixtures.Named("issue639-traceline").AllWires()[0];
        Shape[] profiles = [Fixtures.Named("issue639-profile_1").AllWires()[0], Fixtures.Named("issue639-profile_2").AllWires()[0]];
        Result<ShapeWithHistory<Shape>> right = Sweeps.Sweep(profiles, spine, new SweepOptions { Transition = TransitionMode.RightCorner });
        Assert.False(right.IsSuccess);
        Assert.Contains("too thin there for the corner to be trimmed", right.Error!.Message, StringComparison.Ordinal);
        Result<ShapeWithHistory<Shape>> round = Sweeps.Sweep(profiles, spine, new SweepOptions { Transition = TransitionMode.RoundCorner });
        Assert.Contains("too thin there for the corner to be trimmed", round.Error!.Message, StringComparison.Ordinal);
        // Transformed builds it, turning the section round the corner, and says the volume there is wrong (decision 86005)
        Result<ShapeWithHistory<Shape>> transformed = Sweeps.Sweep(profiles, spine, new SweepOptions { Transition = TransitionMode.Transformed });
        Assert.True(transformed.IsSuccess, transformed.Error?.Message);
        Assert.Contains(transformed.Diagnostics, d => d.Code == ConstructionDiagnostics.SweepTransformedCorner);
    }

    [Fact]
    public void A_loft_through_sections_and_its_failure()
    {
        ShapeWithHistory<Shape> loft = Sweeps.Loft([Square(10), Square(10, 5), Square(10, 12)], new LoftOptions { Ruled = true }).Value;
        Assert.Equal(ShapeKind.Solid, loft.Shape.Type);
        Assert.Equal(12, MaxZ(loft.Shape), 9);

        Wire triangle = Wire.Polygon([new(0, 0, 5), new(1, 0, 5), new(0, 1, 5)], closed: true).Value;
        var apexInside = Sweeps.Loft([Square(10), Vertex.VertexAt(new Point3D(5, 5, 5)), Square(10, 12)]);
        Assert.False(apexInside.IsSuccess);
        Assert.Equal("construction.loft-wrong-usage", apexInside.Error!.Code.Value);
        Assert.True(Sweeps.Loft([Square(10), triangle]).IsSuccess);
        KernelAssert.Throws<ArgumentException>(() => Sweeps.Loft([Square(1)]));

        // A closed section and an open one: the sections differ, under the code a program can test for
        Wire open = Wire.Polygon([new(0, 0, 5), new(1, 0, 5), new(0, 1, 5)], closed: false).Value;
        var mixed = Sweeps.Loft([Square(10), open]);
        Assert.False(mixed.IsSuccess);
        Assert.Equal(ConstructionDiagnostics.LoftSectionsDiffer, mixed.Error!.Code);
        Assert.Equal("construction.loft-sections-differ", ConstructionDiagnostics.LoftSectionsDiffer.Value);
    }

    [Fact]
    public void Ruled_surfaces_join_edges_and_wires()
    {
        Edge a = Edge.Line(new(0, 0, 0), new(1, 0, 0)).Value;
        Edge b = Edge.Line(new(0, 1, 1), new(1, 1, 1)).Value;
        Assert.Equal(ShapeKind.Face, Sweeps.Ruled(a, b).Value.Shape.Type);
        Assert.Equal(4, Sweeps.Ruled(Square(1), Square(1, 2)).Value.Shape.AllFaces().Length);
    }

    [Fact]
    public void Sweeps_are_cancelled_by_their_token()
    {
        using var source = new CancellationTokenSource();
        source.Cancel();
        Face face = Face.FromWire(Square(10)).Value;
        Assert.Throws<OperationCanceledException>(() => face.Extrude(new Vector3D(0, 0, 1), cancellationToken: source.Token));
        Assert.Throws<OperationCanceledException>(() => Sweeps.Loft([Square(10), Square(10, 5)], cancellationToken: source.Token));
    }

    [Fact]
    public void Transforms_make_new_shapes_with_their_history()
    {
        Solid box = Solid.Box(1, 1, 1).Value;
        ShapeWithHistory<Shape> moved = box.Transformed(Transform3D.Translation(new Vector3D(0, 0, 5))).Value;
        Assert.Equal(6, MaxZ(moved.Shape), 12);
        ShapeWithHistory<Shape> scaled = box.Scaled(3, Point3D.Origin).Value;
        Assert.Equal(3, MaxZ(scaled.Shape), 12);
        Assert.Single(scaled.History.Modified(box.AllFaces()[0]));
        ShapeWithHistory<Shape> mirrored = box.Mirrored(new Frame3D(Point3D.Origin, Direction3D.UnitZ)).Value;
        Assert.Equal(0, MaxZ(mirrored.Shape), 12);
        KernelAssert.Throws<ArgumentOutOfRangeException>(() => box.Scaled(0, Point3D.Origin));
    }

    [Fact]
    public void A_wire_projects_onto_a_shape_or_says_it_misses()
    {
        Solid box = Solid.Box(10, 10, 10).Value;
        Wire small = Wire.Polygon([new(2, 2, 20), new(4, 2, 20), new(4, 4, 20), new(2, 4, 20)], closed: true).Value;
        var onto = ShapeProjections.Project(small, box, Direction3D.UnitZ.Reversed());
        Assert.True(onto.IsSuccess);
        Assert.NotEmpty(onto.Value);
        Wire away = Wire.Polygon([new(50, 50, 20), new(52, 50, 20), new(52, 52, 20)], closed: true).Value;
        Assert.Equal(ConstructionDiagnostics.ProjectionEmpty, ShapeProjections.Project(away, box, Direction3D.UnitZ).Error!.Code);
    }

    [Fact]
    public void A_solid_of_no_volume_is_a_failure_carrying_it()
    {
        Wire square = Wire.Polygon([new(0, 0, 0), new(10, 0, 0), new(10, 10, 0), new(0, 10, 0)], closed: true).Value;
        Wire inner = Wire.Polygon([new(2, 2, 0), new(8, 2, 0), new(8, 8, 0), new(2, 8, 0)], closed: true).Value;
        Wire path = Wire.Polygon([new(0, 0, 0), new(20, 0, 0)], closed: false).Value;
        Face face = Face.FromWire(square).Value;

        void Empty(Result<ShapeWithHistory<Shape>> made)
        {
            Assert.True(made.IsFailure);
            Assert.True(made.TryGetInvalid(out ShapeWithHistory<Shape>? shape));
            Assert.Equal(0, shape.Shape.IntegrateVolume().Value, 1e-6);
        }

        // The direction in the profile's plane
        Result<ShapeWithHistory<Shape>> flat = face.Extrude(new Vector3D(1, 0, 0));
        Empty(flat);
        Assert.Equal(ConstructionDiagnostics.NoVolume, flat.Error!.Code);
        // Sections in one plane
        Result<ShapeWithHistory<Shape>> loft = Sweeps.Loft([square, inner], new LoftOptions { MakeSolid = true });
        Empty(loft);
        Assert.Equal(ConstructionDiagnostics.NoVolume, loft.Error!.Code);
        // A path in the section's plane
        Empty(Sweeps.Sweep(square, path, new SweepOptions { MakeSolid = true }));
        Empty(Sweeps.Sweep(square, path, new SweepOptions { MakeSolid = true, Frame = SweepFrame.Fixed, FixedFrame = Frame3D.XY, TryOtherFrames = false }));

        // What's left is its volume, however thin: base times height
        Assert.Equal(100 * 1e-6, face.Extrude(new Vector3D(1, 0, 1e-6)).Value.Shape.IntegrateVolume().Value, 1e-9);
        Assert.Equal(300, face.Extrude(new Vector3D(0, 0, 3)).Value.Shape.IntegrateVolume().Value, 1e-9);
        // Asked not to check, it comes back as it was
        Assert.True(face.Extrude(new Vector3D(1, 0, 0), new ExtrudeOptions { CheckResult = false }).IsSuccess);
        // The profile turned to the path has its volume: area times length
        Assert.Equal(100 * 20, Sweeps.Sweep(square, path, new SweepOptions { MakeSolid = true, TurnProfileNormalToPath = true, TryOtherFrames = false }).Value.Shape.IntegrateVolume().Value, 1e-6);
    }
}
