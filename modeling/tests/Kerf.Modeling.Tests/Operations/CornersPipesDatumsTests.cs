// A margin on a bounding box, corners cut off solids, pipes and datum planes (lane PFA, decisions 4030 to 4032)
using static Kerf.Modeling.Operations;
using static Kerf.Modeling.Tests.Operations.PartFeatureWorlds;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;

public class CornersPipesDatumsTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    private static Vertex Corner(Part part, Point3D at) => part.Vertices().OrderBy(v => v.Point.DistanceTo(at)).First();

    // ---- The bounding box's margin ----

    [Theory]
    [InlineData(1e-3)]
    [InlineData(1)]
    [InlineData(1e3)]
    public void A_box_with_a_margin(double s)
    {
        var part = Placement.Translation(100 * s, -50 * s, 7 * s) * new Cylinder(5 * s, 20 * s);
        var made = Made(BoundingBox(part, 2 * s), 14 * 14 * 24 * s * s * s, 1e-6);
        Assert.True(made.Center().DistanceTo(P(100 * s, -50 * s, 7 * s)) < 1e-6 * s);
        Made(BoundingBox(part, -2 * s), 6 * 6 * 16 * s * s * s, 1e-6);
        Made(BoundingBox(part, 0), 10 * 10 * 20 * s * s * s, 1e-6);
        Made(BoundingBox(part, -4.99 * s), 0.02 * 0.02 * 10.02 * s * s * s, 2e-2);
        var limit = Refused(BoundingBox(part, -5 * s), ModelingDiagnostics.ConstructionFailed, "more than");
        Assert.Equal(-5 * s, limit!.Value, 1e-6 * s);
    }

    [Fact]
    public void A_flat_shapes_box_is_twice_the_margin_thick()
    {
        Made(BoundingBox(new Rectangle(10, 6), 1), 12 * 8 * 2);
        Refused(BoundingBox(new Rectangle(10, 6), 0), ModelingDiagnostics.ConstructionFailed);
        Assert.True(BoundingBox(new Part(), 1).Value.IsEmpty);
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => BoundingBox(new Box(1, 1, 1), double.NaN));
    }

    // ---- Corners cut off ----

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void A_boxs_corner_loses_a_sixth_of_the_cube(string world)
    {
        var (s, at) = Of(world);
        var box = at * new Box(10 * s, 8 * s, 6 * s);
        var v = s * s * s;
        var made = Made(Chamfer(box, [box.Vertices()[0]], 3 * s), (480 - 4.5) * v);
        Assert.Equal((7, 15, 10), (made.Faces().Count, made.Edges().Count, made.Vertices().Count));
        // All eight, each up to half of the shortest edge, 6: at 3 the cuts meet along it
        Made(Chamfer(box, box.Vertices(), 2.9 * s), (480 - 8 * 2.9 * 2.9 * 2.9 / 6) * v);
        Made(Chamfer(box, box.Vertices(), 3 * s), (480 - 36) * v);
        Assert.Equal(3 * s, Refused(Chamfer(box, box.Vertices(), 3.01 * s), ModelingDiagnostics.ChamferFailed, "both ends")!.Value, 1e-9 * s);
        // One alone, up to the whole of it
        Made(Chamfer(box, [box.Vertices()[0]], 6 * s), (480 - 36) * v);
        Assert.Equal(6 * s, Refused(Chamfer(box, [box.Vertices()[0]], 6.01 * s), ModelingDiagnostics.ChamferFailed)!.Value, 1e-9 * s);
    }

    [Fact]
    public void Slanted_corners_and_a_pyramids_tip()
    {
        // A square pyramid 10 wide and 10 high: four edges at its tip, whose points at a distance are level. Its edges are sqrt(150) long
        // (two roofs across each other)
        Part Roof(Frame3D on) => Extrude(FillOutline([new Polyline([on.Origin + on.XDirection.ToVector() * -5, on.Origin + on.XDirection.ToVector() * 5, P(0, 0, 10)], close: true)]).Value,
                                         10, new ModelExtrudeOptions { BothDirections = true }).Value;
        var half = (Part)(Roof(Frame3D.XZ) & Roof(Frame3D.YZ));
        var d = 3.0;
        var h = d * 10 / Math.Sqrt(150);
        var tip = Corner(half, P(0, 0, 10));
        Made(Chamfer(half, [tip], d), 1000.0 / 3 - 100 * (h / 10) * (h / 10) * h / 3, 1e-6);
        // A base corner: along two base edges and a slanted one, |det| / 6
        var slant = new Vector3D(-5, -5, 10) * (d / Math.Sqrt(150));
        Made(Chamfer(half, [Corner(half, P(5, 5, 0))], d), 1000.0 / 3 - Math.Abs(d * d * slant.Z) / 6, 1e-6);
    }

    // GitHub issue 294: a pin standing on the corner was left floating, a second solid, with nothing said. Decision 4189
    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void A_cut_that_would_leave_a_pin_loose_is_refused(string world)
    {
        var (s, at) = Of(world);
        var up = new Alignment(Align.Center, Align.Center, Align.Minimum);
        var part = at * (Part)(Placement.Translation(15 * s, 10 * s, -10 * s) * new Box(30 * s, 20 * s, 10 * s, align: up) + Placement.Translation(2 * s, 2 * s, 0) * new Cylinder(s, 5 * s, align: up));
        var corner = Corner(part, P(0, 0, 0).Transformed(at.Transform));
        Made(Chamfer(part, [corner], 2 * s), (6000 + 5 * Math.PI - 8 / 6.0) * s * s * s, 1e-6);
        Refused(Chamfer(part, [corner], 6 * s), ModelingDiagnostics.ChamferFailed, "2 pieces");
        Refused(Chamfer(part, [corner], 8 * s), ModelingDiagnostics.ChamferFailed, "2 pieces");
        // Two parts that were apart already may still be cut
        var two = (Part)(part + at * (Part)(Placement.Translation(100 * s, 0, 0) * new Box(10 * s, 10 * s, 10 * s)));
        var cut = Chamfer(two, [Corner(two, P(95 * s, -5 * s, 5 * s).Transformed(at.Transform))], 3 * s).Value;
        Assert.Equal(2, cut.Solids().Count);
        Assert.Equal(1, cut.Volume / ((7000 + 5 * Math.PI - 4.5) * s * s * s), 1e-6);
    }

    // GitHub issue 295: 25 on this box said that 20 fits, and 20 that 10 does
    [Fact]
    public void The_most_that_fits_is_the_shortest_edges()
    {
        var box = new Box(30, 20, 10);
        foreach (var d in new[] { 10.1, 15, 20, 25, 50 })
            foreach (var corner in box.Vertices())
                Assert.Equal(10, Refused(Chamfer(box, [corner], d), ModelingDiagnostics.ChamferFailed, "The most that fits it is 10")!.Value, 1e-9);
        // Over all the corners given, whichever comes first: the wedge's thin end is 2 high, and its other corners' edges are 10 and more
        var thin = Extrude(FillOutline([new Polyline([P(0, 0), P(40, 0), P(40, 2), P(0, 10)], close: true)]).Value, 30).Value;
        Vertex[] apart = [Corner(thin, P(0, 0, 0)), Corner(thin, P(40, 2, 30))];
        foreach (var order in new[] { apart, [apart[1], apart[0]] })
            Assert.Equal(2, Refused(Chamfer(thin, order, 20), ModelingDiagnostics.ChamferFailed, "is 2")!.Value, 1e-9);
        Assert.True(Chamfer(thin, apart, 2).IsSuccess);
    }

    [Fact]
    public void Corners_that_have_no_flat_cut()
    {
        // An L: the inside corner's top runs on past it
        var ell = (Part)(new Box(20, 20, 10) - (Placement.Translation(5, 5, 0) * new Box(10, 10, 30)));
        Refused(Chamfer(ell, [Corner(ell, P(0, 0, 5))], 1), ModelingDiagnostics.ChamferFailed, "stick out");
        Made(Chamfer(ell, [Corner(ell, P(-10, -10, 5))], 1), 3000 - 1.0 / 6);
        var rod = new Cylinder(5, 10);
        Refused(Chamfer(rod, [rod.Vertices()[0]], 1), ModelingDiagnostics.ChamferFailed, "curved");
        var other = new Box(10, 8, 6);
        Refused(Chamfer(new Box(10, 8, 6), [other.Vertices()[0]], 1), ModelingDiagnostics.ForeignSelection);
        // A hole that runs into the corner leaves less to remove
        var holed = (Part)(new Box(10, 10, 10) - (Placement.Translation(4, 4, 0) * new Cylinder(0.5, 30)));
        Assert.True(Chamfer(holed, [Corner(holed, P(5, 5, 5))], 4).Value.Volume > holed.Volume - 64.0 / 6);
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => Chamfer(other, [other.Vertices()[0]], 0));
    }

    [Fact]
    public void A_mirrored_parts_corner()
    {
        var part = (Part)Mirror(Placement.Translation(20, 0, 0) * new Box(10, 8, 6), Frame3D.YZ);
        Made(Chamfer(part, [part.Vertices()[3]], 2), 480 - 8.0 / 6);
    }

    // ---- Pipes ----

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void A_pipe_holds_its_section_times_its_length(string world)
    {
        var (s, at) = Of(world);
        var v = s * s * s;
        // Pappus: the section's area times the path of its center
        var arc = at * new CenterArc(P(0, 0), 30 * s, Angle.Zero, Angle.FromDegrees(90));
        Made(Pipe(arc, 4 * s, 1 * s).Map(p => p.Shape), 7 * Math.PI * 15 * Math.PI * v, 1e-6);
        Made(Pipe(arc, 4 * s).Map(p => p.Shape), 16 * Math.PI * 15 * Math.PI * v, 1e-6);
        Made(Pipe(at * new Line(P(0, 0), P(50 * s, 0, 10 * s)), 4 * s, 3.9 * s).Map(p => p.Shape), (16 - 0.01) * Math.PI * Math.Sqrt(2600) * v, 1e-6);
    }

    [Fact]
    public void Pipes_that_cannot_be_made()
    {
        var line = new Line(P(0, 0), P(50, 0));
        Assert.Equal(4, Refused(Pipe(line, 4, 4).Map(p => p.Shape), ModelingDiagnostics.PipeFailed, "no bore"));
        var tight = new CenterArc(P(0, 0), 3.9, Angle.Zero, Angle.FromDegrees(90));
        Refused(Pipe(tight, 4, 1).Map(p => p.Shape), ModelingDiagnostics.SweepTooTight);
        Refused(Pipe(new Polyline([P(0, 0), P(50, 0), P(50, 50)]), 4, 1).Map(p => p.Shape), ModelingDiagnostics.SweepCorner);
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => Pipe(line, 0));
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => Pipe(line, 4, -1));
        // A ring
        Made(Pipe(new CenterArc(P(0, 0), 30, Angle.Zero, Angle.FromDegrees(360)), 4, 1).Map(p => p.Shape), 7 * Math.PI * 60 * Math.PI, 1e-6);
    }

    // ---- Datum planes ----

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void The_plane_that_touches_a_face(string world)
    {
        var (s, at) = Of(world);
        var rod = at * new Cylinder(5 * s, 20 * s);
        var side = rod.Faces().First(f => f.GeometryKind == GeometryKind.Cylinder);
        var on = P(5 * s * Math.Cos(1), 5 * s * Math.Sin(1), 3 * s);
        var frame = Local(at, Frame3D.TangentTo(side, at.Frame.FromLocalCoordinates(on)).Value);
        Assert.True(frame.Origin.DistanceTo(on) < 1e-9 * s + 5e-11);
        Assert.True((frame.ZDirection.ToVector() - new Vector3D(Math.Cos(1), Math.Sin(1), 0)).Magnitude < 1e-7);
        // A bore's faces its axis
        var tube = at * new Box(20 * s, 20 * s, 20 * s).Subtract(new Cylinder(5 * s, 30 * s)).Value;
        var bore = tube.Faces().First(f => f.GeometryKind == GeometryKind.Cylinder);
        Assert.True(Frame3D.TangentTo(bore, at.Frame.FromLocalCoordinates(on)).Value.ZDirection.ToVector()
                           .Dot(at.Frame.XDirection.ToVector() * Math.Cos(1) + at.Frame.YDirection.ToVector() * Math.Sin(1)) < -1 + 1e-9);
        // Off the face: off its surface, and on the surface past the face's end
        foreach (var off in new[] { P(6 * s, 0, 0), P(5 * s, 0, 11 * s) })
        {
            var refused = Frame3D.TangentTo(side, at.Frame.FromLocalCoordinates(off));
            Assert.Equal(ModelingDiagnostics.DatumFailed, refused.Error!.Code);
            Assert.True(refused.Error.TryGetValue(DiagnosticValue.Bound, out double by));
            Assert.Equal(s, by, 1e-8 * s + 1e-10);
        }
    }

    [Fact]
    public void Tips_and_poles()
    {
        var cone = new Cone(5, 0, 10);
        var skin = cone.Faces().First(f => f.GeometryKind == GeometryKind.Cone);
        Assert.Equal(ModelingDiagnostics.DatumFailed, Frame3D.TangentTo(skin, P(0, 0, 5)).Error!.Code);
        Assert.True(Frame3D.TangentTo(skin, P(0.001, 0, 4.998)).IsSuccess);
        // A ball's poles have a plane, though its U direction has none there
        foreach (var way in new[] { new Vector3D(0, 0, 1), new Vector3D(0, 0, -1), new Vector3D(0.6, 0, 0.8) })
            Assert.True((Frame3D.TangentTo(new Sphere(5).Faces()[0], P(0, 0) + way * 5).Value.ZDirection.ToVector() - way).Magnitude < 1e-9);
    }

    [Theory, MemberData(nameof(Names), MemberType = typeof(PartFeatureWorlds))]
    public void The_plane_between_parallel_faces(string world)
    {
        var (s, at) = Of(world);
        var box = at * new Box(10 * s, 8 * s, 6 * s);
        Face At(double x) => box.Faces().OrderBy(f => at.Frame.ToLocalCoordinates(f.Center()).DistanceTo(P(x * s, 0, 0))).First();
        var middle = Local(at, Frame3D.Between(At(-5), At(5)).Value);
        Assert.True(middle.Origin.DistanceTo(P(0, 0, 0)) < 1e-9 * s + 5e-11);
        Assert.True((middle.ZDirection.ToVector() - new Vector3D(1, 0, 0)).Magnitude < 1e-9);
        Assert.True((Local(at, Frame3D.Between(At(5), At(-5)).Value).ZDirection.ToVector() - new Vector3D(-1, 0, 0)).Magnitude < 1e-9);
    }

    [Fact]
    public void The_plane_between_slanted_faces_has_one_each_side()
    {
        var box = new Box(10, 8, 6);
        Face At(Point3D p) => box.Faces().OrderBy(f => f.Center().DistanceTo(p)).First();
        // The faces at +X and +Z cross along the edge x = 5, z = 3; the plane between them runs down into the box at 45 degrees
        var made = Frame3D.Between(At(P(5, 0, 0)), At(P(0, 0, 3))).Value;
        Assert.True((made.ZDirection.ToVector() - new Vector3D(-1, 0, 1).Normalized()).Magnitude < 1e-12);
        Assert.Equal(0, (P(5, 0, 3) - made.Origin).Dot(made.ZDirection.ToVector()), 12);
        // Nearly parallel ones, a millionth of a radian apart, are as parallel ones to a millionth
        var tilted = Placement.FromFrame(Frame3D.At(P(0, 0, 20), zDirection: new Vector3D(1e-6, 0, 1))) * new Rectangle(4, 4);
        var near = Frame3D.Between(new Rectangle(4, 4).Faces()[0], tilted.Faces()[0]).Value;
        Assert.Equal(1, near.ZDirection.ToVector().Z, 9);
        Assert.Equal(10, near.Origin.Z, 5);
        // A face whose center is on the crossing line
        var across = Placement.FromFrame(Frame3D.At(P(0, 0, 0), zDirection: new Vector3D(1, 0, 0))) * new Rectangle(4, 4);
        Assert.Equal(ModelingDiagnostics.DatumFailed, Frame3D.Between(new Rectangle(4, 4).Faces()[0], across.Faces()[0]).Error!.Code);
        Assert.Equal(ModelingDiagnostics.NotPlanar, Frame3D.Between(box.Faces()[0], new Sphere(1).Faces()[0]).Error!.Code);
    }
}
