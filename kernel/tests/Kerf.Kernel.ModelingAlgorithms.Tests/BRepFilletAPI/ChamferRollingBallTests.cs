// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// The rolling-ball chamfer (<see cref="ChamferMode.RollingBall"/>; lane SC2, decision 90703): the face through the contacts of a ball
/// of the radius rolled between the faces. Each answer against a closed form worked out here, or SolidCore's (fixtures 851 and 9522),
/// and the fillet-built path held to the closed-form one.
/// </summary>
public class ChamferRollingBallTests(ITestOutputHelper output)
{
    private static readonly ChamferOptions Ball = new() { Mode = ChamferMode.RollingBall };

    private static Shape Box(double x, double y, double z, double dx, double dy, double dz) =>
        Solid.Box(new Point3D(x, y, z), new Point3D(x + dx, y + dy, z + dz)).Value.Shape;

    private static double Volume(Shape s) => s.IntegrateVolume().Value;

    private static Edge LineAt(Shape s, double x, double y) =>
        s.AllEdges().Single(e => new EdgeCurveAdaptor(e).GetType() == CurveKind.Line
                                 && e.AllVertices().All(v => Math.Abs(v.Point.X - x) < 1e-6 && Math.Abs(v.Point.Y - y) < 1e-6));

    private Shape Built(Result<ShapeWithHistory<Shape>> made)
    {
        output.WriteLine(made.IsSuccess ? $"ok {Volume(made.Value.Shape):R} faces {made.Value.Shape.AllFaces().Length}" : $"fail {made.Error!.Code}: {made.Error.Message}");
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Null(Kerf.Engine.Foundation.Validity.Problem(made.Value.Shape, "It"));
        Assert.Single(made.Value.Shape.AllSolids());
        return made.Value.Shape;
    }

    [Theory]
    [InlineData(1)]
    [InlineData(2.5)]
    public void A_box_edge_is_the_chamfer_of_r_on_both_faces(double r)
    {
        // Square faces: the ball's contacts are r from the edge, the triangle r² / 2 along the 10 mm edge
        Shape box = Box(0, 0, 0, 20, 15, 10);
        Shape made = Built(box.Chamfer([LineAt(box, 20, 15)], r, Ball));
        Assert.Equal(3000 - r * r / 2 * 10, Volume(made), 1e-6);
    }

    [Fact]
    public void A_hexagonal_prisms_upright_edge_is_the_chamfer_of_r_tan_30()
    {
        // The faces make 120°, their normals 60°: the contacts r tan 30° from the edge, the triangle's area l² sin 120° / 2
        const double r = 2;
        var points = Enumerable.Range(0, 6).Select(i => new Point3D(10 * Math.Cos(i * Math.PI / 3), 10 * Math.Sin(i * Math.PI / 3), 0)).ToArray();
        var wire = new Kerf.Engine.Construction.Api.MakePolygon();
        foreach (Point3D p in points)
        {
            wire.Add(p);
        }
        wire.Close();
        Face hexagon = new Kerf.Engine.Construction.Api.MakeFace(wire.Wire(), true).Face();
        Shape prism = new Kerf.Engine.Construction.Api.ApiMakePrism(hexagon, new Vector3D(0, 0, 8)).Shape();
        Shape made = Built(prism.Chamfer([LineAt(prism, 10, 0)], r, Ball));
        double leg = r * Math.Tan(Math.PI / 6);
        Assert.Equal(Volume(prism) - leg * leg * Math.Sin(2 * Math.PI / 3) / 2 * 8, Volume(made), 1e-6);
    }

    [Fact]
    public void A_concave_edge_adds_the_triangle()
    {
        // An L: the inside corner at (10, 10) along z, square, so the contacts are r along both faces and r² / 2 is added
        const double r = 2;
        Shape l = Box(0, 0, 0, 20, 10, 5).Fuse(Box(0, 0, 0, 10, 20, 5)).Value.Shape;
        Shape made = Built(l.Chamfer([LineAt(l, 10, 10)], r, Ball));
        Assert.Equal(Volume(l) + r * r / 2 * 5, Volume(made), 1e-6);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(3)]
    public void A_cylinders_rim_is_the_cone_of_r_on_both_faces(double r)
    {
        // The top rim of a cylinder of 10 by 10: the section's triangle of legs r, its centroid r / 3 in from the rim, by Pappus
        Shape cylinder = Solid.Cylinder(10, 10).Value.Shape;
        Edge rim = cylinder.AllEdges().Single(e => new EdgeCurveAdaptor(e).GetType() == CurveKind.Circle && e.AllVertices()[0].Point.Z > 5);
        Shape made = Built(cylinder.Chamfer([rim], r, Ball));
        Assert.Equal(Volume(cylinder) - r * r / 2 * 2 * Math.PI * (10 - r / 3), Volume(made), 1e-6);
    }

    [Fact]
    public void SolidCores_chamfer_round_the_rounds_of_a_cube_is_the_ball_of_5()
    {
        // Fixture 9522: square faces all round the loop, so the ball of 5 is the chamfer of 5, the cones to the bottom's corners
        Shape cube = Box(-15, -15, 0, 30, 30, 30);
        Edge[] upright = [.. cube.AllEdges().Where(e => Math.Abs(e.AllVertices()[0].Point.Z - e.AllVertices()[1].Point.Z) > 1e-9)];
        Shape rounded = cube.Fillet(upright, 5).Value.Shape;
        Edge[] bottom = [.. rounded.AllEdges().Where(e => e.AllVertices().All(v => Math.Abs(v.Point.Z) < 1e-9))];
        Shape made = Built(rounded.Chamfer(bottom, 5, Ball));
        Assert.Equal(25094.395102393195, Volume(made), 1e-6);
    }

    // SolidCore's fixture 851: the plate with the corner a circle of 21 leaves, its wall tangent to the back face at the knife edge
    private const double X0 = 62.166666666666664;

    private static Shape Knife() =>
        Box(0, -21, 0, X0, 21, 10).Cut(Solid.Cylinder(21, 10, new Frame3D(new Point3D(X0, -21, 0), Direction3D.D.Z)).Value.Shape).Value.Shape;

    [Theory]
    [InlineData(0.5, 21.149818338909164)]
    [InlineData(2, 159.2364507429014)]
    [InlineData(5, 563.7097069656865)]
    public void SolidCores_knife_edge_chamfers_are_built_by_the_ball(double r, double removed)
    {
        Shape knife = Knife();
        Shape made = Built(knife.Chamfer([LineAt(knife, X0, 0)], r, Ball));
        Assert.Equal(removed, Volume(knife) - Volume(made), 1e-6);
    }

    [Theory]
    [InlineData(0.5, 21.149818338909164)]
    [InlineData(2, 159.2364507429014)]
    [InlineData(5, 563.7097069656865)]
    public void From_the_fillet_the_knife_edge_is_the_same(double r, double removed)
    {
        // The path for edges whose section changes, asked of one whose doesn't: held to the closed form, to the fillet's own
        // closeness to its circles
        Shape knife = Knife();
        Shape made = Built(FilletOperations.RollingBallChamfer(knife, [EdgeChamfer.Symmetric(LineAt(knife, X0, 0), r)], Ball, null, default, fromFillet: true));
        Assert.Equal(removed, Volume(knife) - Volume(made), 1e-4 * removed);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(2.5)]
    public void From_the_fillet_a_box_edge_is_the_same(double r)
    {
        Shape box = Box(0, 0, 0, 20, 15, 10);
        Shape made = Built(FilletOperations.RollingBallChamfer(box, [EdgeChamfer.Symmetric(LineAt(box, 20, 15), r)], Ball, null, default, fromFillet: true));
        Assert.Equal(3000 - r * r / 2 * 10, Volume(made), 1e-6);
        Assert.Equal(7, made.AllFaces().Length);
    }

    // A half cylinder of radius 10 (y >= 0) under a top tilted by β about y: the top's edge on the wall is half an ellipse, square at
    // its ends to the cut face y = 0, and the angle between the wall and the top changes along it: 90° - β at x = 10, 90° + β at
    // x = -10 (in the section y = 0, through the axis)
    private const double Tilt = 20 * Math.PI / 180;

    private static Shape Slanted()
    {
        Shape half = Solid.Cylinder(10, 30, new Frame3D(new Point3D(0, 0, 0), Direction3D.D.Z, Direction3D.D.X), Angle.FromDegrees(180)).Value.Shape;
        var top = new Frame3D(new Point3D(-40 * Math.Cos(Tilt), -40, 15 - 40 * Math.Sin(Tilt)), new Direction3D(-Math.Sin(Tilt), 0, Math.Cos(Tilt)), new Direction3D(Math.Cos(Tilt), 0, Math.Sin(Tilt)));
        return half.Cut(Solid.Box(100, 100, 50, top).Value.Shape).Value.Shape;
    }

    [Theory]
    [InlineData(1)]
    [InlineData(2)]
    public void A_half_ellipse_whose_angle_changes_is_built_from_the_fillet(double r)
    {
        Shape slanted = Slanted();
        Edge ellipse = slanted.AllEdges().Single(e => new EdgeCurveAdaptor(e).GetType() is not (CurveKind.Line or CurveKind.Circle)
                                                      && e.AllVertices().All(v => v.Point.Z > 5));
        Shape made = Built(slanted.Chamfer([ellipse], r, Ball));

        // At each end, in the section y = 0 through the axis, the wall and the top are lines at α = 90° ∓ β: the ball's contacts are
        // r cot(α / 2) from the edge along each, which the chord's end must join. Each such point is a vertex of the result
        foreach ((double x, double alpha, double along) in new[] { (10.0, Math.PI / 2 - Tilt, -1.0), (-10.0, Math.PI / 2 + Tilt, 1.0) })
        {
            double z = 15 + x * Math.Tan(Tilt);
            double leg = r / Math.Tan(alpha / 2);
            var onWall = new Point3D(x, 0, z - leg);
            var onTop = new Point3D(x + along * leg * Math.Cos(Tilt), 0, z + along * leg * Math.Sin(Tilt));
            foreach (Point3D p in new[] { onWall, onTop })
            {
                double nearest = made.AllVertices().Min(v => v.Point.DistanceTo(p));
                output.WriteLine($"x {x}: contact {p} nearest vertex {nearest:G3}");
                Assert.True(nearest < 1e-4, $"no vertex at the contact {p}: nearest {nearest}");
            }
        }

        // The edge is convex, so the chord runs inside the fillet's arc and takes more than the fillet. What more, roughly: each
        // section's segment between arc and chord, r²/2 (ψ − sin ψ) where ψ, the angle between the faces' normals, is
        // acos(−sin β cos φ) at the wall's angle φ, along the edge's length (10 √(1 + sin²φ tan²β) dφ). The segments' centroids sit
        // about r/2 inside an edge whose radius of curvature is 10 or more, so this is good to a few in a hundred: 15% bounds it
        Shape round = slanted.Fillet([ellipse], r).Value.Shape;
        double estimate = 0;
        const int n = 2000;
        for (int i = 0; i < n; i++)
        {
            double phi = Math.PI * (i + 0.5) / n;
            double psi = Math.Acos(-Math.Sin(Tilt) * Math.Cos(phi));
            double ds = 10 * Math.Sqrt(1 + Math.Pow(Math.Sin(phi) * Math.Tan(Tilt), 2)) * Math.PI / n;
            estimate += r * r / 2 * (psi - Math.Sin(psi)) * ds;
        }
        double more = Volume(round) - Volume(made);
        output.WriteLine($"r {r}: takes {more:G9} more than the fillet; sections' estimate {estimate:G9}");
        Assert.InRange(more, 0.85 * estimate, 1.15 * estimate);
    }

    [Fact]
    public void A_second_distance_or_an_angle_is_refused()
    {
        Shape box = Box(0, 0, 0, 20, 15, 10);
        Edge edge = LineAt(box, 20, 15);
        Assert.ThrowsAny<ArgumentException>(() => box.Chamfer([EdgeChamfer.Distances(edge, 1, 2)], Ball));
        Assert.ThrowsAny<ArgumentException>(() => box.Chamfer([EdgeChamfer.DistanceAngle(edge, 1, Angle.FromDegrees(30))], Ball));
    }

    [Fact]
    public void From_the_fillet_a_loop_with_corners_fails_saying_why()
    {
        // The box's top loop: its fillet's faces meet at the corners, which the path from the fillet doesn't build
        Shape box = Box(0, 0, 0, 20, 15, 10);
        EdgeChamfer[] loop = [.. box.AllEdges().Where(e => e.AllVertices().All(v => Math.Abs(v.Point.Z - 10) < 1e-9)).Select(e => EdgeChamfer.Symmetric(e, 2))];
        Result<ShapeWithHistory<Shape>> made = FilletOperations.RollingBallChamfer(box, loop, Ball, null, default, fromFillet: true);
        Assert.True(made.IsFailure);
        Assert.Contains("meet one another", made.Error!.Message, StringComparison.Ordinal);

        // By the closed form it's the box's loop chamfered 2, the corners as the chamfer makes them
        Assert.Equal(Volume(box.Chamfer(loop.Select(s => s.Edge), 2).Value.Shape), Volume(Built(box.Chamfer(loop.Select(s => s.Edge), 2, Ball))), 1e-9);
    }
}
