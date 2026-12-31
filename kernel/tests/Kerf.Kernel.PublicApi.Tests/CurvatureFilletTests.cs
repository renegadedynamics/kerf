// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Meshing;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// Curvature-continuous fillets (lane FSH, decisions 195401 to 195406). The volumes are closed forms of the section's own definition, integrated apart from Kerf
/// (Gauss-Legendre and tanh-sinh, the weight to 40 digits), and agree with SolidCore's recorded ones for the same shapes.
/// </summary>
public class CurvatureFilletTests
{
    private static readonly FilletOptions Curved = new() { Section = FilletSection.Curvature };

    // The section's area between square flat sides, per r², and its first moment about a side, per r³
    private const double Area = 1 - Math.PI / 4, Moment = 0.04745596706549772;

    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) => Primitives.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Shape Cylinder(double r, double h, Point3D at, Direction3D axis, Direction3D x) => Primitives.Cylinder(r, h, new Frame3D(at, axis, x)).Value.Shape;

    private static Shape Upright(double r, double h, double x, double y, double z) => Cylinder(r, h, new Point3D(x, y, z), Direction3D.UnitZ, Direction3D.UnitX);

    private static Shape Fused(Shape a, Shape b) => BooleanOperations.Fuse(a, b).Value.Shape;

    private static Shape Cut(Shape a, Shape b) => BooleanOperations.Cut(a, b).Value.Shape;

    private static Shape Prism(double height, params (double X, double Y)[] corners) =>
        Face.FromWire(Wire.Polygon([.. corners.Select(c => new Point3D(c.X, c.Y, 0))], closed: true).Value).Value.Extrude(new Vector3D(0, 0, height)).Value.Shape;

    private static Edge EdgeAt(Shape shape, Point3D at) =>
        Assert.Single(shape.AllEdges().Where(e => !e.IsDegenerate).DistinctBy(e => e, ShapeSame.Instance), e => MeasureOperations.Distance(e, ShapeFactory.VertexAt(at)).Value.Value < 1e-6);

    private sealed class ShapeSame : IEqualityComparer<Edge>
    {
        public static readonly ShapeSame Instance = new();

        public bool Equals(Edge x, Edge y) => x.IsSame(y);

        public int GetHashCode(Edge obj) => obj.Oriented(Orientation.Forward).GetHashCode();
    }

    private static readonly double Half = Math.Sqrt(0.5);

    private static (Shape Shape, Point3D At, double Radius, double Volume) Case(string name) => name switch
    {
        "box edge" => (Box(0, 0, 0, 40, 30, 20), new Point3D(20, 30, 20), 3, 23922.743338823),
        "cube edge" => (Box(0, 0, 0, 20, 20, 20), new Point3D(20, 0, 10), 6, 7845.486677646),
        "inside corner" => (Prism2(), new Point3D(5, 10, 5), 3, 7538.628330588),
        "hole rim" => (Cut(Box(0, 0, 0, 40, 40, 10), Upright(5, 20, 20, 20, -5)), new Point3D(20 + 5 * Half, 20 + 5 * Half, 10), 1, 15207.561746435),
        "boss root" => (Fused(Box(0, 0, 0, 60, 40, 10), Upright(8, 20, 30, 20, 0)), new Point3D(30 + 8 * Half, 20 + 8 * Half, 10), 2, 26056.152954784),
        "angled ends" => (Prism(20, (0, 0), (40, 0), (30, 20), (10, 20)), new Point3D(20, 0, 20), 5, 11791.330159265),
        "into a cylinder" => (Fused(Box(0, -5, 0, 40, 5, 15), Upright(10, 30, 0, 0, 0)), new Point3D(25, 5, 15), 2, 13963.157561861),
        "pipe on a plate" => (Fused(Box(0, 0, 0, 60, 40, 10), Cylinder(10, 60, new Point3D(0, 20, 16), Direction3D.UnitX, Direction3D.UnitY)), new Point3D(30, 28, 10), 2, 40307.8856312),
        "to a touching cylinder" => (Fused(Box(0, 0, 0, 40, 16, 10), Upright(8, 20, 40, 8, 0)), new Point3D(20, 0, 10), 2, 9383.627243733),
        _ => throw new ArgumentOutOfRangeException(nameof(name)),
    };

    private static Shape Prism2()
    {
        Shape l = Prism(20, (0, 0), (40, 0), (40, 5), (5, 5), (5, 40), (0, 40)); // in x and y, 20 up: laid so that up is z
        return l.Moved(Placement.FromFrame(new Frame3D(new Point3D(0, 20, 0), -Direction3D.UnitY, Direction3D.UnitX)));
    }

    public static TheoryData<string> Cases =>
        ["box edge", "cube edge", "inside corner", "hole rim", "boss root", "angled ends", "into a cylinder", "pipe on a plate", "to a touching cylinder"];

    private static Shape Built(Shape shape, double expected, Result<ShapeWithHistory<Shape>> result, int rounds = 1)
    {
        Assert.True(result.IsSuccess, "isn't built, or not at all: " + string.Join("; ", result.Diagnostics.Select(static d => d.Message)));
        Shape made = result.Value.Shape;
        Assert.True(made.Validate().IsValid);
        Assert.Equal(expected, made.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }).Value, 1e-9 * expected);
        Diagnostic[] said = [.. result.Diagnostics.Where(static d => d.Code == FilletDiagnostics.RoundMeasured)];
        Assert.Equal(rounds, said.Length);
        foreach (Diagnostic one in said)
        {
            Assert.True(one.TryGetValue("deviation", out double off) && off < 1e-7);
            Assert.True(one.TryGetValue("curvature-deviation", out double bend) && bend < 1e-7);
            Assert.InRange(Joined(made, (Face)Assert.Single(one.Shapes)), 0, 1e-7);
        }
        return made;
    }

    // The largest difference in normal curvature across the edges where the round meets a face smoothly, both faces' own; there are two such edges
    private static double Joined(Shape solid, Face round)
    {
        static (double Bend, Vector3D Normal) Bending(Face face, Edge edge, double t, Vector3D along)
        {
            FaceSurface surface = face.ToSurface().Value;
            Point2D uv = edge.CurveOnFace(face).Value!.Value.Curve.Evaluate(t);
            SurfaceDerivatives d = surface.Derivatives(uv.X, uv.Y, 2);
            Vector3D n = surface.Normal(uv.X, uv.Y).ToVector(), across = n.Cross(along);
            Vector3D du = d.DerivativeU, dv = d.DerivativeV;
            double e = du.Dot(du), f = du.Dot(dv), g = dv.Dot(dv), det = e * g - f * f, p = across.Dot(du), q = across.Dot(dv);
            double a = (p * g - q * f) / det, b = (q * e - p * f) / det;
            return ((d.DerivativeUU * (a * a) + d.DerivativeUV * (2 * a * b) + d.DerivativeVV * (b * b)).Dot(n) / across.Dot(across), n);
        }
        double worst = 0;
        int smooth = 0;
        foreach (Edge edge in ((Shape)round).AllEdges())
        {
            Face[] others = [.. solid.AllFaces().Where(f => !f.IsSame(round) && ((Shape)f).AllEdges().Any(e => e.IsSame(edge)))];
            if (others is not [var other])
            {
                continue;
            }
            EdgeCurve curve = edge.ToCurve();
            double largest = 0;
            bool tangent = true;
            for (int k = 1; k < 8; k++)
            {
                double t = curve.Range.Minimum + (curve.Range.Maximum - curve.Range.Minimum) * k / 8;
                Vector3D along = curve.Derivative(t, 1).Normalized();
                (double here, Vector3D n) = Bending(round, edge, t, along);
                (double there, Vector3D m) = Bending(other, edge, t, along);
                tangent &= n.Cross(m).Magnitude < 1e-7;
                largest = Math.Max(largest, Math.Abs(here - there));
            }
            if (tangent)
            {
                smooth++;
                worst = Math.Max(worst, largest);
            }
        }
        Assert.Equal(2, smooth);
        return worst;
    }

    private static Diagnostic Refused(Result<ShapeWithHistory<Shape>> result, string says)
    {
        Assert.True(result.IsFailure, "it built");
        Assert.Equal(FilletDiagnostics.SectionNotBuilt, result.Error!.Code);
        Assert.Contains(says, result.Error.Message, StringComparison.Ordinal);
        Assert.Contains("circular", result.Error.Message, StringComparison.Ordinal);
        return result.Error;
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void The_volume_is_the_closed_form_and_the_curvature_the_faces_own(string name)
    {
        (Shape shape, Point3D at, double radius, double volume) = Case(name);
        Edge edge = EdgeAt(shape, at);
        Shape made = Built(shape, volume, shape.Fillet([edge], radius, Curved));
        Assert.Equal(shape.Fillet([edge], radius).Value.Shape.AllFaces().Length, made.AllFaces().Length);
        Built(shape, volume, shape.Fillet([edge.Reversed()], radius, Curved));
        Built(shape, volume, shape.Fillet([new EdgeFillet(edge, radius)], Curved));
    }

    [Theory]
    [InlineData("box edge", 1e3)]
    [InlineData("boss root", 1e5)]
    [InlineData("into a cylinder", 1e6)]
    [InlineData("to a touching cylinder", 1e3)]
    [InlineData("to a touching cylinder", 1e6)]
    public void Far_away_and_turned_it_is_the_same(string name, double far)
    {
        (Shape shape, Point3D at, double radius, double volume) = Case(name);
        int which = shape.AllEdges().ToList().FindIndex(e => e.IsSame(EdgeAt(shape, at)));
        Shape there = shape.Moved(Placement.Translation(0.61 * far, -0.7 * far, 0.38 * far) * Placement.Rotation(Angle.FromDegrees(23), Angle.FromDegrees(41), Angle.FromDegrees(67)));
        Result<ShapeWithHistory<Shape>> result = there.Fillet([there.AllEdges()[which]], radius, Curved);
        Built(there, volume, result);
        // The deviation stated allows for the digits of where the part lies, not only for its size
        Assert.True(Assert.Single(result.Diagnostics, static d => d.Code == FilletDiagnostics.RoundMeasured).TryGetValue("deviation", out double off));
        Assert.True(off > Figure.RoundingAllowance(0, 0.6 * far), $"{off}");
    }

    [Fact]
    public void Several_edges_that_do_not_meet_in_either_order()
    {
        Shape box = Box(0, 0, 0, 40, 30, 20);
        Edge[] uprights = [EdgeAt(box, new Point3D(0, 0, 10)), EdgeAt(box, new Point3D(40, 0, 10)), EdgeAt(box, new Point3D(40, 30, 10)), EdgeAt(box, new Point3D(0, 30, 10))];
        Built(box, 24000 - 4 * 20 * 25 * Area, box.Fillet(uprights, 5, Curved), rounds: 4);
        Built(box, 24000 - 4 * 20 * 25 * Area, box.Fillet(uprights.Reverse(), 5, Curved), rounds: 4);
        Built(box, 24000 - 20 * (25 + 49) * Area, box.Fillet([new EdgeFillet(uprights[0], 5), new EdgeFillet(uprights[2], 7)], Curved), rounds: 2);
        Shape plate = Case("hole rim").Shape;
        Edge[] rims = [EdgeAt(plate, new Point3D(20 + 5 * Half, 20 + 5 * Half, 0)), EdgeAt(plate, new Point3D(20 + 5 * Half, 20 + 5 * Half, 10))];
        Built(plate, 16000 - 250 * Math.PI - 4 * Math.PI * (5 * Area + Moment), plate.Fillet(rims, 1, Curved), rounds: 2);
    }

    /// <summary>What may lie in the round's way was told by boxes along the world's axes once, so an inside edge built or not by how the part was turned.</summary>
    [Theory]
    [InlineData("inside corner")]
    [InlineData("pipe on a plate")]
    public void Turning_the_part_changes_nothing(string name)
    {
        (Shape shape, Point3D at, double radius, double volume) = Case(name);
        int which = shape.AllEdges().ToList().FindIndex(e => e.IsSame(EdgeAt(shape, at)));
        foreach ((double a, double b, double c) in new[] { (30.0, 0.0, 0.0), (0, 30, 0), (0, 0, 30), (0, 45, 0), (0, 0, 45), (293, 0, 0) })
        {
            Shape turned = shape.Moved(Placement.Rotation(Angle.FromDegrees(a), Angle.FromDegrees(b), Angle.FromDegrees(c)));
            Built(turned, volume, turned.Fillet([turned.AllEdges()[which]], radius, Curved));
        }
    }

    /// <summary>Both ends on one face: the flat of a half cylinder, and the side of a bar with a slot across it (its volumes by quadrature apart from Kerf).</summary>
    [Fact]
    public void A_round_that_ends_twice_on_one_face()
    {
        Shape half = Cut(Upright(10, 5, 0, 0, 0), Box(-20, -20, -1, 20, 0, 6));
        Built(half, Math.PI * (250 - (10 * Area - Moment)), half.Fillet([EdgeAt(half, new Point3D(0, 10, 5))], 1, Curved));
        Shape slotted = Cut(Upright(15, 20, 0, 0, 0), Box(-30, -3, 10, 30, 3, 30));
        Built(slotted, 12342.952614560, slotted.Fillet([EdgeAt(slotted, new Point3D(0, 3, 20))], 1, Curved));
        Built(slotted, 12355.566129004, slotted.Fillet([EdgeAt(slotted, new Point3D(0, 3, 10))], 1, Curved));
    }

    [Fact]
    public void An_edge_given_twice_is_one_unless_its_radii_differ()
    {
        (Shape shape, Point3D at, double radius, double volume) = Case("box edge");
        Edge edge = EdgeAt(shape, at);
        Built(shape, volume, shape.Fillet([edge, edge.Reversed()], radius, Curved));
        Refused(shape.Fillet([new EdgeFillet(edge, radius), new EdgeFillet(edge, 2)], Curved), "is given two radii");
    }

    /// <summary>Every edge not asked for is still there and sharp, with one edge asked and with several near one another (a rib's foot, an upright at its end, a near hole's rim).</summary>
    [Fact]
    public void No_edge_is_rounded_that_was_not_asked()
    {
        Shape part = Cut(Fused(Box(0, 0, 0, 60, 40, 10), Box(10, 17, 10, 50, 22, 30)), Upright(3, 20, 30, 28.5, -5));
        double volume = 24000 + 4000 - 90 * Math.PI, r = 1.5;
        (Edge Edge, double Change)[] all =
        [
            (EdgeAt(part, new Point3D(30, 22, 10)), 40 * r * r * Area),
            (EdgeAt(part, new Point3D(10, 17, 20)), -20 * r * r * Area),
            (EdgeAt(part, new Point3D(30 + 3 * Half, 28.5 + 3 * Half, 10)), -2 * Math.PI * (3 * Area * r * r + Moment * r * r * r)),
            (EdgeAt(part, new Point3D(30, 17, 30)), -40 * r * r * Area),
        ];
        foreach (int[] which in new int[][] { [0], [1], [2], [3], [0, 1], [0, 2], [2, 0], [0, 3], [0, 1, 2], [2, 1, 0] })
        {
            Edge[] asked = [.. which.Select(i => all[i].Edge)];
            Shape made = Built(part, volume + which.Sum(i => all[i].Change), part.Fillet(asked, r, Curved), rounds: which.Length);
            Edge[] sharp = [.. made.AllEdges().Where(e => !e.IsDegenerate && Sharp(made, e))];
            Edge[] before = [.. part.AllEdges().Where(e => !asked.Any(a => a.IsSame(e)) && Sharp(part, e))];
            Assert.True(before.Length > 20);
            foreach (Edge edge in before)
            {
                EdgeCurve curve = edge.ToCurve();
                for (int k = 0; k <= 8; k++)
                {
                    Shape at = ShapeFactory.VertexAt(curve.Evaluate(curve.Range.Minimum + (curve.Range.Maximum - curve.Range.Minimum) * k / 8));
                    if (asked.All(a => MeasureOperations.Distance(a, at).Value.Value > 1.0001 * r))
                    {
                        Assert.Contains(sharp, e => MeasureOperations.Distance(e, at).Value.Value < 1e-6);
                    }
                }
            }
        }

        static bool Sharp(Shape solid, Edge edge)
        {
            Face[] faces = [.. solid.AllFaces().Where(f => ((Shape)f).AllEdges().Any(e => e.IsSame(edge)))];
            if (faces.Length != 2)
            {
                return false;
            }
            EdgeCurve curve = edge.ToCurve();
            return Enumerable.Range(1, 7).All(k =>
            {
                Vector3D[] n = [.. faces.Select(f =>
                {
                    Point2D uv = edge.CurveOnFace(f).Value!.Value.Curve.Evaluate(curve.Range.Minimum + (curve.Range.Maximum - curve.Range.Minimum) * k / 8);
                    return f.ToSurface().Value.Normal(uv.X, uv.Y).ToVector();
                })];
                return n[0].Cross(n[1]).Magnitude > 1e-3;
            });
        }
    }

    [Theory]
    [InlineData(0.5)]
    [InlineData(0.999)]
    [InlineData(1 - 1e-6)]
    public void Up_to_the_largest_size(double share)
    {
        Shape box = Box(0, 0, 0, 40, 30, 20), plate = Case("hole rim").Shape, boss = Case("boss root").Shape;
        double r = 20 * share, h = 10 * share, b = 8 * share;
        Built(box, 24000 - 40 * r * r * Area, box.Fillet([EdgeAt(box, new Point3D(20, 30, 20))], r, Curved));
        Built(plate, 16000 - 250 * Math.PI - 2 * Math.PI * (5 * Area * h * h + Moment * h * h * h), plate.Fillet([EdgeAt(plate, new Point3D(20 + 5 * Half, 20 + 5 * Half, 10))], h, Curved));
        Built(boss, 24000 + 640 * Math.PI - 2 * Math.PI * (8 * Area * b * b - Moment * b * b * b), boss.Fillet([EdgeAt(boss, new Point3D(30 + 8 * Half, 20 + 8 * Half, 20))], b, Curved));
    }

    [Fact]
    public void At_the_largest_size_and_past_it_is_refused()
    {
        Shape box = Box(0, 0, 0, 40, 30, 20), plate = Case("hole rim").Shape;
        Edge edge = EdgeAt(box, new Point3D(20, 30, 20)), rim = EdgeAt(plate, new Point3D(20 + 5 * Half, 20 + 5 * Half, 10));
        Refused(box.Fillet([edge], 20, Curved), "uses up a face");
        Refused(plate.Fillet([rim], 10, Curved), "uses up a face");
        Refused(box.Fillet([edge], 20.001, Curved), "comes with a warning");
        Assert.Equal(FilletDiagnostics.TooLarge, plate.Fillet([rim], 10.001, Curved).Error!.Code);
    }

    /// <summary>An everyday part for each limit the guide lists, each with a circular round that is built, but for this section refused with its reason.</summary>
    [Theory]
    [InlineData("a dome on a plate", "neither flat nor a cylinder")]
    [InlineData("half a ring on a plate", "neither flat nor a cylinder")]
    [InlineData("the upright of a curved front", "neither flat nor a cylinder")]
    [InlineData("a side ending on a curved front", "the round ends on a face that isn't flat or a cylinder")]
    [InlineData("a rib into a tapered post", "the round ends on a face that isn't flat or a cylinder")]
    [InlineData("a rib into a ball", "the round ends on a face that isn't flat or a cylinder")]
    [InlineData("a rib into a ring", "the round ends on a face that isn't flat or a cylinder")]
    [InlineData("the rim of a boss with a flat", "an arc's round that ends on a face not through the arc's axis")]
    [InlineData("the foot of a boss with a flat", "an arc's round that ends on a face not through the arc's axis")]
    [InlineData("a bar cut off at a slant", "neither straight nor an arc of a circle")]
    [InlineData("the top of a curved front", "neither straight nor an arc of a circle")]
    [InlineData("a hole through the line of the round's end", "something beside the edge cuts into the line where the round meets a face")]
    [InlineData("a rib's foot past a boss", "comes with a warning")]
    [InlineData("two faces of a surface", "isn't between it and one other face")]
    [InlineData("a wedge of 3.9 degrees", "meet too nearly flat, or too sharply")]
    public void Each_limit_is_refused_aloud(string part, string says)
    {
        (Shape shape, Point3D near, double radius) = Limit(part);
        Edge edge = shape.AllEdges().Where(static e => !e.IsDegenerate).MinBy(e => Off(e, near));
        Assert.InRange(Off(edge, near), 0, 0.5);
        Assert.True(shape.Fillet([edge], radius).IsSuccess);
        Refused(shape.Fillet([edge], radius, Curved), says);

        static double Off(Edge edge, Point3D from)
        {
            EdgeCurve curve = edge.ToCurve();
            return Enumerable.Range(0, 41).Min(k => curve.Evaluate(curve.Range.Minimum + (curve.Range.Maximum - curve.Range.Minimum) * k / 40).DistanceTo(from));
        }
    }

    private static (Shape Shape, Point3D Near, double Radius) Limit(string part)
    {
        Shape plate = Box(-20, -20, -5, 20, 20, 0), flatted = Cut(Upright(10, 20, 0, 0, 0), Box(6, -20, -1, 20, 20, 30));
        var level = new Frame3D(Point3D.Origin, Direction3D.UnitZ, Direction3D.UnitX);
        Shape Rib(Shape post) => Fused(post, Box(0, -3, 0, 30, 3, 6));
        return part switch
        {
            "a dome on a plate" => (Fused(plate, Primitives.Sphere(8, level).Value.Shape), new Point3D(8 * Half, 8 * Half, 0), 1),
            "half a ring on a plate" => (Fused(plate, Primitives.Torus(10, 3, level).Value.Shape), new Point3D(13 * Half, 13 * Half, 0), 1),
            "the upright of a curved front" => (CurvedFront(), new Point3D(0, 0, 10), 1),
            "a side ending on a curved front" => (CurvedFront(), new Point3D(0, 15, 20), 2),
            "the top of a curved front" => (CurvedFront(), new Point3D(20, 1, 20), 1),
            "a rib into a tapered post" => (Rib(Turned((0, 0), (12, 0), (6, 20), (0, 20))), new Point3D(20, 3, 6), 1),
            "a rib into a ball" => (Rib(Primitives.Sphere(12, level).Value.Shape), new Point3D(20, 3, 6), 1),
            "a rib into a ring" => (Fused(Primitives.Torus(10, 5, new Frame3D(new Point3D(0, 0, 3), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape, Box(12, -3, 1, 30, 3, 4)), new Point3D(22, 3, 4), 1),
            "the rim of a boss with a flat" => (flatted, new Point3D(-10, 0, 20), 1),
            "the foot of a boss with a flat" => (Fused(plate, flatted), new Point3D(-10, 0, 0), 1),
            "a bar cut off at a slant" => (Cut(Upright(10, 40, 0, 0, 0), Box(-20, -20, 0, 20, 20, 30).Moved(Placement.FromFrame(new Frame3D(new Point3D(0, 0, 25), new Direction3D(1, 0, 1), Direction3D.UnitY)))), new Point3D(0, 10, 25), 1),
            "a hole through the line of the round's end" => (Cut(Box(0, 0, 0, 40, 30, 20), Upright(2, 30, 20, 4, -5)), new Point3D(5, 0, 20), 3),
            "a rib's foot past a boss" => (Fused(Fused(Box(0, 0, 0, 60, 40, 10), Box(0, 15, 10, 60, 20, 25)), Upright(2, 15, 30, 19, 10)), new Point3D(10, 20, 10), 1),
            "two faces of a surface" => (HealingOperations.Sew(Box(0, 0, 0, 40, 30, 20).AllFaces().Select(static f => (Shape)f).Where(static f => f.CheckedBounds().Box.Center is var c && (c.Z > 19 || c.Y < 1))).Value.Shape, new Point3D(20, 0, 20), 2),
            "a wedge of 3.9 degrees" => (Prism(20, (0, 0), (40, 0), (40 * Math.Cos(3.9 * Math.PI / 180), 40 * Math.Sin(3.9 * Math.PI / 180))), new Point3D(0, 0, 10), 0.2),
            _ => throw new ArgumentOutOfRangeException(nameof(part)),
        };
    }

    // A block 40 by 30 by 20 whose front is a spline's
    private static Shape CurvedFront() => Face.FromWire(Wire.FromEdges([
        Edge.FromCurve(new BSplineCurve3D([new Point3D(0, 0, 0), new Point3D(10, -6, 0), new Point3D(25, 8, 0), new Point3D(40, 0, 0)], [0, 1], [4, 4], 3)).Value,
        Edge.Line(new Point3D(40, 0, 0), new Point3D(40, 30, 0)).Value, Edge.Line(new Point3D(40, 30, 0), new Point3D(0, 30, 0)).Value, Edge.Line(new Point3D(0, 30, 0), new Point3D(0, 0, 0)).Value]).Value)
        .Value.Extrude(new Vector3D(0, 0, 20)).Value.Shape;

    /// <summary>The whole top outline of a box with rounded uprights is one smooth loop: the refusal speaks of no corner, and writes no minus nought.</summary>
    [Fact]
    public void Edges_that_join_smoothly_are_not_called_a_corner()
    {
        Shape box = Box(0, 0, 0, 40, 30, 20);
        Edge[] uprights = [.. new[] { (0, 0), (40, 0), (40, 30), (0, 30) }.Select(c => EdgeAt(box, new Point3D(c.Item1, c.Item2, 10)))];
        Shape part = box.Fillet(uprights, 5).Value.Shape;
        Edge[] top = [.. part.AllEdges().Where(static e => e.AllVertices().All(static v => Math.Abs(v.Point.Z - 20) < 1e-9))];
        Assert.Equal(8, top.Length);
        string said = Refused(part.Fillet(top, 2, Curved), "edges that join smoothly, or turn by less than about 5.7 degrees, aren't made with FilletSection.Curvature yet").Message;
        Assert.DoesNotContain("corner", said, StringComparison.Ordinal);
        Assert.DoesNotContain("E-", said, StringComparison.Ordinal);
        Assert.DoesNotContain("-0,", said, StringComparison.Ordinal);
    }

    /// <summary>An edge that meets a curvature round at a sharp corner: the circular round of the same size is refused as well, so it isn't offered.</summary>
    [Theory]
    [InlineData(40, 16, 20, false)]
    [InlineData(40, 0, 9, false)]
    [InlineData(40, 16, 20, true)]
    public void The_next_edge_at_the_corner_of_a_curvature_round(double x, double y, double z, bool read)
    {
        Shape box = Box(0, 0, 0, 40, 30, 20);
        Shape one = box.Fillet([EdgeAt(box, new Point3D(20, 0, 20))], 2, Curved).Value.Shape;
        if (read)
        {
            one = Edited(one, static _ => { });
        }
        Edge next = one.AllEdges().MinBy(e => ((Shape)e).CheckedBounds().Box.Center.DistanceTo(new Point3D(x, y, z)));
        string said = Refused(one.Fillet([next], 2, Curved), "meets a curvature-continuous round made before, at a sharp corner, where this section can't meet it, nor can the circular one at that round's size or near it; a clearly smaller circular one may build").Message;
        Assert.Contains("round all the edges at that corner with the circular section, starting from the part without that round", said, StringComparison.Ordinal);
        Assert.True(one.Fillet([next], 2).IsFailure);
        // What it says to do does work
        Shape whole = box.Fillet([EdgeAt(box, new Point3D(20, 0, 20)), EdgeAt(box, new Point3D(40, 15, 20)), EdgeAt(box, new Point3D(40, 0, 10))], 2).Value.Shape;
        Assert.True(whole.Validate().IsValid);
    }

    /// <summary>After a round of this section on an upright, the top edge that meets it: a clearly smaller circular round does build, as the refusal says it may; one of the same size doesn't.</summary>
    [Fact]
    public void A_smaller_circular_round_may_follow_a_curvature_round()
    {
        Shape box = Box(0, 0, 0, 40, 30, 20);
        Shape one = box.Fillet([EdgeAt(box, new Point3D(0, 0, 10))], 5, Curved).Value.Shape;
        Edge next = EdgeAt(one, new Point3D(22.5, 0, 20));
        foreach (double size in (double[])[0.2, 1, 3])
        {
            Refused(one.Fillet([next], size, Curved), "a clearly smaller circular one may build");
            Shape rounded = one.Fillet([next], size).Value.Shape;
            Assert.True(rounded.Validate().IsValid);
            Assert.True(Volume(rounded) < Volume(one));
        }
        Assert.True(one.Fillet([next], 5).IsFailure);
    }

    [Fact]
    public void What_is_not_built_yet_says_so()
    {
        Shape box = Box(0, 0, 0, 40, 30, 20);
        Edge front = EdgeAt(box, new Point3D(20, 0, 20)), side = EdgeAt(box, new Point3D(40, 15, 20)), up = EdgeAt(box, new Point3D(40, 0, 10));
        Assert.Equal(3, Refused(box.Fillet([front, side, up], 3, Curved), "edges that meet at a corner aren't made with FilletSection.Curvature yet, and two of those asked meet at (40, 0, 20); round them with the circular section, or choose edges that don't meet").Shapes.Length);
        Refused(box.Fillet([front, side], 3, Curved), "edges that meet at a corner");
        Refused(box.Fillet([new EdgeFillet(front, 2, 4)], Curved), "a radius that varies");
        Shape cone = Primitives.Cone(10, 5, 10).Value.Shape;
        Refused(cone.Fillet([cone.AllEdges().First(e => e.ToCurve().TryGetCircle(out Circle3D c) && Math.Abs(c.Origin.Z - 10) < 1e-9)], 1, Curved), "neither flat nor a cylinder");

        // A bar cut by a flat, the ball inside it, and two bars side by side
        Shape bar = Cut(Upright(8, 25, 0, 0, 0), Box(-20, -20, -1, 20, 0, 26)), bars = Fused(Upright(8, 25, 0, 0, 0), Upright(6, 25, 10, 0, 0));
        Refused(bar.Fillet([EdgeAt(bar, new Point3D(8, 0, 12))], 1, Curved), "pass through a face beside the edge close to its contact");
        double x = (100 + 64 - 36) / 20.0;
        Refused(bars.Fillet([EdgeAt(bars, new Point3D(x, Math.Sqrt(64 - x * x), 12))], 1, Curved), "between two cylinders, where the circular round this one is made from is a fitted surface");

        // SolidCore's front then side: the edge runs on along the first round
        Shape rounded = box.Fillet([front], 3).Value.Shape;
        Refused(rounded.Fillet([EdgeAt(rounded, new Point3D(40, 15, 20))], 3, Curved), "edges that join smoothly, or turn by less than about 5.7 degrees, aren't made with FilletSection.Curvature yet");
        Assert.ThrowsAny<ArgumentOutOfRangeException>(() => new FilletOptions { Section = (FilletSection)2 });
    }

    /// <summary>The section passes inside the arc in its middle and outside it near the contacts: a hole in either place would be cut into, or filled, without a word.</summary>
    [Theory]
    [InlineData(1.8738, 0.05, true)] // under the middle, clear of the section by 0.0375
    [InlineData(1.8385, 0.05, false)] // cut into by the section alone
    [InlineData(1.8031, 0.05, false)] // wholly between the two
    public void A_hole_between_the_two_sections_is_refused(double depth, double radius, bool builds)
    {
        Shape box = Box(0, 0, 0, 40, 30, 20);
        foreach (Shape tool in new[]
        {
            Cylinder(radius, 60, new Point3D(-5, depth, 20 - depth), Direction3D.UnitX, Direction3D.UnitY),
            Cylinder(radius, 5, new Point3D(15, depth, 20 - depth), Direction3D.UnitX, Direction3D.UnitY),
            Primitives.Sphere(radius, new Frame3D(new Point3D(20, depth, 20 - depth), Direction3D.UnitX, Direction3D.UnitY)).Value.Shape,
        })
        {
            Shape part = Cut(box, tool);
            Edge edge = EdgeAt(part, new Point3D(39, 0, 20));
            Result<ShapeWithHistory<Shape>> circular = part.Fillet([edge], 6), made = part.Fillet([edge], 6, Curved);
            Assert.DoesNotContain(circular.Diagnostics, static d => d.Severity == Severity.Warning);
            if (builds)
            {
                Built(part, part.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }).Value - 40 * 36 * Area, made);
            }
            else
            {
                Refused(made, "in or near the space between");
            }
        }
    }

    [Theory]
    [InlineData(5, 0.05)]
    [InlineData(4, 0.3)]
    public void A_hole_the_circular_round_takes_off_and_this_one_would_not_is_refused(double y, double depth)
    {
        Shape part = Cut(Box(0, 0, 0, 40, 30, 20), Cylinder(0.02, 60, new Point3D(-5, y, 20 - depth), Direction3D.UnitX, Direction3D.UnitY));
        Edge edge = EdgeAt(part, new Point3D(39, 0, 20));
        Assert.Equal(24000 - 40 * 36 * Area, part.Fillet([edge], 6).Value.Shape.IntegrateVolume().Value, 1e-4);
        Refused(part.Fillet([edge], 6, Curved), "in or near the space between");
    }

    [Fact]
    public void A_post_the_circular_round_swallows_and_this_one_would_not_is_refused()
    {
        Shape part = Fused(Prism2(), Box(5 + 4.98, 8, 4, 5 + 5.02, 12, 5.05));
        Edge edge = EdgeAt(part, new Point3D(5, 1, 5));
        Assert.True(part.Fillet([edge], 6).IsSuccess);
        Refused(part.Fillet([edge], 6, Curved), "in or near the space between");
    }

    // An inside corner along y at x = 5, z = 5, 30 long, ending on a wall at y = 30
    private static Shape Walled() => Fused(Fused(Box(0, 0, 0, 40, 30, 5), Box(0, 0, 0, 5, 30, 40)), Box(0, 30, 0, 40, 36, 40)).Simplify().Value.Shape;

    private static double Volume(Shape shape) => shape.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }).Value;

    /// <summary>
    /// A hole or a pin on the wall the round ends on: built wherever it is clear of the space between the two sections, refused where it is in it, and the same
    /// however the part is turned (the attacker's second round). Places are measured from the corner; on its diagonal the arc is at 1.757 and the section at 1.812.
    /// </summary>
    [Theory]
    [InlineData(5, 5, 1, true)]
    [InlineData(2.2, 2.2, 0.2, true)]
    [InlineData(6, 1.2, 1, true)]
    [InlineData(1.785, 1.785, 0.02, false)]
    [InlineData(1.8124, 1.8124, 0.02, false)]
    public void What_stands_on_the_end_face_counts_where_it_is_not_where_its_box_is(double x, double z, double radius, bool builds)
    {
        foreach (bool pin in new[] { false, true })
        {
            Shape tool = Cylinder(radius, pin ? 6 : 20, new Point3D(5 + x, pin ? 26 : 25, 5 + z), Direction3D.UnitY, Direction3D.UnitX);
            Shape part = pin ? Fused(Walled(), tool) : Cut(Walled(), tool);
            double volume = Volume(part) + 30 * 36 * Area;
            int which = part.AllEdges().ToList().FindIndex(e => e.IsSame(EdgeAt(part, new Point3D(5, 10, 5))));
            foreach ((double a, double b, double c) in new[] { (0.0, 0.0, 0.0), (30, 0, 0), (0, 45, 0), (30, 30, 30) })
            {
                Shape turned = part.Moved(Placement.Rotation(Angle.FromDegrees(a), Angle.FromDegrees(b), Angle.FromDegrees(c)));
                Result<ShapeWithHistory<Shape>> made = turned.Fillet([turned.AllEdges()[which]], 6, Curved);
                if (builds)
                {
                    Built(turned, volume, made);
                }
                else
                {
                    Refused(made, "in or near the space between");
                }
            }
        }
    }

    /// <summary>Flat walls count as curved ones do: a pocket that stops in the space between the sections, a void inside it, a slot from end to end, each 0.02 square.</summary>
    [Theory]
    [InlineData(1.785, false)] // between the two
    [InlineData(1.85, true)] // on the ball's side of both
    public void A_flat_walled_pocket_void_or_slot_counts_too(double depth, bool builds)
    {
        Shape box = Box(0, 0, 0, 40, 30, 20);
        const double h = 0.01;
        foreach ((double from, double to) in new[] { (-1.0, 3.0), (15, 18), (-9, 60), (-100, 1000) })
        {
            Judge(Cut(box, Box(from, depth - h, 20 - depth - h, to, depth + h, 20 - depth + h)), new Point3D(39, 0, 20), -40);
        }
        foreach ((double from, double to) in new[] { (28.0, 33.0), (28, 60) })
        {
            Judge(Cut(Walled(), Box(5 + depth - h, from, 5 + depth - h, 5 + depth + h, to, 5 + depth + h)), new Point3D(5, 10, 5), 30);
        }

        void Judge(Shape part, Point3D at, double length)
        {
            Result<ShapeWithHistory<Shape>> made = part.Fillet([EdgeAt(part, at)], 6, Curved);
            if (builds)
            {
                Built(part, Volume(part) + length * 36 * Area, made);
            }
            else
            {
                Refused(made, "in or near the space between");
            }
        }
    }

    /// <summary>Material the round neither takes nor fills: a slot just under the floor and behind the wall of an inside corner, and past an outside round's contact.</summary>
    [Fact]
    public void A_slot_just_outside_what_the_round_takes_or_fills_is_no_hindrance()
    {
        const double h = 0.01, skin = 0.002;
        Shape corner = Prism2(), box = Box(0, 0, 0, 40, 30, 20);
        foreach (double at in new[] { 1.8, 4.3, 5.99 })
        {
            Shape under = Cut(corner, Box(5 + at - h, -9, 5 - skin - 2 * h, 5 + at + h, 90, 5 - skin)), behind = Cut(corner, Box(5 - skin - 2 * h, -9, 5 + at - h, 5 - skin, 90, 5 + at + h));
            Built(under, Volume(under) + 20 * 36 * Area, under.Fillet([EdgeAt(under, new Point3D(5, 10, 5))], 6, Curved));
            Built(behind, Volume(behind) + 20 * 36 * Area, behind.Fillet([EdgeAt(behind, new Point3D(5, 10, 5))], 6, Curved));
        }
        Shape past = Cut(box, Box(-9, 6.02 - h, 20 - skin - 2 * h, 90, 6.02 + h, 20 - skin));
        Built(past, Volume(past) - 40 * 36 * Area, past.Fillet([EdgeAt(past, new Point3D(20, 0, 20))], 6, Curved));
    }

    /// <summary>A size that uses a face up says so, whatever the circular round's face has become there.</summary>
    [Fact]
    public void A_face_used_up_is_named_as_the_reason()
    {
        Shape boss = Case("boss root").Shape, tube = Cut(Upright(10, 20, 0, 0, 0), Upright(6, 30, 0, 0, -5));
        Refused(boss.Fillet([EdgeAt(boss, new Point3D(30 + 8 * Half, 20 + 8 * Half, 20))], 8, Curved), "uses up a face");
        Refused(tube.Fillet([EdgeAt(tube, new Point3D(10 * Half, 10 * Half, 20)), EdgeAt(tube, new Point3D(6 * Half, 6 * Half, 20))], 2, Curved), "use up the face between them");
    }

    /// <summary>Both edges of a bent bracket in one call, either first, and edges in a round plate, a shaft and a bar whose curved faces are nowhere near (the reviewer's cases).</summary>
    [Fact]
    public void A_curved_face_round_the_edge_but_far_from_it_is_no_hindrance()
    {
        foreach ((double t, double inner) in new[] { (1.0, 1.0), (1, 2), (1, 4), (2, 1), (2, 2), (2, 4), (3, 1), (3, 2), (3, 4), (6, 1), (6, 2), (6, 4) })
        {
            Shape bracket = Fused(Box(0, 0, 0, 50, 30, t), Box(0, 0, 0, t, 30, 40)).Simplify().Value.Shape;
            EdgeFillet inside = new(EdgeAt(bracket, new Point3D(t, 15, t)), inner), outside = new(EdgeAt(bracket, new Point3D(0, 15, 0)), inner + t);
            double volume = Volume(bracket) + 30 * Area * (inner * inner - (inner + t) * (inner + t));
            Built(bracket, volume, bracket.Fillet([inside, outside], Curved), rounds: 2);
            Built(bracket, volume, bracket.Fillet([outside, inside], Curved), rounds: 2);
        }
        Shape plate = Cut(Upright(20, 12, 0, 0, 0), Box(-6, -6, -1, 6, 6, 13)), shaft = Cut(Upright(10, 40, 0, 0, 0), Box(7, -3, -1, 12, 3, 41)),
            closed = Cut(Upright(10, 40, 0, 0, 0), Box(7, -3, 10, 12, 3, 41)), bar = Cut(Upright(10, 40, 0, 0, 0), Box(-4, -4, 20, 4, 4, 41));
        foreach (double r in new[] { 0.2, 2 })
        {
            Built(plate, Volume(plate) + 12 * r * r * Area, plate.Fillet([EdgeAt(plate, new Point3D(6, 6, 6))], r, Curved));
            Built(shaft, Volume(shaft) + 40 * r * r * Area, shaft.Fillet([EdgeAt(shaft, new Point3D(7, 3, 20))], r, Curved));
            Built(closed, Volume(closed) + 30 * r * r * Area, closed.Fillet([EdgeAt(closed, new Point3D(7, 3, 20))], r, Curved));
            Built(bar, Volume(bar) + 20 * r * r * Area, bar.Fillet([EdgeAt(bar, new Point3D(4, 4, 30))], r, Curved));
        }
        Shape tray = Fused(Cut(Box(0, 0, 0, 60, 40, 20), Box(3, 3, 3, 57, 37, 21)), Upright(2.5, 15, 8.66, 8.66, 2));
        Built(tray, Volume(tray) + 17 * 9 * Area, tray.Fillet([EdgeAt(tray, new Point3D(3, 3, 15))], 3, Curved));
    }

    /// <summary>
    /// The circular fillet of these two edges builds in the one order and fails in the other (a fault of its own); this one asks again the other way round.
    /// </summary>
    [Fact]
    public void Where_the_circular_round_builds_in_one_order_only_this_one_builds_in_both()
    {
        Shape part = Fused(Box(0, 0, 0, 60, 40, 6), Box(23, 0, 6, 25.9, 35.2, 14.2)).Simplify().Value.Shape;
        Edge front = EdgeAt(part, new Point3D(11.5, 0, 6)), side = EdgeAt(part, new Point3D(60, 20, 6));
        double one = Volume(part.Fillet([front, side], 2, Curved).Value.Shape);
        Assert.Equal(one, Volume(part.Fillet([side, front], 2, Curved).Value.Shape), 1e-6);
        Assert.Equal(Volume(part) - 63 * 4 * Area, one, 1e-6);
    }

    /// <summary>Another solid of a compound in the space an inside round fills would lie within the first from then on; one that is clear of it, or only touches the part, may stay.</summary>
    [Fact]
    public void Another_solid_in_the_space_filled_is_refused()
    {
        Shape bracket = Prism2();
        double volume = 7500 + 20 * 36 * Area;
        void Judge(Shape other, bool builds)
        {
            Shape both = Compound.Create([bracket, other]);
            Result<ShapeWithHistory<Shape>> made = both.Fillet([EdgeAt(bracket, new Point3D(5, 1, 5))], 6, Curved);
            if (builds)
            {
                Built(both, volume + Volume(other), made);
            }
            else
            {
                Assert.True(made.IsFailure);
            }
        }
        Shape Ball(double at) => Primitives.Sphere(0.5, new Frame3D(new Point3D(5 + at * Half, 10, 5 + at * Half), Direction3D.UnitX, Direction3D.UnitY)).Value.Shape;
        Judge(Ball(1.95), builds: false); // swallowed whole, without a word in the circular round
        Judge(Ball(2.4), builds: false);
        Judge(Ball(3), builds: false); // reaches in between the two sections
        Judge(Ball(3.1), builds: true);
        Judge(Box(11, 5, 5, 14, 9, 8), builds: false); // on the line where the round meets the floor
        Judge(Box(11.01, 5, 5, 14, 9, 8), builds: true);
        Judge(Box(0, 20, 0, 40, 30, 40), builds: true); // against the round's end
        Judge(Box(0, 0, -5, 40, 20, 0), builds: true); // under the floor
        Assert.Contains("another solid", both(Ball(1.95)), StringComparison.Ordinal);
        string both(Shape other) => Compound.Create([bracket, other]).AsShape().Fillet([EdgeAt(bracket, new Point3D(5, 1, 5))], 6, Curved).Error!.Message;
    }

    /// <summary>A small round between the ends of large faces: its volume is the difference of two large figures, and is held to their error, not to the round's size alone.</summary>
    [Theory]
    [InlineData(0.05)]
    [InlineData(0.2)]
    public void A_small_round_on_a_large_part(double radius)
    {
        Shape half = Cut(Upright(10, 20, 0, 0, 0), Box(-30, 1, -5, 30, 30, 30));
        Shape made = half.Fillet([EdgeAt(half, new Point3D(0, 1, 20))], radius, Curved).Value.Shape;
        Assert.True(made.Validate().IsValid);
        // The edge is a chord 1 from the axis, and longer by 2 / sqrt(99) for each mm further in
        double chord = 2 * Math.Sqrt(99);
        Assert.Equal(Volume(half) - chord * radius * radius * Area - 2 / Math.Sqrt(99) * Moment * radius * radius * radius, Volume(made), 5e-6);
    }

    /// <summary>
    /// At a small size the space between the two rounds is thinner than the distance within which the kernel can tell inside from outside: what lies in it, touching
    /// neither round, is refused all the same.
    /// </summary>
    [Theory]
    [InlineData(0.05)]
    [InlineData(0.3)]
    public void What_lies_in_the_space_of_a_small_round_is_refused(double radius)
    {
        // At the diagonal the section is 0.302 of the size from each face and the arc 0.293
        double at = 0.2975 * radius, half = 0.002 * radius;
        Shape Block(double x, double y, double z, double length) => Box(x, y - half, z - half, x + length, y + half, z + half);
        Shape cube = Box(0, 0, 0, 40, 30, 20), bracket = Prism2();
        foreach (double length in new[] { 0.01, 30 })
        {
            Shape part = Cut(cube, Block(5, at, 20 - at, length));
            Assert.True(part.Fillet([EdgeAt(part, new Point3D(2, 0, 20))], radius, Curved).IsFailure);
        }
        Shape loose = Compound.Create([bracket, Box(5 + 0.1 * radius, 10, 5 + 0.1 * radius, 5 + 0.15 * radius, 12, 5 + 0.15 * radius)]);
        Assert.True(loose.Fillet([EdgeAt(bracket, new Point3D(5, 1, 5))], radius, Curved).IsFailure);
    }

    /// <summary>A ball whose skin comes into the space through one of its faces, touching no edge of it and staying off the circular round, whichever way its seam lies.</summary>
    [Fact]
    public void A_ball_that_pokes_into_the_space_is_refused()
    {
        // The section is 2.5625 from the edge along the diagonal at a size of 6
        const double Section = 2.5625283;
        Shape cube = Box(0, 0, 0, 40, 30, 20), bracket = Prism2();
        foreach (double into in new[] { 0.02, 1e-4, -0.003 })
        {
            foreach (Direction3D axis in new[] { Direction3D.UnitX, Direction3D.UnitZ, new Direction3D(0, 1, -1), new Direction3D(1, 1, 1) })
            {
                double at = (Section + 1 - into) * Half;
                Shape Ball(Point3D centre) => Primitives.Sphere(1, new Frame3D(centre, axis, axis.X > 0.9 ? Direction3D.UnitY : new Direction3D(new Vector3D(axis).Cross(new Vector3D(1, 0, 0))))).Value.Shape;
                Shape part = Cut(cube, Ball(new Point3D(20, at, 20 - at))), loose = Compound.Create([bracket, Ball(new Point3D(5 + at, 10, 5 + at))]);
                Assert.Equal(into < 0, part.Fillet([EdgeAt(part, new Point3D(2, 0, 20))], 6, Curved).IsSuccess);
                Assert.Equal(into < 0, loose.Fillet([EdgeAt(bracket, new Point3D(5, 1, 5))], 6, Curved).IsSuccess);
            }
        }
    }

    /// <summary>Of a ring in a void beside the space the kernel gives a distance not proved the least, with the bound it did prove: clear by that bound it builds, and by one of 0 it is refused, though it is clear.</summary>
    [Theory]
    [InlineData(0.05, true)] // proved clear by 0.047
    [InlineData(1e-5, false)] // clear, but nothing proved
    public void A_distance_not_proved_the_least_counts_by_its_proved_bound(double clear, bool builds)
    {
        const double Section = 2.5625283;
        double at = (Section + 1 + clear + 2.2) * Half;
        Shape part = Cut(Box(0, 0, 0, 40, 30, 20), Primitives.Torus(2.2, 1, new Frame3D(new Point3D(20, at, 20 - at), Direction3D.UnitX, Direction3D.UnitZ)).Value.Shape);
        Result<ShapeWithHistory<Shape>> result = part.Fillet([EdgeAt(part, new Point3D(2, 0, 20))], 6, Curved);
        if (builds)
        {
            Built(part, Volume(part) - (1 - Math.PI / 4) * 36 * 40, result);
        }
        else
        {
            Refused(result, "in or near the space");
        }
    }

    /// <summary>The space filled is drawn in at its ends by 6e-7, so that a solid that only touches the round's end may stay. One that comes 1e-6 into it is refused.</summary>
    [Fact]
    public void A_solid_just_inside_the_end_of_the_space_filled_is_refused()
    {
        Shape bracket = Prism2(); // its end at y = 20
        foreach (double into in new[] { 1e-6, 0 })
        {
            Shape ball = Primitives.Sphere(0.3, new Frame3D(new Point3D(5.7, 20.3 - into, 5.7), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
            foreach (Shape other in new[] { Box(5.2, 20 - into, 5.2, 5.8, 25, 5.8), ball })
            {
                Assert.Equal(into == 0, Compound.Create([bracket, other]).Fillet([EdgeAt(bracket, new Point3D(5, 1, 5))], 6, Curved).IsSuccess);
            }
        }
    }

    /// <summary>The space filled about an axis, against a loose pin that stands on the plate beside the round, clear of it by 0.2, and a loose ball in the corner.</summary>
    [Fact]
    public void A_loose_solid_by_the_root_of_a_half_boss()
    {
        Shape boss = Fused(Box(-20, 0, 0, 20, 20, 5), Cut(Upright(8, 10, 0, 0, 5), Box(-20, -20, -1, 20, 0, 30)));
        Shape With(Shape other) => Compound.Create([boss.AllSolids()[0], other]);
        Shape pinned = With(Upright(0.5, 4, 11.7 * Half, 11.7 * Half, 5)), filled = With(Primitives.Sphere(0.1, new Frame3D(new Point3D(8.3 * Half, 8.3 * Half, 5.3), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape);
        Built(pinned, Volume(pinned) + Math.PI * (8 * Area * 9 + Moment * 27), pinned.Fillet([EdgeAt(pinned, new Point3D(0, 8, 5))], 3, Curved));
        Refused(filled.Fillet([EdgeAt(filled, new Point3D(0, 8, 5))], 3, Curved), "another solid");
    }

    /// <summary>The next one of the same, loose and end to end with the round; and about an axis a loose block against both the round's ends.</summary>
    [Fact]
    public void Another_solid_that_goes_on_where_the_round_ends_may_stay()
    {
        Shape bracket = Prism2(), half = Fused(Box(-20, 0, 0, 20, 20, 5), Cut(Upright(8, 10, 0, 0, 5), Box(-20, -20, -1, 20, 0, 30)));
        Shape two = Compound.Create([bracket, bracket.Moved(Placement.Translation(new Vector3D(0, 20, 0)))]);
        Built(two, Volume(two) + Area * 36 * 20, two.Fillet([EdgeAt(two, new Point3D(5, 1, 5))], 6, Curved));
        // However the two were made: a Boolean's solids have larger tolerances
        Shape joined = Fused(Box(0, 0, 0, 40, 20, 5), Box(0, 0, 0, 5, 20, 40)).Simplify().Value.Shape.AllSolids()[0];
        Shape pair = Compound.Create([joined, joined.Moved(Placement.Translation(new Vector3D(0, 20, 0)))]);
        Built(pair, Volume(pair) + Area * 36 * 20, pair.Fillet([EdgeAt(pair, new Point3D(5, 1, 5))], 6, Curved));
        Shape walled = Compound.Create([half.AllSolids()[0], Box(-20, -10, 0, 20, 0, 30)]);
        Built(walled, Volume(walled) + Math.PI * (8 * Area * 9 + Moment * 27), walled.Fillet([EdgeAt(walled, new Point3D(0, 8, 5))], 3, Curved));
    }

    /// <summary>A shaft with four of its shoulders rounded in one call: the rounds are rings about one axis, 1 apart, and a ring's box holds the hole in it too.</summary>
    [Fact]
    public void The_shoulders_of_a_shaft_are_rounded_together()
    {
        Shape shaft = Fused(Fused(Upright(10, 20, 0, 0, 0), Upright(15, 8, 0, 0, 20)), Upright(8, 30, 0, 0, 28));
        double Root(double r) => 2 * Math.PI * (r * Area * 4 + Moment * 8);
        double Rim(double r) => 2 * Math.PI * (r * Area * 4 - Moment * 8);
        (double R, double Z)[] at = [(10, 20), (8, 28), (15, 20), (15, 28)];
        Edge[] edges = [.. at.Select(a => shaft.AllEdges().Single(e => e.AllVertices().Length == 1 && e.AllVertices()[0].Point is var p && Math.Abs(p.Z - a.Z) < 1e-9 && Math.Abs(double.Hypot(p.X, p.Y) - a.R) < 1e-9))];
        Built(shaft, Math.PI * (2000 + 1800 + 1920) + Root(10) + Root(8) - 2 * Rim(15), shaft.Fillet(edges, 2, Curved), rounds: 4);
        // And a loose ring about the first round, clear of it
        Shape both = Compound.Create([shaft, Cut(Upright(18, 4, 0, 0, 14), Upright(14, 10, 0, 0, 12))]);
        Edge root = both.AllEdges().Single(e => e.IsSame(edges[0]));
        Built(both, Volume(both) + Root(10), both.Fillet([root], 2, Curved));
    }

    /// <summary>
    /// A thin ridge round a ring of splines about the round's axis, reaching into the space the round fills while the rest of the ring is clear of it: a loose ring by a boss's root.
    /// Places tried along the outline fall on either side of so thin a ridge.
    /// </summary>
    [Theory]
    [InlineData(9.3, 57)]
    [InlineData(9.3, 211)]
    [InlineData(12.3, 57)]
    public void A_thin_ridge_round_a_loose_ring_is_seen(double pole, double turn)
    {
        const double Low = -60 / 7.0;
        Shape body = Turned((0, -5), (12.1, -5), (12.1, 0), (10, 0), (10, 20), (0, 20));
        Shape ring = Turned(Ridged(new Point3D(12.3, 0, Low), new Vector3D(0, 0, 60), new Vector3D(pole - 12.3, 0, 0), 19.5 / 128, 0.0003125, new Vector3D(1.7, 0, 0)));
        Shape both = Compound.Create([body, ring.Moved(Placement.Rotation(new Axis3D(Point3D.Origin, Direction3D.UnitZ), Angle.FromDegrees(turn)))]);
        Edge foot = both.AllEdges().Single(static e => e.AllVertices().Length == 1 && Math.Abs(e.AllVertices()[0].Point.Z) < 1e-9 && Math.Abs(double.Hypot(e.AllVertices()[0].Point.X, e.AllVertices()[0].Point.Y) - 10) < 1e-9);
        Result<ShapeWithHistory<Shape>> result = both.Fillet([foot], 2, Curved);
        if (pole < 12)
        {
            Refused(result, "another solid");
        }
        else
        {
            Built(both, Volume(both) + 2 * Math.PI * (10 * Area * 4 + Moment * 8), result);
        }
    }

    /// <summary>The same ridge on the part's own face, a void round a shaft beneath its rim: past the section and short of the circular round.</summary>
    [Theory]
    [InlineData(0.996, false)]
    [InlineData(0.99, false)]
    [InlineData(0.6, true)]
    public void A_thin_ridge_round_a_void_is_seen(double reach, bool builds)
    {
        // The ball's centre is at 14 from the axis and 24 up; the section is 0.98713 of the radius from it at the middle
        Vector3D outward = new(Half, 0, Half), along = new(-Half, 0, Half);
        Shape shaft = Turned((0, 0), (20, 0), (20, 30), (0, 30));
        Shape ring = Turned(Ridged(new Point3D(14, 0, 24) + outward * 3.6 - along * 3, along * 6, outward * ((reach * 6 - 3.6) * 1.5), 0.4871, 0.0004, outward * -3));
        Shape part = Cut(shaft, ring);
        Edge rim = part.AllEdges().Single(static e => e.AllVertices().Length == 1 && Math.Abs(e.AllVertices()[0].Point.Z - 30) < 1e-9);
        Result<ShapeWithHistory<Shape>> result = part.Fillet([rim], 6, Curved);
        if (builds)
        {
            Built(part, Volume(part) - 2 * Math.PI * (20 * Area * 36 - Moment * 216), result);
        }
        else
        {
            Refused(result, "in or near the space");
        }
    }

    /// <summary>
    /// A void like a lentil in a shaft, both its faces of balls centred on the shaft's axis whose own axes lie across it: its sharp rim comes past the section, short of the circular
    /// round. The faces' own range about their own axes says nothing of where they lie about the shaft's.
    /// </summary>
    [Theory]
    [InlineData(2.52, 0, false)]
    [InlineData(2.52, 90, false)]
    [InlineData(3.2, -1, true)]
    public void A_ball_whose_axis_lies_across_the_rounds_is_seen(double depth, double turn, bool builds)
    {
        double x = 20 - depth * Half, z = 30 - depth * Half, rise = Math.Sqrt(200 * 200 - x * x);
        Direction3D across = new(Math.Cos(turn * Math.PI / 180), Math.Sin(turn * Math.PI / 180), 0);
        // Or along it, where it builds: across, how high such a face goes isn't told closely enough
        Direction3D axis = turn < 0 ? Direction3D.UnitZ : across;
        Shape Ball(double centre) => Primitives.Sphere(200, new Frame3D(new Point3D(0, 0, centre), axis, across.Cross(Direction3D.UnitZ))).Value.Shape;
        Shape part = Cut(Turned((0, 0), (20, 0), (20, 30), (0, 30)), BooleanOperations.Intersect(Ball(z - rise), Ball(z + rise)).Value.Shape);
        Edge rim = part.AllEdges().Single(static e => e.AllVertices().Length == 1 && Math.Abs(e.AllVertices()[0].Point.Z - 30) < 1e-9);
        Result<ShapeWithHistory<Shape>> result = part.Fillet([rim], 6, Curved);
        if (builds)
        {
            Built(part, Volume(part) - 2 * Math.PI * (20 * Area * 36 - Moment * 216), result);
        }
        else
        {
            Refused(result, "in or near the space");
        }
    }

    /// <summary>The same on the wall of a closed cavity in a cylinder, a wide ridge on a high wall: inside the circular solid, and past the section by 0.04.</summary>
    [Theory]
    [InlineData(8.906, false)]
    [InlineData(5.5, true)]
    public void A_ridge_on_the_wall_of_a_cavity_is_seen(double tip, bool builds)
    {
        Shape cavity = Turned(Ridged(new Point3D(5.5, 0, -0.5), new Vector3D(0, 0, -40), new Vector3D((tip - 5.5) * 1.5, 0, 0), 2.5 / 128, 0.0015625, new Vector3D(-2.5, 0, 0)));
        Shape part = Cut(Turned((0, -45), (10, -45), (10, 0), (0, 0)), cavity.Moved(Placement.Rotation(new Axis3D(Point3D.Origin, Direction3D.UnitZ), Angle.FromDegrees(57))));
        Edge rim = part.AllEdges().Single(static e => e.AllVertices().Length == 1 && Math.Abs(e.AllVertices()[0].Point.Z) < 1e-9);
        Result<ShapeWithHistory<Shape>> result = part.Fillet([rim], 4, Curved);
        if (builds)
        {
            Built(part, Volume(part) - 2 * Math.PI * (10 * Area * 16 - Moment * 64), result);
        }
        else
        {
            Refused(result, "in or near the space");
        }
    }

    /// <summary>And along a straight corner: a loose bar across the diagonal, 4 from the corner, with a ridge along it that reaches to 2, where the section is 2.56 off.</summary>
    [Theory]
    [InlineData(2, false)]
    [InlineData(4, true)]
    public void A_thin_ridge_along_a_loose_bar_is_seen(double nearest, bool builds)
    {
        Shape both = BarByABracket(nearest);
        Result<ShapeWithHistory<Shape>> result = both.Fillet([EdgeAt(both, new Point3D(5, 1, 5))], 6, Curved);
        if (builds)
        {
            Built(both, Volume(both) + Area * 36 * 20, result);
        }
        else
        {
            Refused(result, "another solid");
        }
    }

    /// <summary>A shelled part with a wavy spline side, whose inner wall there is an offset of the outer one: the round on the far side is 20 and more from it.</summary>
    [Fact]
    public void An_offset_wall_well_away_from_the_round_is_no_hindrance()
    {
        var wave = new BSplineCurve3D([new(40, 30, 0), new(30, 36, 0), new(20, 24, 0), new(10, 36, 0), new(0, 30, 0)], [0, 1, 2], [4, 1, 4], 3);
        Shape body = Face.FromWire(Wire.FromEdges([Edge.Line(new Point3D(0, 0, 0), new Point3D(40, 0, 0)).Value, Edge.Line(new Point3D(40, 0, 0), new Point3D(40, 30, 0)).Value,
            Edge.FromCurve(wave).Value, Edge.Line(new Point3D(0, 30, 0), new Point3D(0, 0, 0)).Value]).Value).Value.Extrude(new Vector3D(0, 0, 20)).Value.Shape;
        Face top = body.AllFaces().Single(static f => f.AllVertices().All(static v => Math.Abs(v.Point.Z - 20) < 1e-9));
        Shape shelled = body.ThickSolid([top], -2, new OffsetOptions { Join = JoinKind.Intersection }).Value.Shape;
        Assert.Contains(shelled.AllFaces(), static f => f.ToSurface().Value.Kind == SurfaceKind.OffsetSurface);
        Built(shelled, Volume(shelled) - Area * 16 * 40, shelled.Fillet([EdgeAt(shelled, new Point3D(20, 0, 0))], 4, Curved));
    }

    /// <summary>A loose sheet of a spline and its offset, across the corner and clear of the space, but too near for its box to say so: the message says that it is the offset.</summary>
    [Theory]
    [InlineData(5.53, 0.7, false)]
    [InlineData(9, 0.2, true)]
    public void An_offset_close_to_the_round_is_refused_and_named(double pole, double thick, bool builds)
    {
        Shape bracket = Prism2(), at = ShapeFactory.VertexAt(new Point3D(5, 10, 5));
        var bent = new BSplineCurve3D([new(12, 2, 5.6), new(pole, 2, pole), new(5.6, 2, 12)], [0, 1], [3, 3], 2);
        Face middle = Edge.FromCurve(bent).Value.Extrude(new Vector3D(0, 16, 0)).Value.Shape.AllFaces()[0];
        // Thickened away from the round: the face that is offset is the further one
        Shape sheet = new[] { thick, -thick }.Select(t => middle.Thicken(t).Value.Shape).MaxBy(s => s.Distance(at).Value.Value);
        Assert.Contains(sheet.AllFaces(), static f => f.ToSurface().Value.Kind == SurfaceKind.OffsetSurface);
        Shape both = Compound.Create([bracket, sheet]);
        Edge corner = EdgeAt(both, new Point3D(5, 1, 5));
        Assert.True(both.Fillet([corner], 6).IsSuccess);
        Result<ShapeWithHistory<Shape>> result = both.Fillet([corner], 6, Curved);
        if (builds)
        {
            Built(both, Volume(both) + Area * 36 * 20, result);
        }
        else
        {
            Refused(result, "an offset of another surface or curve, which can't be checked so close by");
        }
    }

    /// <summary>A part that carries a mesh, one small triangle far from every face, as a BREP file may hold, has the same answer: no mesh stands in for its surfaces.</summary>
    [Theory]
    [InlineData(2, false)]
    [InlineData(4, true)]
    public void A_mesh_carried_from_a_file_changes_nothing(double nearest, bool builds)
    {
        Shape both = Edited(BarByABracket(nearest), static lines =>
        {
            int faces = 0;
            for (int i = 0; i < lines.Count - 1; i++)
            {
                if (lines[i].Trim() == "Fa")
                {
                    lines[i + 1] = lines[i + 1].TrimEnd() + "\n2  1";
                    faces++;
                }
            }
            Assert.True(faces > 0);
            lines[lines.FindIndex(static l => l.StartsWith("Triangulations", StringComparison.Ordinal))] = "Triangulations 1\n3 1 0 0.01\n90 90 90 90.01 90 90 90 90.01 90 \n1 2 3 ";
        });
        Result<ShapeWithHistory<Shape>> result = both.Fillet([EdgeAt(both, new Point3D(5, 1, 5))], 6, Curved);
        if (builds)
        {
            Built(both, Volume(both) + Area * 36 * 20, result);
        }
        else
        {
            Refused(result, "another solid");
        }
    }

    /// <summary>
    /// A loose ring over a boss's root, its outline one arch towards the root, in a surface that keeps only the arch's first part: the face goes on past the curve's last knot, by its
    /// continuation, as some files' faces do. The arch's top is past the section by 0.017, or 0.07 short of it. Past the
    /// last knot nothing proves where the face goes, so one short of the section is refused as well.
    /// </summary>
    [Theory]
    [InlineData(1, 0.99, false)]
    [InlineData(0.3, 0.99, false)]
    [InlineData(0.1, 0.99, false)]
    [InlineData(1, 0.975, true)]
    [InlineData(0.3, 0.975, false)]
    public void An_outline_that_goes_on_past_its_last_knot_is_seen(double keep, double top, bool builds)
    {
        const double r = 6, foot = 0.8 * r;
        var towards = new Vector3D(-Half, 0, -Half);
        var along = new Vector3D(Half, 0, -Half);
        Point3D centre = new(10 + r, 0, 2 * r);
        double up = foot + (top * r - foot) * 4 / 3;
        Point3D[] poles = [centre + towards * foot - along * 0.9, centre + towards * up - along * 0.36, centre + towards * up + along * 0.36, centre + towards * foot + along * 0.9];
        Shape ring = Turned(Wire.FromEdges([Edge.FromCurve(new BSplineCurve3D(poles, [0, 1], [4, 4], 3)).Value, Edge.Line(poles[3], poles[0]).Value]).Value);
        ring = Volume(ring) < 0 ? ring.Reversed() : ring;
        if (keep < 1)
        {
            ring = Edited(ring, lines =>
            {
                // A turned surface: its axis on one line, then its outline, a spline that isn't rational or periodic, of degree 3 with 4 poles and 2 knots
                int from = lines.FindIndex(static l => l.StartsWith("Surfaces", StringComparison.Ordinal));
                int at = lines.FindIndex(from, static l => l.StartsWith("7 0 0  3 4 2 ", StringComparison.Ordinal));
                Assert.True(at > from);
                double[] read = [.. lines[at].Split(' ', StringSplitOptions.RemoveEmptyEntries).Skip(6).Select(static n => double.Parse(n, CultureInfo.InvariantCulture))];
                Vector3D[] left = [.. Enumerable.Range(0, 4).Select(k => new Vector3D(read[3 * k], read[3 * k + 1], read[3 * k + 2]))];
                var kept = new List<Vector3D> { left[0] };
                while (left.Length > 1)
                {
                    left = [.. left.Zip(left.Skip(1), (a, b) => a + (b - a) * keep)];
                    kept.Add(left[0]);
                }
                lines[at] = string.Create(CultureInfo.InvariantCulture, $"7 0 0  3 4 2  {string.Join("  ", kept.Select(static k => string.Create(CultureInfo.InvariantCulture, $"{k.X:R} {k.Y:R} {k.Z:R}")))}");
                Assert.Equal("0 4 1 4", string.Join(' ', lines[at + 1].Split(' ', StringSplitOptions.RemoveEmptyEntries)));
                lines[at + 1] = string.Create(CultureInfo.InvariantCulture, $" 0 4 {keep:R} 4");
                // The curve is written with its own range before it, which is longer than what is kept
                Assert.Equal("8 0 1", lines[at - 1].Trim());
                lines.RemoveAt(at - 1);
            });
        }
        Assert.True(ring.Validate().IsValid, string.Join("; ", ring.Validate().Problems.Select(static p => p.ToString())));
        Shape boss = Turned((0, 0), (34, 0), (34, r), (10, r), (10, 30), (0, 30));
        Shape part = Compound.Create([(Shape)Assert.Single(boss.AllSolids()), (Shape)Assert.Single(ring.AllSolids())]);
        Edge root = part.AllEdges().Single(static e => e.ToCurve().TryGetCircle(out Circle3D c) && Math.Abs(c.Radius - 10) < 1e-9 && Math.Abs(c.Origin.Z - r) < 1e-9);
        Result<ShapeWithHistory<Shape>> result = part.Fillet([root], r, Curved);
        if (builds)
        {
            Built(part, Volume(part) + 2 * Math.PI * (10 * Area * r * r + Moment * r * r * r), result);
        }
        else
        {
            Refused(result, "another solid");
        }
    }

    /// <summary>
    /// A loose solid that takes in all of the space an inside round fills, or a part of it, or one end of it, has it; one with that space in its own hollow has none of it. The space is one
    /// piece, so where no face of the solid comes near it, one place of it tells for all.
    /// </summary>
    [Theory]
    [InlineData("all of it and the part too", false)]
    [InlineData("a stretch along the edge", false)]
    [InlineData("one end", false)]
    [InlineData("in its hollow", true)]
    [InlineData("in its hollow, a ball's", true)]
    public void A_loose_solid_round_the_space_is_seen(string how, bool builds) => Beside(how switch
    {
        "all of it and the part too" => Box(-10, -10, -10, 60, 40, 60),
        "a stretch along the edge" => Box(-10, 10, -10, 60, 20, 60),
        "one end" => Box(-10, -10, -10, 60, 3, 60),
        "in its hollow" => Cut(Box(-20, -20, -20, 70, 50, 70), Box(-10, -10, -10, 60, 40, 60)),
        _ => Cut(Primitives.Sphere(80, new Frame3D(new Point3D(20, 15, 20), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape,
            Primitives.Sphere(60, new Frame3D(new Point3D(20, 15, 20), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape),
    }, 6, builds);

    /// <summary>A void of two shallow balls' caps under a shaft's rim, their axes along the round's or leant from it by a hair, or lying across: about 0.08 clear of the space.</summary>
    [Theory]
    [InlineData(0)]
    [InlineData(1e-8)]
    [InlineData(1e-3)]
    [InlineData(1)]
    public void A_shallow_void_clear_of_the_round_may_stay(double lean)
    {
        const double ball = 200, depth = 2.639;
        double half = 10 - depth * Half, high = Math.Sqrt(ball * ball - half * half), level = 30 - depth * Half;
        Direction3D axis = new(Math.Sin(lean), 0, Math.Cos(lean));
        Shape Ball(double z) => Primitives.Sphere(ball, new Frame3D(new Point3D(0, 0, z), axis, Direction3D.UnitY)).Value.Shape;
        Shape lentil = Ball(level - high).Intersect(Ball(level + high)).Value.Shape;
        Shape part = Cut(Upright(10, 30, 0, 0, 0), lentil);
        Edge rim = part.AllEdges().Single(static e => e.AllVertices().Length == 1 && Math.Abs(e.AllVertices()[0].Point.Z - 30) < 1e-9);
        Built(part, Volume(part) - 2 * Math.PI * (10 * Area * 36 - Moment * 216), part.Fillet([rim], 6, Curved));
    }

    // How far from an inside edge at right angles the section passes, along the line between the two faces, for a radius of 1
    private const double Nearest = 0.42708804695968;

    // The bracket's inside edge along y at x = z = 5, and beside it another solid whose point nearest the edge is on the line between the faces
    private static readonly Shape Bracket = Fused(Box(0, 0, 0, 40, 30, 5), Box(0, 0, 0, 5, 30, 40)).Simplify().Value.Shape;

    private static void Beside(Shape other, double radius, bool builds)
    {
        Shape part = Compound.Create([(Shape)Assert.Single(Bracket.AllSolids()), (Shape)Assert.Single(other.AllSolids())]);
        Result<ShapeWithHistory<Shape>> made = part.Fillet([EdgeAt(Bracket, new Point3D(5, 15, 5))], radius, Curved);
        if (builds)
        {
            Built(part, Volume(part) + 30 * radius * radius * Area, made);
        }
        else
        {
            Refused(made, "stands in or near the space");
        }
    }

    // A cubic's knots and its poles' places, with five knots close together at middle: the pole there makes a finger or a spike, foot wide
    private static (double[] Knots, int[] Times, double[] Places) Crowded(double middle, double foot)
    {
        double d = foot / 4;
        double[] knots = [0, middle - 2 * d, middle - d, middle, middle + d, middle + 2 * d, 1];
        int[] times = [4, 1, 1, 1, 1, 1, 4];
        double[] flat = [.. knots.SelectMany((k, i) => Enumerable.Repeat(k, times[i]))];
        return (knots, times, [.. Enumerable.Range(0, flat.Length - 4).Select(i => (flat[i + 1] + flat[i + 2] + flat[i + 3]) / 3)]);
    }

    /// <summary>A spline surface's thin spike whose tip touches the section, or goes into it, or stands clear of it: the kernel's distance to such a spike can be out
    /// with nothing said, so it isn't asked.</summary>
    [Theory]
    [InlineData(0.05, -0.02, false)]
    [InlineData(0.05, 0, false)]
    [InlineData(0.05, 0.003, true)]
    [InlineData(0.001, -0.02, false)]
    [InlineData(0.001, 0, false)]
    [InlineData(0.001, 0.003, true)]
    public void A_thin_spike_is_seen(double foot, double gap, bool builds)
    {
        const double middle = 0.4371, wide = 8, high = 8, radius = 6;
        (double[] knots, int[] times, double[] places) = Crowded(middle, foot);
        Point3D[] poles = [.. from a in places from b in places select new Point3D(wide * (a - middle), wide * (b - middle),
            Math.Abs(a - middle) < foot / 16 && Math.Abs(b - middle) < foot / 16 ? 2.25 * high : 0)];
        var surface = new BSplineSurface(new Grid<Point3D>(poles, places.Length, places.Length), knots, knots, times, times, 3, 3, false, false);
        Shape block = Face.FromSurface(surface, (new Interval(0, 1), new Interval(0, 1))).Value.Extrude(new Vector3D(0, 0, -3)).Value.Shape;
        double at = 5 + (Nearest * radius + gap) * Half;
        var tip = new Point3D(at, 15, at);
        block = (Volume(block) < 0 ? block.Reversed() : block).Moved(Placement.FromFrame(new Frame3D(tip + new Vector3D(Half, 0, Half) * high, new Direction3D(-1, 0, -1), Direction3D.UnitY)));
        Assert.InRange(block.Distance((Shape)ShapeFactory.VertexAt(tip)).Value.Value, 0, 1e-6);
        Beside(block, radius, builds);
    }

    /// <summary>A narrow finger of a ball's face, bounded by a spline, that dips into the section between its own edges: the kernel's distance misses the finger, so the
    /// face is followed in proved pieces. Clear by 0.01 mm it builds.</summary>
    [Theory]
    [InlineData(0.1, true, false)]
    [InlineData(0.03, true, false)]
    [InlineData(0.005, true, false)]
    [InlineData(0.1, false, true)]
    [InlineData(0.03, false, true)]
    [InlineData(0.005, false, true)]
    public void A_narrow_finger_of_a_face_is_seen(double foot, bool dips, bool builds)
    {
        const double middle = 0.4371, ball = 5, radius = 20, span = 1.5, length = 0.4, start = -0.3 * length, back = start - 0.8, end = start + 2.2 * length;
        double half = 0.93 * foot * span * ball / 4, dip = dips ? 0.6 * half * half / 2 * (1 / ball - 1 / radius) : -0.01;
        double at = 5 + (Nearest * radius + ball - dip) * Half;
        var surface = new SphericalSurface(new CoordinateSystem(new Point3D(at, 15, at), new Direction3D(1, 0, -1), new Direction3D(-1, 0, -1)), ball);
        (double[] knots, int[] times, double[] places) = Crowded(middle, foot);
        Point2D[] poles = [.. places.Select((v, i) => new Point2D(i == 0 || i == places.Length - 1 ? end : Math.Abs(v - middle) < foot / 16 ? start + 1.5 * length : start, (v - middle) * span))];
        double low = -middle * span, high = (1 - middle) * span;
        Edge Line(double u0, double v0, double u1, double v1) => Edge.FromCurve(new BSplineCurve2D([new Point2D(u0, v0), new Point2D(u1, v1)], [0.0, 1.0], [2, 2], 1), surface).Value;
        Wire around = Wire.FromEdges([Edge.FromCurve(new BSplineCurve2D(poles, knots, times, 3), surface).Value, Line(end, high, back, high), Line(back, high, back, low), Line(back, low, end, low)]).Value;
        Shape tongue = Face.FromSurface(surface, boundary: around).Value.Extrude(new Vector3D(12 * Half, 0, 12 * Half)).Value.Shape;
        Beside(Volume(tongue) < 0 ? tongue.Reversed() : tongue, radius, builds);
    }

    // The whole shape as BREP text, every number to its last digit
    private static string Written(Shape shape)
    {
        using var written = new MemoryStream();
        Assert.True(Kerf.Exchange.Brep.Write(shape, written).IsSuccess);
        return System.Text.Encoding.ASCII.GetString(written.ToArray());
    }

    // A shape written to a BREP file, its lines edited, and read back
    private static Shape Edited(Shape shape, Action<List<string>> edit)
    {
        using var written = new MemoryStream();
        Assert.True(Kerf.Exchange.Brep.Write(shape, written).IsSuccess);
        List<string> lines = [.. System.Text.Encoding.ASCII.GetString(written.ToArray()).Split('\n')];
        edit(lines);
        using var read = new MemoryStream(System.Text.Encoding.ASCII.GetBytes(string.Join('\n', lines)));
        return Kerf.Exchange.Brep.Read(read, null, null).Value;
    }

    /// <summary>A closed void by an outside edge: whole in the corner taken off, partly in it, or whole in what stays.</summary>
    [Theory]
    [InlineData(1.2, false)]
    [InlineData(2.4, false)]
    [InlineData(3.2, true)]
    public void A_void_in_the_corner_taken_off_is_refused(double depth, bool builds)
    {
        Shape Ball(double x, double z) => Primitives.Sphere(0.4, new Frame3D(new Point3D(x, 10, z), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
        Shape part = Cut(Box(0, 0, 0, 20, 20, 20), Ball(depth * Half, 20 - depth * Half));
        Result<ShapeWithHistory<Shape>> result = part.Fillet([EdgeAt(part, new Point3D(0, 1, 20))], 6, Curved);
        if (builds)
        {
            Built(part, Volume(part) - Area * 36 * 20, result);
        }
        else
        {
            Assert.True(result.IsFailure);
        }
    }

    /// <summary>A thin slot along the edge from the wall the edge ends at, whole in the corner taken off: it goes with the corner, and nothing of it is left.</summary>
    [Fact]
    public void A_slot_in_the_corner_taken_off_goes_with_it()
    {
        Shape part = Cut(Box(0, 0, 0, 20, 20, 20), Box(0.8, -1, 19.2, 0.8054, 4.45, 19.2087));
        Built(part, 8000 - Area * 36 * 20, part.Fillet([EdgeAt(part, new Point3D(0, 10, 20))], 6, Curved));
    }

    public static TheoryData<double, double, double> SlotsFromTheWall()
    {
        TheoryData<double, double, double> slots = [];
        foreach (double size in new[] { 0.5, 1, 1.5, 2 })
        {
            foreach (double from in new[] { 0.2, 0.5, 1.2, 2, 3 })
            {
                foreach (double start in new[] { 0.0, -1 })
                {
                    slots.Add(size, from, start);
                }
            }
        }
        return slots;
    }

    /// <summary>
    /// A square slot shut in along the edge, from the wall the edge ends at or from 1 inside that wall: whole in the corner taken off, half in it, or clear of it. The circular round leaves the
    /// slot's shell standing outside the solid and says nothing. What is right is the plain part rounded first and the slot cut from it after.
    /// </summary>
    [Theory]
    [MemberData(nameof(SlotsFromTheWall))]
    public void A_slot_from_the_wall_the_round_ends_on_is_refused_or_right(double size, double from, double start)
    {
        Shape body = Fused(Box(0, 0, 0, 40, 30, 30), Box(-6, -10, -10, 0, 30, 30)), slot = Box(start, from, from, 9, from + size, from + size);
        Shape part = Cut(body, slot);
        Result<ShapeWithHistory<Shape>> result = part.Fillet([EdgeAt(part, new Point3D(20, 0, 0))], 5, Curved);
        if (result.IsFailure)
        {
            return;
        }
        Shape first = body.Fillet([EdgeAt(body, new Point3D(20, 0, 0))], 5, Curved).Value.Shape;
        Built(part, Volume(Cut(first, slot)), result);
    }

    /// <summary>A slot shut in along the whole edge, from inside one wall to inside another: no corner of it is within the round's length.</summary>
    [Theory]
    [InlineData(0.2, 1.0, false)]
    [InlineData(4, 1.0, true)]
    public void A_slot_from_wall_to_wall_is_seen(double from, double size, bool builds)
    {
        Shape body = Fused(Fused(Box(0, 0, 0, 40, 30, 30), Box(-6, -10, -10, 0, 30, 30)), Box(40, -10, -10, 46, 30, 30));
        Shape part = Cut(body, Box(-1, from, from, 41, from + size, from + size));
        Result<ShapeWithHistory<Shape>> result = part.Fillet([EdgeAt(part, new Point3D(20, 0, 0))], 5, Curved);
        if (builds)
        {
            Built(part, Volume(part) - Area * 25 * 40, result);
        }
        else
        {
            Assert.True(result.IsFailure);
        }
    }

    /// <summary>The upright corner that a hollow L block's walls stand into its hollow with, rounded by more than the wall: the far corner of its rim has nothing to do with the round.</summary>
    [Fact]
    public void A_corner_far_beyond_the_edge_is_not_taken_for_a_void()
    {
        Shape Block(double inset, double low) => Cut(Box(inset, inset, low, 40 - inset, 30 - inset, 20 + inset), Box(20 - inset, 15 - inset, low - 1, 41, 31, 21 + inset));
        Shape part = Cut(Block(0, 0), Block(3, 3));
        Built(part, Volume(part) - Area * 5.4 * 5.4 * 17, part.Fillet([EdgeAt(part, new Point3D(17, 12, 11.5))], 5.4, Curved));
    }

    /// <summary>A loose ring about a boss, 0.6 clear of the round, true to its axis or leaning a little.</summary>
    [Theory]
    [InlineData(0)]
    [InlineData(1e-8)]
    [InlineData(1e-6)]
    [InlineData(1e-4)]
    [InlineData(1e-3)]
    [InlineData(1e-2)]
    public void A_loose_ring_that_leans_a_little_may_stay(double lean)
    {
        Shape body = Turned((0, -5), (30, -5), (30, 0), (10, 0), (10, 20), (0, 20));
        Shape ring = Primitives.Torus(13.6, 1, new Frame3D(new Point3D(0, 0, 1.5), new Direction3D(Math.Sin(lean), 0, Math.Cos(lean)), Direction3D.UnitY)).Value.Shape;
        Shape both = Compound.Create([body, ring]);
        Edge foot = both.AllEdges().Single(static e => e.AllVertices().Length == 1 && Math.Abs(e.AllVertices()[0].Point.Z) < 1e-9 && Math.Abs(double.Hypot(e.AllVertices()[0].Point.X, e.AllVertices()[0].Point.Y) - 10) < 1e-9);
        Built(both, Volume(both) + 2 * Math.PI * (10 * Area * 4 + Moment * 8), both.Fillet([foot], 2, Curved));
    }

    /// <summary>
    /// A bar into a disc of its own width, a side out of tangent by about as much as a file's rounded numbers leave: the circular round is built, this one is refused and says so. Exactly
    /// tangent, or within 1e-11 of it, it is built.
    /// </summary>
    [Theory]
    [InlineData(0, true)]
    [InlineData(1e-11, true)]
    [InlineData(-1e-11, true)]
    [InlineData(3e-10, false)]
    [InlineData(-3e-10, false)]
    [InlineData(1e-8, false)]
    [InlineData(-1e-8, false)]
    public void A_side_all_but_tangent_to_the_cylinder_at_the_end(double inside, bool builds)
    {
        Shape bar = Fused(Prism(10, (0, inside), (40, inside), (40, 16), (0, 16)), Upright(8, 20, 40, 8, 0));
        Edge front = EdgeAt(bar, new Point3D(20, inside, 10));
        Assert.True(bar.Fillet([front], 2).IsSuccess);
        Result<ShapeWithHistory<Shape>> result = bar.Fillet([front], 2, Curved);
        if (builds)
        {
            Built(bar, Volume(bar) - 32.30170393, result);
        }
        else
        {
            Refused(result, $"very nearly tangent, but {Math.Abs(inside):G2} off");
        }
    }

    /// <summary>
    /// A bar into a disc that both its sides cut, where the line in which the round meets the top all but touches the disc: no face is near tangent, exact is refused too, and it says
    /// so. A somewhat smaller size is built, and so is the circular section.
    /// </summary>
    [Theory]
    [InlineData(0)]
    [InlineData(1e-9)]
    [InlineData(-1e-9)]
    [InlineData(1e-6)]
    public void A_border_that_all_but_touches_the_cylinder_at_the_end(double off)
    {
        Shape bar = Fused(Box(0, 0, 0, 40, 16, 10), Upright(8, 30, 40, -6 + off, -5));
        Edge front = EdgeAt(bar, new Point3D(20, 0, 10));
        string said = Refused(bar.Fillet([front], 2, Curved), "the line where the round meets a face beside the edge only just touches the cylinder that the round ends on, or runs very close to touching it").Message;
        Assert.DoesNotContain("tangent", said, StringComparison.Ordinal);
        Assert.True(bar.Fillet([front], 2).IsSuccess);
        Assert.True(bar.Fillet([front], 1.95, Curved).IsSuccess);
    }

    /// <summary>
    /// At each side of three limits: an end on a flat face at 2.9 degrees to the edge, one on a cylinder whose axis is at 12.9 degrees to it, and a bend of 5.7 degrees that the fillet runs on over.
    /// </summary>
    [Theory]
    [InlineData("flat end", 2.8, "on a flat face that runs nearly along it, at less than about 2.9 degrees to the edge")]
    [InlineData("flat end", 3, null)]
    [InlineData("drilled hole", 12.5, "on a cylinder that runs nearly along it, its axis at less than about 12.9 degrees to the edge")]
    [InlineData("drilled hole", 13.5, null)]
    [InlineData("post", 12.5, "on a cylinder that runs nearly along it, its axis at less than about 12.9 degrees to the edge")]
    [InlineData("post", 13.5, null)]
    [InlineData("bend", 5, "edges that join smoothly, or turn by less than about 5.7 degrees")]
    [InlineData("bend", 6, null)]
    public void The_least_angles_at_an_end(string part, double degrees, string? says)
    {
        double angle = degrees * Math.PI / 180, slope = Math.Tan(angle);
        Shape Rod() => Cylinder(3, 160, new Point3D(95 - 80 * Math.Cos(angle), 0, 10 - 80 * Math.Sin(angle)), new Direction3D(1, 0, slope), Direction3D.UnitY);
        Shape solid = part switch
        {
            "flat end" => Prism(10, (-40, 0), (60, 0), (10, 50 * slope), (10, 20), (-40, 20)),
            "drilled hole" => Cut(Box(0, 0, 0, 100, 20, 10), Rod()),
            "post" => Fused(Box(0, 0, 0, 100, 20, 10), Rod()),
            _ => Prism(10, (0, 0), (20, 0), (40, 20 * slope), (40, 20), (0, 20)),
        };
        Edge edge = EdgeAt(solid, new Point3D(10, 0, 10));
        Result<ShapeWithHistory<Shape>> result = solid.Fillet([edge], 1, Curved);
        if (says is null)
        {
            Assert.True(result.IsSuccess, result.Error?.Message);
            Assert.True(result.Value.Shape.Validate().IsValid);
        }
        else
        {
            Refused(result, says);
        }
    }

    /// <summary>
    /// With <see cref="TightCorners.Collapse"/> asked as well, a corner tighter than the radius is refused, naming both options, wherever the part lies and whichever edges are asked: a whole
    /// top, one of its edges, a corner's arc. What it says to do is built. No collapsed round is ever the base of this one.
    /// </summary>
    [Theory]
    [InlineData("top", 0)]
    [InlineData("top", 1e6)]
    [InlineData("one edge", 0)]
    [InlineData("the corner's arc", 0)]
    public void A_corner_to_collapse_is_refused_naming_both_options(string part, double far)
    {
        Shape box = Box(0, 0, 0, 40, 30, 20);
        Shape rounded = box.Fillet([.. new[] { (0, 0), (40, 0), (40, 30), (0, 30) }.Select(c => EdgeAt(box, new Point3D(c.Item1, c.Item2, 10)))], 2).Value.Shape;
        Shape solid = rounded.Moved(Placement.Translation(far, -far, 0));
        Edge[] top = [.. solid.AllEdges().Where(static e => e.AllVertices().All(static v => Math.Abs(v.Point.Z - 20) < 1e-9))];
        bool Arc(Edge e) => e.ToCurve().TryGetCircle(out _);
        Edge[] asked = part switch
        {
            "top" => top,
            "one edge" => [top.First(e => !Arc(e))],
            _ => [top.First(Arc)],
        };
        FilletOptions both = Curved with { TightCorners = TightCorners.Collapse };
        foreach (FilletOptions options in new[] { both, both with { CheckResult = false } })
        {
            string said = Refused(solid.Fillet(asked, 5, options), $"the radius is more than the tightest corner beside those edges fits (2)").Message;
            Assert.Contains("TightCorners.Collapse", said, StringComparison.Ordinal);
            Assert.Contains("FilletSection.Curvature", said, StringComparison.Ordinal);
            Assert.Contains("with the circular section (FilletSection.Circular) and TightCorners.Collapse it may be built", said, StringComparison.Ordinal);
        }
        // What it says to do
        Shape advised = solid.Fillet(asked, 5, both with { Section = FilletSection.Circular }).Value.Shape;
        Assert.True(advised.Validate().IsValid);
        Assert.True(Volume(advised) < Volume(solid));
        Result<ShapeWithHistory<Shape>> alone = solid.Fillet(asked, 5, Curved);
        Assert.True(alone.IsFailure);
        Assert.DoesNotContain("set to Collapse in the", alone.Error!.Message, StringComparison.Ordinal);
    }

    /// <summary>Too large for a rim that has no corner to collapse, or whose corner can't be: refused as without <see cref="TightCorners.Collapse"/>, saying the most that fits, and the pair of
    /// options isn't blamed, as the circular section with it is refused there too.</summary>
    [Theory]
    [InlineData("disc", 0)]
    [InlineData("disc", 1e6)]
    [InlineData("half a disc", 0)]
    [InlineData("half a disc", 1e6)]
    public void Where_nothing_can_be_collapsed_the_refusal_is_the_ordinary_one(string part, double far)
    {
        Shape disc = Upright(4, 20, 0, 0, 0);
        Shape solid = (part == "disc" ? disc : Cut(disc, Box(-20, -20, -1, 0, 20, 21))).Moved(Placement.Translation(far, -far, 0));
        Edge[] rim = [solid.AllEdges().First(static e => e.ToCurve().TryGetCircle(out Circle3D c) && Math.Abs(c.Origin.Z - 20) < 1e-9)];
        FilletOptions both = Curved with { TightCorners = TightCorners.Collapse };
        Diagnostic said = solid.Fillet(rim, 5, both).Error!, without = solid.Fillet(rim, 5, Curved).Error!;
        Assert.Equal((without.Code, without.Message), (said.Code, said.Message));
        Assert.Contains("the most that fits is 4", said.Message, StringComparison.Ordinal);
        Assert.DoesNotContain("Collapse", said.Message, StringComparison.Ordinal);
        Assert.True(solid.Fillet(rim, 5, both with { Section = FilletSection.Circular }).IsFailure);
    }

    /// <summary>Where no corner is tighter than the radius, <see cref="TightCorners.Collapse"/> changes nothing of this round, to the last digit; nor where another reason refuses it.</summary>
    [Theory]
    [InlineData("box edge")]
    [InlineData("hole rim")]
    [InlineData("half a disc")]
    [InlineData("two at a corner")]
    public void Where_no_corner_is_tight_collapsing_changes_nothing(string part)
    {
        Shape box = Box(0, 0, 0, 40, 30, 20);
        (Shape solid, double radius) = part switch
        {
            "hole rim" => (Cut(box, Upright(6, 40, 20, 15, -10)), 1.0),
            "half a disc" => (Cut(Upright(8, 20, 0, 0, 0), Box(-20, -20, -1, 0, 20, 21)), 2.0),
            _ => (box, 3.0),
        };
        Edge[] edges = part switch
        {
            "box edge" => [EdgeAt(box, new Point3D(20, 0, 20))],
            "two at a corner" => [EdgeAt(box, new Point3D(20, 0, 20)), EdgeAt(box, new Point3D(40, 15, 20))],
            _ => [solid.AllEdges().First(static e => e.ToCurve().TryGetCircle(out Circle3D c) && Math.Abs(c.Origin.Z - 20) < 1e-9)],
        };
        Result<ShapeWithHistory<Shape>> without = solid.Fillet(edges, radius, Curved), with = solid.Fillet(edges, radius, Curved with { TightCorners = TightCorners.Collapse });
        Assert.Equal(part != "two at a corner", without.IsSuccess);
        Assert.Equal(without.IsSuccess, with.IsSuccess);
        Assert.Equal(without.Diagnostics.Select(static d => d.Message), with.Diagnostics.Select(static d => d.Message));
        if (without.IsSuccess)
        {
            Assert.Equal(Written(without.Value.Shape), Written(with.Value.Shape));
        }
    }

    /// <summary>A ball in the bottom of a round pocket, clear of the round at the pocket's foot however near to the arc's own side it stands.</summary>
    [Fact]
    public void A_ball_in_a_pocket_may_stay()
    {
        const double r = 9, ball = 9.452, high = 9.5;
        Shape pocket = Cut(Box(-20, -20, -10, 20, 20, 30), Upright(10, 40, 0, 0, 0));
        Shape held = Fused(Fused(pocket, Box(-15, -1, high + ball - 1, 15, 1, 28)), Primitives.Sphere(ball, new Frame3D(new Point3D(0, 0, high), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape);
        Edge foot = held.AllEdges().Single(static e => e.ToCurve().TryGetCircle(out Circle3D c) && Math.Abs(c.Radius - 10) < 1e-9 && Math.Abs(c.Origin.Z) < 1e-9);
        Built(held, Volume(held) + 2 * Math.PI * (10 * Area * r * r - Moment * r * r * r), held.Fillet([foot], r, Curved));
    }

    /// <summary>Two flat faces 0.01 or 0.02 degrees from one plane: neither section is built, and both say so.</summary>
    [Theory]
    [InlineData(0.01)]
    [InlineData(0.02)]
    public void Faces_all_but_in_one_plane_are_refused_by_either_section(double degrees)
    {
        // Each slope by half the angle
        double top = 30 + 40 * Math.Tan(degrees * Math.PI / 360);
        Shape roof = Prism(20, (0, 0), (80, 0), (80, 30), (40, top), (0, 30));
        Edge ridge = EdgeAt(roof, new Point3D(40, top, 10));
        Assert.True(roof.Fillet([ridge], 2).IsFailure);
        Assert.True(roof.Fillet([ridge], 2, Curved).IsFailure);
    }

    /// <summary>A loose tube beside a boss, its flat foot 0.5 above the plate and its bore 0.5 clear of the round.</summary>
    [Fact]
    public void A_loose_tube_beside_the_round_may_stay()
    {
        Shape body = Turned((0, -5), (30, -5), (30, 0), (10, 0), (10, 20), (0, 20));
        Shape both = Compound.Create([body, Turned((12.5, 0.5), (14, 0.5), (14, 4), (12.5, 4))]);
        Edge foot = both.AllEdges().Single(static e => e.AllVertices().Length == 1 && Math.Abs(e.AllVertices()[0].Point.Z) < 1e-9 && Math.Abs(double.Hypot(e.AllVertices()[0].Point.X, e.AllVertices()[0].Point.Y) - 10) < 1e-9);
        Built(both, Volume(both) + 2 * Math.PI * (10 * Area * 4 + Moment * 8), both.Fillet([foot], 2, Curved));
    }

    private static Shape BarByABracket(double nearest)
    {
        Vector3D outward = new(Half, 0, Half), along = new(-Half, 0, Half);
        return Compound.Create([Prism2(), Face.FromWire(Ridged(new Point3D(5, 2, 5) + outward * 4 - along * 1.5, along * 3, outward * ((nearest - 4) * 1.5), 0.4871, 0.0004, outward * 2)).Value.Extrude(new Vector3D(0, 16, 0)).Value.Shape]);
    }

    // An outline in the plane of x and z, turned all the way about z
    private static Shape Turned(params (double X, double Z)[] corners) => Turned(Wire.Polygon([.. corners.Select(static c => new Point3D(c.X, 0, c.Z))], closed: true).Value);

    private static Shape Turned(Wire outline) => Face.FromWire(outline).Value.Revolve(new Axis3D(Point3D.Origin, Direction3D.UnitZ)).Value.Shape;

    // A parallelogram but for a ridge on its spline side: a cubic, straight but for one pole, at the middle of knots drawn together there. The ridge stands two
    // thirds of the way to the pole, and is four spans wide
    private static Wire Ridged(Point3D from, Vector3D along, Vector3D ridge, double middle, double span, Vector3D across)
    {
        double[] knots = [0, middle - 2 * span, middle - span, middle, middle + span, middle + 2 * span, 1];
        int[] times = [4, 1, 1, 1, 1, 1, 4];
        double[] flat = [.. knots.SelectMany((k, i) => Enumerable.Repeat(k, times[i]))];
        Point3D[] poles = [.. Enumerable.Range(0, flat.Length - 4).Select(i => (flat[i + 1] + flat[i + 2] + flat[i + 3]) / 3).Select(at => from + along * at + (Math.Abs(at - middle) < span / 4 ? ridge : default))];
        Point3D to = from + along;
        return Wire.FromEdges([Edge.FromCurve(new BSplineCurve3D(poles, knots, times, 3)).Value, Edge.Line(to, to + across).Value, Edge.Line(to + across, from + across).Value, Edge.Line(from + across, from).Value]).Value;
    }

    /// <summary>A loose pin on the axis of a boss's root, 7 clear of the space filled, where every point of the pin's side is as near as every other.</summary>
    [Fact]
    public void A_loose_pin_on_the_axis_of_the_round_may_stay()
    {
        Shape body = Cut(Fused(Box(-30, -30, 0, 30, 30, 5), Upright(10, 20, 0, 0, 5)), Upright(4, 40, 0, 0, -5));
        Shape both = Compound.Create([body.AllSolids()[0], Upright(3, 40, 0, 0, -5)]);
        Edge foot = both.AllEdges().Single(static e => e.AllVertices().Length == 1 && Math.Abs(e.AllVertices()[0].Point.Z - 5) < 1e-9 && Math.Abs(double.Hypot(e.AllVertices()[0].Point.X, e.AllVertices()[0].Point.Y) - 10) < 1e-9);
        Built(both, Volume(both) + 2 * Math.PI * (10 * Area * 4 + Moment * 8), both.Fillet([foot], 2, Curved));
    }

    /// <summary>A corner that ends at the rim of a rounded opening: the circular round is carried on to the rim and ends in a face of its own there (decision 88715), which this one doesn't read.</summary>
    [Fact]
    public void A_corner_at_the_mouth_of_a_pocket_in_a_rounded_block_is_refused()
    {
        Shape block = Box(0, 0, 0, 40, 34, 30);
        block = Cut(block.Fillet(block.AllEdges(), 5).Value.Shape, Box(5, 5, 10, 35, 29, 40));
        Edge corner = EdgeAt(block, new Point3D(5, 5, 20));
        Assert.True(block.Fillet([corner], 2).IsSuccess);
        Refused(block.Fillet([corner], 2, Curved), "that is no asked edge's round");
    }

    /// <summary>
    /// A void whose skin is a ball of rational splines, 1e-7 into the space through one of its faces and touching no edge. The kernel's search gave such a ball in a bore's
    /// wall as 1.8e-4 clear, with a warning and a bound of 0, so no distance is taken without its proof.
    /// </summary>
    [Theory]
    [InlineData(1e-4)]
    [InlineData(1e-7)]
    [InlineData(-1)]
    public void A_ball_of_splines_that_only_just_pokes_into_the_space_is_refused(double into)
    {
        const double Section = 2.5625283;
        double at = (Section + 1 - into) * Half;
        Shape part = Cut(Box(0, 0, 0, 40, 30, 20), SplineBall(new Point3D(20, at, 20 - at), new Direction3D(1, 0.2, 0.3), 1));
        Result<ShapeWithHistory<Shape>> result = part.Fillet([EdgeAt(part, new Point3D(2, 0, 20))], 6, Curved);
        if (into < 0)
        {
            Built(part, Volume(part) - Area * 36 * 40, result);
        }
        else
        {
            Refused(result, "in or near the space");
        }
    }

    // A ball less a cap at either end, its round face an exact rational B-spline surface
    private static Shape SplineBall(Point3D centre, Direction3D axis, double r)
    {
        (double X, double Y, double W)[] ring = [(1, 0, 1), (1, 1, Half), (0, 1, 1), (-1, 1, Half), (-1, 0, 1), (-1, -1, Half), (0, -1, 1), (1, -1, Half), (1, 0, 1)];
        (double A, double Z, double W)[] arc = [(0, -1, 1), (1, -1, Half), (1, 0, 1), (1, 1, Half), (0, 1, 1)];
        Vector3D z = new(axis), x = z.Cross(new Vector3D(0, 0, 1)), y;
        x /= x.Magnitude;
        y = z.Cross(x);
        Point3D[] poles = [.. ring.SelectMany(q => arc.Select(p => centre + x * (r * p.A * q.X) + y * (r * p.A * q.Y) + z * (r * p.Z)))];
        double[] weights = [.. ring.SelectMany(q => arc.Select(p => q.W * p.W))];
        var surface = new BSplineSurface(new Grid<Point3D>(poles, 9, 5), [0, 1, 2, 3, 4], [0, 1, 2], [3, 2, 2, 2, 3], [3, 2, 3], 2, 2, false, false, new Grid<double>(weights, 9, 5));
        Assert.Equal(r, surface.Evaluate(0.3, 0.7).DistanceTo(centre), 1e-12);
        Face skin = Face.FromSurface(surface, (new Interval(0, 4), new Interval(0.1, 1.9))).Value;
        Edge[] rims = [.. skin.AllEdges().Where(static e => e.AllVertices().Length == 1)];
        Assert.Equal(2, rims.Length);
        Shape sewn = HealingOperations.Sew([skin, .. rims.Select(static e => (Shape)Face.FromWire(Wire.FromEdges([e]).Value).Value)]).Value.Shape;
        Solid ball = Solid.FromShells([sewn.AllShells().Single()]).Value;
        Assert.True(ball.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }).Value > 4);
        return ball;
    }

    /// <summary>What is far from the space of an arc's round, where the search for the nearest point can't be shown to have ended (every line of the space is as far from the axis as every other).</summary>
    [Theory]
    [InlineData(0.5)]
    [InlineData(3)]
    public void What_is_far_from_an_arcs_round_is_no_hindrance(double radius)
    {
        double Taken(double angle) => angle * (10 * Area * radius * radius - Moment * radius * radius * radius);
        Shape quarter = BooleanOperations.Intersect(Upright(10, 5, 0, 0, 0), Box(0, 0, -1, 20, 20, 6)).Value.Shape;
        Built(quarter, 125 * Math.PI - Taken(Math.PI / 2), quarter.Fillet([EdgeAt(quarter, new Point3D(10 * Half, 10 * Half, 5))], radius, Curved));
        Shape drilled = Cut(Cut(Upright(10, 20, 0, 0, 0), Box(-20, -20, -1, 20, 0, 21)), Cylinder(0.2, 4, new Point3D(5, -1, 14), Direction3D.UnitY, Direction3D.UnitX));
        Built(drilled, Volume(drilled) - Taken(Math.PI), drilled.Fillet([EdgeAt(drilled, new Point3D(0, 10, 20))], radius, Curved));
    }

    /// <summary>A corner that runs into a leaning slab. The space is taken to the furthest of the slanted end, so where that passes the slab's far side it is refused, saying "in or near".</summary>
    [Fact]
    public void An_edge_into_a_leaning_slab()
    {
        Shape Leaning(double thick) => Fused(Fused(Prism(5, (0, 0), (35, 0), (65, 30), (0, 30)), Prism(30, (0, 0), (35, 0), (40, 5), (0, 5))),
            Prism(30, (35, 0), (35 + thick, 0), (65 + thick, 30), (65, 30))).Simplify().Value.Shape;
        void Builds(double thick, double radius)
        {
            Shape part = Leaning(thick);
            Built(part, Volume(part) + 40 * radius * radius * Area + radius * radius * radius * Moment, part.Fillet([EdgeAt(part, new Point3D(5, 5, 5))], radius, Curved));
        }
        Builds(2, 1);
        Builds(6, 3);
        Shape thin = Leaning(2);
        Assert.Contains("in or near", thin.Fillet([EdgeAt(thin, new Point3D(5, 5, 5))], 3, Curved).Error!.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void Its_history_names_the_round_and_a_circular_fillet_is_as_it_was()
    {
        (Shape shape, Point3D at, double radius, _) = Case("box edge");
        Edge edge = EdgeAt(shape, at);
        ShapeWithHistory<Shape> made = shape.Fillet([edge], radius, Curved).Value;
        Shape round = Assert.Single(made.History.Generated(edge), static s => s.Type == ShapeKind.Face);
        Assert.Contains(made.Shape.AllFaces(), f => f.IsSame(round));
        Assert.True(made.History.IsRemoved(edge));
        foreach (Face face in shape.AllFaces())
        {
            Assert.True(made.History.Modified(face).Count == 1 || made.Shape.AllFaces().Any(f => f.IsSame(face)));
        }
        Assert.DoesNotContain(shape.Fillet([edge], radius, new FilletOptions { Section = FilletSection.Circular }).Diagnostics, static d => d.Code == FilletDiagnostics.RoundMeasured);
    }
}
