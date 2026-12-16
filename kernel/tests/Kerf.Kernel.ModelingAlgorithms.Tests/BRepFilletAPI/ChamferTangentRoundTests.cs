// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Healing.Checks;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// A chamfer whose distance runs past a flat face's end onto a round tangent to it (lane FF round 6). The distance is a chord
/// (decision 90625): the contact is where the face chain is that far from the edge, on the round past the flat. A chamfer by a
/// distance and an angle there is refused (decision 90626). Every volume is held to the section worked out by hand here.
/// </summary>
public class ChamferTangentRoundTests
{
    private static Shape Box(double x, double y, double z, double l, double w, double h) =>
        Solid.Box(new Point3D(x, y, z), new Point3D(x + l, y + w, z + h)).Value.Shape;

    private static Edge[] AlongX(Shape s, double y, double z) =>
        [.. s.AllEdges().Where(e => e.AllVertices() is { Length: 2 } v && v.All(p => Math.Abs(p.Point.Y - y) < 1e-9 && Math.Abs(p.Point.Z - z) < 1e-9))];

    // A wall 40 long, w thick and 10 high whose far top edge (y w, z 10) is rounded r: its top is flat from y 0 to w - r
    private static Shape Wall(double w, double r)
    {
        Shape plain = Box(0, 0, 0, 40, w, 10);
        return plain.Fillet(AlongX(plain, w, 10), r).Value.Shape;
    }

    // The chord contact on the top chain at d from the edge (0, 10), on the section x = 0: on the flat, (d, 10); past it on the
    // round about (w - r, 10 - r), at its angle φ from the top, where (w - r + r sin φ)² + (r cos φ - r)² = d², by halving
    private static (double Y, double Z, double Phi) Contact(double w, double r, double d)
    {
        double flat = w - r;
        if (d <= flat)
        {
            return (d, 10, 0);
        }
        double lo = 0, hi = Math.PI / 2;
        for (int i = 0; i < 200; i++)
        {
            double phi = (lo + hi) / 2;
            double y = flat + r * Math.Sin(phi), z = r * Math.Cos(phi) - r;
            if (y * y + z * z < d * d)
            {
                lo = phi;
            }
            else
            {
                hi = phi;
            }
        }
        return (flat + r * Math.Sin(lo), 10 - r + r * Math.Cos(lo), lo);
    }

    // What the chamfer d on both sides takes of the section: the polygon edge, wall contact, top contact, the flat's end, less
    // nothing, plus the round's segment between the flat's end and the contact, r²/2 (φ - sin φ)
    private static double Removed(double w, double r, double d)
    {
        (double y, double z, double phi) = Contact(w, r, d);
        double flat = Math.Min(w - r, d);
        (double Y, double Z)[] poly = [(0, 10), (0, 10 - d), (y, z), (flat, 10)];
        double a = 0;
        for (int i = 0; i < poly.Length; i++)
        {
            var p = poly[i];
            var q = poly[(i + 1) % poly.Length];
            a += p.Y * q.Z - q.Y * p.Z;
        }
        return Math.Abs(a) / 2 + r * r / 2 * (phi - Math.Sin(phi));
    }

    private static double Before(double w, double r) => 40 * (10 * w - r * r * (1 - Math.PI / 4));

    private static Shape Built(Result<ShapeWithHistory<Shape>> made)
    {
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(new Analyzer(made.Value.Shape).IsValid());
        Assert.DoesNotContain(made.Diagnostics, d => d.Severity == Severity.Warning);
        return made.Value.Shape;
    }

    [Theory]
    [InlineData(2.0, 1.0, 0.9, 775.2159)]  // on the flat
    [InlineData(2.0, 1.0, 1.1, 767.1126)]  // past it, onto the round: the owner's fin
    [InlineData(2.0, 1.0, 1.5, 743.5184)]
    [InlineData(4.0, 3.0, 1.1, 1498.5089)] // a wider round, the same flat
    [InlineData(4.0, 3.0, 1.5, 1476.7835)]
    public void A_chamfers_distance_onto_a_tangent_round_is_a_chord(double w, double r, double d, double volume)
    {
        Shape wall = Wall(w, r);
        Assert.Equal(Before(w, r), wall.IntegrateVolume().Value, 1e-6);
        Shape made = Built(wall.Chamfer(AlongX(wall, 0, 10), d));
        double want = Before(w, r) - 40 * Removed(w, r, d);
        Assert.Equal(want, made.IntegrateVolume().Value, 1e-5);
        Assert.Equal(volume, want, 1e-4);

        // The contacts on the section x = 0: the wall's d down, the top's at the chord d from the edge
        (double y, double z, _) = Contact(w, r, d);
        Point3D[] ends = [.. made.AllVertices().Select(v => v.Point).Where(p => Math.Abs(p.X) < 1e-7)];
        Assert.Contains(ends, p => Math.Abs(p.Y) < 1e-6 && Math.Abs(p.Z - (10 - d)) < 1e-6);
        Assert.Contains(ends, p => Math.Abs(p.Y - y) < 1e-6 && Math.Abs(p.Z - z) < 1e-6);
        Assert.Equal(d, Math.Sqrt(y * y + (10 - z) * (10 - z)), 1e-9);
    }

    [Fact]
    public void The_fins_contacts_are_the_hand_worked_ones()
    {
        (double y1, double z1, _) = Contact(2, 1, 1.1);
        Assert.Equal(1.1000, y1, 1e-4);
        Assert.Equal(9.9950, z1, 1e-4);
        (double y2, double z2, _) = Contact(2, 1, 1.5);
        Assert.Equal(1.4943, y2, 1e-4);
        Assert.Equal(9.8693, z2, 1e-4);
    }

    [Theory]
    [InlineData(1.1)]
    [InlineData(1.5)]
    public void A_distance_and_angle_off_the_flat_onto_the_round_is_refused(double d)
    {
        // Its angle was measured from the round's tangent at the contact: 45° at 1.5 gave a setback of 0.542 down the wall, 25.7
        // mm³ over a 45° chamfer, without a word (decision 90626, placeholder)
        Shape wall = Wall(2, 1);
        Edge edge = AlongX(wall, 0, 10)[0];
        Face top = wall.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(edge)) && f.AllVertices().All(v => Math.Abs(v.Point.Z - 10) < 1e-9));
        var made = wall.Chamfer([EdgeChamfer.DistanceAngle(edge, d, Angle.FromDegrees(45), top)]);
        Assert.False(made.IsSuccess);
        Assert.Equal(FilletDiagnostics.TooLarge, made.Error!.Code);
        Assert.Contains("tangent", made.Error.Message);
        Assert.True(made.Error.TryGetValue(DiagnosticValue.Limit, out double width));
        Assert.Equal(1, width, 1e-5);
    }

    [Theory]
    [InlineData(0.9, 45.0)]
    [InlineData(0.9, 30.0)]
    [InlineData(0.5, 60.0)]
    public void A_distance_and_angle_on_the_flat_is_as_before(double d, double degrees)
    {
        // On the flat the angle is the flat's: the wall's setback is d tan(angle), the section a right triangle
        Shape wall = Wall(2, 1);
        Edge edge = AlongX(wall, 0, 10)[0];
        Face top = wall.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(edge)) && f.AllVertices().All(v => Math.Abs(v.Point.Z - 10) < 1e-9));
        Shape made = Built(wall.Chamfer([EdgeChamfer.DistanceAngle(edge, d, Angle.FromDegrees(degrees), top)]));
        Assert.Equal(Before(2, 1) - 40 * d * d * Math.Tan(degrees * Math.PI / 180) / 2, made.IntegrateVolume().Value, 1e-6);
    }

    // Review 4's S1: a whole circle, a tube 10 / 8 whose outer top rim is rounded 1, its inner top rim chamfered from the top, the
    // flat 1 wide: past it, refused (1.5 at 45° built with a setback of 0.542, silent); within it, the triangle turned (Pappus)
    [Theory]
    [InlineData(1.1)]
    [InlineData(1.5)]
    public void A_distance_and_angle_off_a_rings_flat_onto_its_round_is_refused(double d)
    {
        (Shape tube, Edge inner, Face top) = Tube();
        var made = tube.Chamfer([EdgeChamfer.DistanceAngle(inner, d, Angle.FromDegrees(45), top)]);
        Assert.False(made.IsSuccess);
        Assert.Equal(FilletDiagnostics.TooLarge, made.Error!.Code);
        Assert.True(made.Error.TryGetValue(DiagnosticValue.Limit, out double width));
        Assert.Equal(1, width, 1e-6);
    }

    [Fact]
    public void A_distance_and_angle_on_a_rings_flat_is_as_before()
    {
        (Shape tube, Edge inner, Face top) = Tube();
        Shape made = Built(tube.Chamfer([EdgeChamfer.DistanceAngle(inner, 0.9, Angle.FromDegrees(45), top)]));
        Assert.Equal(tube.IntegrateVolume().Value - 2 * Math.PI * (8 + 0.9 / 3) * 0.9 * 0.9 / 2, made.IntegrateVolume().Value, 1e-6);
    }

    private static (Shape Tube, Edge Inner, Face Top) Tube()
    {
        Shape plain = Solid.Cylinder(10, 10).Value.Shape.Cut(Solid.Cylinder(8, 12, new Frame3D(new Point3D(0, 0, -1), Direction3D.UnitZ)).Value.Shape).Value.Shape;
        Shape tube = plain.Fillet(Rim(plain, 10), 1).Value.Shape;
        Edge inner = Rim(tube, 8)[0];
        Face top = tube.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(inner)) && f.AllVertices().All(v => Math.Abs(v.Point.Z - 10) < 1e-9));
        return (tube, inner, top);
    }

    private static Edge[] Rim(Shape s, double r) =>
        [.. s.AllEdges().Where(e => new EdgeCurveAdaptor(e).GetType() == CurveKind.Circle && Math.Abs(new EdgeCurveAdaptor(e).Circle().Radius - r) < 1e-9
                                    && e.AllVertices().All(v => Math.Abs(v.Point.Z - 10) < 1e-9))];

    // Review 4's S1: the contact leaving between the points round 6 asked: the far top edge slanted in plan (2.5 to 2 wide) and
    // rounded 1, so the flat narrows to 2 - 1 / cos α at x 40 (tan α = 0.5 / 40). 1.06 at 45° built with a setback of 0.941, silent
    [Fact]
    public void A_distance_and_angle_leaving_the_flat_between_samples_is_refused()
    {
        (Shape fin, Edge edge, Face top) = SlantedFin();
        var made = fin.Chamfer([EdgeChamfer.DistanceAngle(edge, 1.06, Angle.FromDegrees(45), top)]);
        Assert.False(made.IsSuccess);
        Assert.Equal(FilletDiagnostics.TooLarge, made.Error!.Code);
        Assert.True(made.Error.TryGetValue(DiagnosticValue.Limit, out double width));
        Assert.Equal(2 - Math.Sqrt(1 + 0.5 / 40 * (0.5 / 40)), width, 1e-6);

        // And within it, the flat's angle
        Shape within = Built(fin.Chamfer([EdgeChamfer.DistanceAngle(edge, 0.95, Angle.FromDegrees(45), top)]));
        Assert.Equal(fin.IntegrateVolume().Value - 40 * 0.95 * 0.95 / 2, within.IntegrateVolume().Value, 1e-6);
    }

    private static (Shape Fin, Edge Edge, Face Top) SlantedFin()
    {
        Shape plain = ChamferConvexTests.Prism(10, (0, 0), (40, 0), (40, 2), (0, 2.5));
        Edge far = plain.AllEdges().First(e => e.AllVertices() is { Length: 2 } v && v.All(p => Math.Abs(p.Point.Z - 10) < 1e-9 && p.Point.Y > 1.5));
        Shape fin = plain.Fillet([far], 1).Value.Shape;
        Edge edge = AlongX(fin, 0, 10)[0];
        Face top = fin.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(edge)) && f.AllVertices().All(v => Math.Abs(v.Point.Z - 10) < 1e-9));
        return (fin, edge, top);
    }
}
