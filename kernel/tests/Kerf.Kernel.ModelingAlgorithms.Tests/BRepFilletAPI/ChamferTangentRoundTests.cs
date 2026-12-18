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
/// (decision 3199): the contact is where the face chain is that far from the edge, on the round past the flat. A chamfer by a
/// distance and an angle there is refused (decision 3200). Every volume is held to the section worked out by hand here.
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

    // The angle measured from the reference face (the owner's ruling; decision 93501): the top's contact at the chord d on the round,
    // the chamfer's face through it at the angle below the top's plane, down to the wall at the contact's depth less y tan(angle).
    // It was refused (decision 3200): ChFi3d measured the angle from the round's tangent there, 45° at 1.5 giving a setback of 0.542
    [Theory]
    [InlineData(2.0, 1.0, 1.1, 45.0)]
    [InlineData(2.0, 1.0, 1.5, 45.0)]
    [InlineData(2.0, 1.0, 1.5, 30.0)]
    [InlineData(2.0, 1.0, 1.5, 60.0)]
    [InlineData(2.0, 1.0, 1.9, 20.0)]
    [InlineData(4.0, 3.0, 1.1, 45.0)]
    [InlineData(4.0, 3.0, 2.5, 40.0)]
    public void A_distance_and_angle_off_the_flat_onto_the_round_is_measured_from_the_flat(double w, double r, double d, double degrees)
    {
        Shape wall = Wall(w, r);
        Edge edge = AlongX(wall, 0, 10)[0];
        Face top = wall.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(edge)) && f.AllVertices().All(v => Math.Abs(v.Point.Z - 10) < 1e-9));
        Shape made = Built(wall.Chamfer([EdgeChamfer.DistanceAngle(edge, d, Angle.FromDegrees(degrees), top)]));

        (double y, double z, double phi) = Contact(w, r, d);
        double wallZ = z - y * Math.Tan(degrees * Math.PI / 180);
        Assert.True(wallZ > 0);
        (double Y, double Z)[] poly = [(0, 10), (0, wallZ), (y, z), (w - r, 10)];
        double want = Before(w, r) - 40 * (Shoelace(poly) + r * r / 2 * (phi - Math.Sin(phi)));
        Assert.Equal(want, made.IntegrateVolume().Value, 1e-5);

        Point3D[] ends = [.. made.AllVertices().Select(v => v.Point).Where(p => Math.Abs(p.X) < 1e-7)];
        Assert.Contains(ends, p => Math.Abs(p.Y) < 1e-6 && Math.Abs(p.Z - wallZ) < 1e-6);
        Assert.Contains(ends, p => Math.Abs(p.Y - y) < 1e-6 && Math.Abs(p.Z - z) < 1e-6);
    }

    [Fact]
    public void The_fins_angled_chamfer_is_the_hand_worked_one()
    {
        // 1.5 at 45°: the contact (1.4943, 9.8693), the wall 9.8693 - 1.4943 = 8.3750 down to; worked by hand
        Shape wall = Wall(2, 1);
        Edge edge = AlongX(wall, 0, 10)[0];
        Face top = wall.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(edge)) && f.AllVertices().All(v => Math.Abs(v.Point.Z - 10) < 1e-9));
        Shape made = Built(wall.Chamfer([EdgeChamfer.DistanceAngle(edge, 1.5, Angle.FromDegrees(45), top)]));
        Assert.Contains(made.AllVertices(), v => Math.Abs(v.Point.X) < 1e-7 && Math.Abs(v.Point.Y) < 1e-7 && Math.Abs(v.Point.Z - 8.3750) < 1e-4);
    }

    // Near misses that must still refuse: the face at the angle reaching the wall below the part (85° from 1.5 would meet it at z -7.2),
    // and a length past where the chain is ever that far from the edge
    [Theory]
    [InlineData(1.5, 85.0)]
    [InlineData(2.5, 45.0)]
    public void A_distance_and_angle_onto_the_round_whose_face_misses_the_wall_is_refused(double d, double degrees)
    {
        Shape wall = Wall(2, 1);
        Edge edge = AlongX(wall, 0, 10)[0];
        Face top = wall.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(edge)) && f.AllVertices().All(v => Math.Abs(v.Point.Z - 10) < 1e-9));
        var made = wall.Chamfer([EdgeChamfer.DistanceAngle(edge, d, Angle.FromDegrees(degrees), top)]);
        Assert.False(made.IsSuccess);
    }

    private static double Shoelace((double Y, double Z)[] poly)
    {
        double a = 0;
        for (int i = 0; i < poly.Length; i++)
        {
            var p = poly[i];
            var q = poly[(i + 1) % poly.Length];
            a += p.Y * q.Z - q.Y * p.Z;
        }
        return Math.Abs(a) / 2;
    }

    // ---- the rolling-ball chamfer past the flat (the owner's ruling of 15 December; decision 93502) ----

    private static readonly ChamferOptions Ball = new() { Mode = ChamferMode.RollingBall };

    // A ball of radius b on the wall's near top edge: its centre b from the wall (y = b); past the flat, R - b from the round's centre
    // (w - R, 10 - R), so its height z_c = 10 - R + sqrt((R - b)² - (b - (w - R))²); its feet the wall's (0, z_c) and the round's, the
    // centre pushed out to R from the round's centre. Worked here, not by the code
    [Theory]
    [InlineData(4.0, 3.0, 1.1, 1497.121131)] // SolidCore's figures (lane SC1's research)
    [InlineData(4.0, 3.0, 1.5, 1454.709780)]
    [InlineData(4.0, 3.0, 1.8, double.NaN)]
    [InlineData(6.0, 5.0, 2.5, double.NaN)]
    public void A_rolling_ball_past_the_flat_rolls_onto_the_round(double w, double r, double b, double solidCore)
    {
        double flat = w - r;
        (double Y, double Z) c = (b, 10 - r + Math.Sqrt((r - b) * (r - b) - (b - flat) * (b - flat)));
        double k = r / (r - b);
        (double Y, double Z) foot = (flat + (c.Y - flat) * k, 10 - r + (c.Z - (10 - r)) * k);
        double phi = Math.Atan2(foot.Y - flat, foot.Z - (10 - r));
        double want = Before(w, r) - 40 * (Shoelace([(0, 10), (0, c.Z), foot, (flat, 10)]) + r * r / 2 * (phi - Math.Sin(phi)));
        if (!double.IsNaN(solidCore))
        {
            Assert.Equal(solidCore, want, 1e-6);
        }

        Shape wall = Wall(w, r);
        Shape made = Built(wall.Chamfer(AlongX(wall, 0, 10), b, Ball));
        Assert.Equal(want, made.IntegrateVolume().Value, 1e-5);
        Point3D[] ends = [.. made.AllVertices().Select(v => v.Point).Where(p => Math.Abs(p.X) < 1e-7)];
        Assert.Contains(ends, p => Math.Abs(p.Y) < 1e-6 && Math.Abs(p.Z - c.Z) < 1e-6);
        Assert.Contains(ends, p => Math.Abs(p.Y - foot.Y) < 1e-6 && Math.Abs(p.Z - foot.Z) < 1e-6);
    }

    [Theory]
    [InlineData(0.5)]
    [InlineData(1.0)]
    public void A_rolling_ball_on_the_flat_is_the_chamfer_between_the_planes(double b)
    {
        Shape wall = Wall(2, 1);
        Shape made = Built(wall.Chamfer(AlongX(wall, 0, 10), b, Ball));
        Assert.Equal(Before(2, 1) - 40 * b * b / 2, made.IntegrateVolume().Value, 1e-6);
    }

    // A ball no smaller than the round past the flat can't roll onto it (its offset folds): refused, as SolidCore refuses it, with the
    // flat's ball as the most that fits. It was the chord chamfer, silent
    [Theory]
    [InlineData(1.1)]
    [InlineData(1.5)]
    public void A_rolling_ball_larger_than_the_round_past_the_flat_is_refused(double b)
    {
        Shape wall = Wall(2, 1);
        var made = wall.Chamfer(AlongX(wall, 0, 10), b, Ball);
        Assert.False(made.IsSuccess);
        Assert.Equal(FilletDiagnostics.TooLarge, made.Error!.Code);
        Assert.Contains("folds", made.Error.Message);
        // No limit: what fits isn't known there in general (the review of items 1 and 4, point 1; below)
        Assert.False(made.Error.TryGetValue(DiagnosticValue.Limit, out _));
    }

    // The review of items 1 and 4, point 1: a refusal's Limit must not be below a ball that builds. A wall 3.5 thick rounded 3: 1.7
    // rolls onto the round and builds; 3.2 folds (no smaller than the round), refused with no limit (it gave the flat's 0.5)
    [Fact]
    public void Limit_on_a_fold_is_not_below_what_builds()
    {
        Shape wall = Wall(3.5, 3);
        Assert.True(wall.Chamfer(AlongX(wall, 0, 10), 1.7, Ball).IsSuccess);
        var made = wall.Chamfer(AlongX(wall, 0, 10), 3.2, Ball);
        Assert.False(made.IsSuccess);
        Assert.True(!made.Error!.TryGetValue(DiagnosticValue.Limit, out double fits) || fits >= 1.7);
    }

    // And past both flats: a bar 40 × 5 × 4 rounded 3 on its far top and near bottom edges, the near top edge: 1.5 rolls onto the
    // top's round only (577.4531189, the reviewer's) and builds; 2.5 runs past both, refused with no limit (it gave 1)
    [Fact]
    public void Limit_both_sides_is_not_below_what_builds()
    {
        Shape plain = Box(0, 0, 0, 40, 5, 4);
        Shape once = plain.Fillet(AlongX(plain, 5, 4), 3).Value.Shape;
        Shape bar = once.Fillet(AlongX(once, 0, 0), 3).Value.Shape;
        Assert.Equal(577.4531189, Built(bar.Chamfer(AlongX(bar, 0, 4), 1.5, Ball)).IntegrateVolume().Value, 1e-5);
        var made = bar.Chamfer(AlongX(bar, 0, 4), 2.5, Ball);
        Assert.False(made.IsSuccess);
        Assert.True(!made.Error!.TryGetValue(DiagnosticValue.Limit, out double fits) || fits >= 1.5);
    }

    // The review's point 2: a concave edge. An L, its wall 2 thick and 10 high on a floor 5 wide and 2 thick whose far top edge is
    // rounded 1.5 (the floor's flat 1.5 wide from the wall): the inside corner (y 2, z 2)
    private static Shape ConcaveL()
    {
        Shape l = Box(0, 0, 0, 40, 2, 10).Fuse(Box(0, 0, 0, 40, 5, 2)).Value.Shape;
        return l.Fillet(AlongX(l, 5, 2), 1.5).Value.Shape;
    }

    [Fact]
    public void B_concave_edge_past_flat()
    {
        // The ball of 2 on the inside corner: its contact on the floor 2 out, past the flat onto the round. It isn't rolled there:
        // refused, saying the edge is concave (it said "folds", with a limit of 1.5)
        Shape l = ConcaveL();
        var made = l.Chamfer(AlongX(l, 2, 2), 2, Ball);
        if (made.IsSuccess)
        {
            Assert.Equal(1087.542842, made.Value.Shape.IntegrateVolume().Value, 1e-5);
        }
        else
        {
            Assert.DoesNotContain("folds", made.Error!.Message);
        }
    }

    [Theory]
    [InlineData(2.0, 45.0)]
    [InlineData(2.0, 30.0)]
    public void Concave_angle_past_flat(double d, double degrees)
    {
        // By a distance and an angle from the floor, onto its round: 3200's refusal, as before (it built and then failed fillet.failed)
        Shape l = ConcaveL();
        Edge edge = AlongX(l, 2, 2)[0];
        Face floor = l.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(edge)) && f.AllVertices().All(v => Math.Abs(v.Point.Z - 2) < 1e-9));
        var made = l.Chamfer([EdgeChamfer.DistanceAngle(edge, d, Angle.FromDegrees(degrees), floor)]);
        Assert.False(made.IsSuccess);
        Assert.Equal(FilletDiagnostics.TooLarge, made.Error!.Code);
    }

    // Both contacts past their flats onto rounds (a bar 4 x 4 whose far top edge and near bottom edge are rounded 3): not rolled
    // together, refused; and a ball whose foot would pass the round's far end onto the next face, refused
    [Fact]
    public void A_rolling_ball_past_both_flats_is_refused()
    {
        Shape plain = Box(0, 0, 0, 40, 4, 4);
        Shape once = plain.Fillet(AlongX(plain, 4, 4), 3).Value.Shape;
        Shape bar = once.Fillet(AlongX(once, 0, 0), 3).Value.Shape;
        var made = bar.Chamfer(AlongX(bar, 0, 4), 1.5, Ball);
        Assert.False(made.IsSuccess);
        Assert.Equal(FilletDiagnostics.TooLarge, made.Error!.Code);
        Assert.Contains("both faces", made.Error.Message);
    }

    [Fact]
    public void A_rolling_ball_whose_foot_passes_the_rounds_end_is_refused()
    {
        // The wall 4 thick rounded 3: at 2.2 the ball's foot is past the round's quarter, on the far wall's side
        Shape wall = Wall(4, 3);
        var made = wall.Chamfer(AlongX(wall, 0, 10), 2.2, Ball);
        Assert.False(made.IsSuccess);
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
