// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// Chamfers and fillets whose contact touches, or runs a little past, a hole that cuts into a boss's foot: the hole and the boss are one feature, neither
/// a solid added nor one cut, and a right chamfer was refused as if the boss were in its way (decision 89608). The volume taken is a sum over the
/// strip's circles, the blend's depth there times what of the circle isn't over a hole.
/// </summary>
public class BlendTouchesHoleTests
{
    private const double Tau = 2 * Math.PI;

    private static Shape Rod(double x, double y, double radius, double from, double to) =>
        Solid.Cylinder(radius, to - from, new Frame3D(new Point3D(x, y, from), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;

    private static Shape Only(Shape shape) => Assert.Single(shape.AllSolids());

    // A flange with a hub and bolt holes on a circle, each half a millimetre up into the hub too
    private static Shape Flange(double radius, double high, double hub, double tall, int bolts, double bolt, double circle, double bore = 0)
    {
        Shape part = Rod(0, 0, radius, 0, high).Fuse(Rod(0, 0, hub, high - 1, high + tall)).Value.Shape;
        if (bore > 0)
        {
            part = part.Cut(Rod(0, 0, bore, -1, high + tall + 1)).Value.Shape;
        }
        for (int i = 0; i < bolts; i++)
        {
            double at = Tau * i / bolts;
            part = part.Cut(Rod(circle * Math.Cos(at), circle * Math.Sin(at), bolt, -1, high + 0.5)).Value.Shape;
        }
        return Only(part);
    }

    private static Edge Rim(Shape part, double radius, double z) =>
        part.AllEdges().MinBy(e => e.Distance(ShapeFactory.VertexAt(new Point3D(radius * Math.Cos(0.7), radius * Math.Sin(0.7), z))).Value.Value);

    // What a blend of the rim takes. The holes may run into one another only nearer the middle than the strip
    private static double Taken(bool round, double size, double radius, int bolts, double bolt, double circle)
    {
        double[] ends = [.. new[] { radius - size, circle - bolt, circle + bolt, radius }.Where(r => r >= radius - size && r <= radius).Distinct().Order()];
        double sum = 0;
        const int n = 20_000;
        for (int i = 0; i + 1 < ends.Length; i++)
        {
            double wide = ends[i + 1] - ends[i];
            for (int k = 0; k < n; k++)
            {
                double t = Math.PI * (k + 0.5) / n, r = ends[i] + wide * (1 - Math.Cos(t)) / 2, u = r - (radius - size);
                double deep = round ? size - Math.Sqrt(size * size - u * u) : u;
                double cosine = (r * r + circle * circle - bolt * bolt) / (2 * r * circle);
                sum += deep * r * (Tau - (cosine < 1 ? 2 * bolts * Math.Acos(cosine) : 0)) * wide / 2 * Math.Sin(t) * Math.PI / n;
            }
        }
        return sum;
    }

    private static Result<ShapeWithHistory<Shape>> Blend(bool round, Shape part, Edge edge, double size) => round ? part.Fillet([edge], size) : part.Chamfer([edge], size);

    private static double Volume(Shape shape) => shape.IntegrateVolume(new MassOptions { Tolerance = 1e-11 }).Value;

    private static void Right(double taken, Shape part, Result<ShapeWithHistory<Shape>> made)
    {
        Assert.True(made.IsSuccess, made.IsSuccess ? "" : $"{made.Error!.Code}: {made.Error.Message}");
        Only(made.Value.Shape);
        Assert.Equal(taken, Volume(part) - Volume(made.Value.Shape), 1e-6 * taken);
    }

    private static Diagnostic Refused(Result<ShapeWithHistory<Shape>> made)
    {
        Assert.False(made.IsSuccess);
        return Assert.Single(made.Diagnostics, static d => d.Code == FilletDiagnostics.ReachesFeature);
    }

    // 109.56304: short of the holes by a hair, touching them, and a hair past. A length of 1.5 ends 4.5 + 10 from the middle
    [Theory]
    [InlineData(1e-4)]
    [InlineData(0)]
    [InlineData(-1e-8)]
    [InlineData(-1e-7)]
    [InlineData(-1e-6)]
    [InlineData(-1e-5)]
    [InlineData(-1e-4)]
    [InlineData(-1e-3)]
    public void A_flanges_chamfer_may_touch_bolt_holes_that_cut_into_its_hub(double clear)
    {
        Shape part = Flange(16, 10, 6, 10, 3, 4.5, 10 - clear);
        double taken = Taken(false, 1.5, 16, 3, 4.5, 10 - clear);
        Assert.Equal(109.56304, taken, 1e-4);
        Right(taken, part, Blend(false, part, Rim(part, 16, 10), 1.5));
    }

    // 1204.27718: six holes that run into one another and the hub's bore, the chamfer as deep as the flange is thick, from below
    [Theory]
    [InlineData(1e-4)]
    [InlineData(1e-7)]
    [InlineData(0)]
    [InlineData(-1e-7)]
    [InlineData(-1e-5)]
    [InlineData(-1e-3)]
    public void A_flanges_chamfer_may_use_up_its_edge_and_touch_the_holes(double clear)
    {
        Shape part = Flange(17, 5, 10, 20, 6, 4.5, 7.5 - clear, bore: 5.5);
        double taken = Taken(false, 5, 17, 6, 4.5, 7.5 - clear);
        Assert.Equal(1204.27718, taken, 1e-4);
        Right(taken, part, Blend(false, part, Rim(part, 17, 0), 5));
    }

    // The same with a round, which was right
    [Theory]
    [InlineData(1e-4)]
    [InlineData(0)]
    [InlineData(-0.01)]
    [InlineData(-0.5)]
    public void A_flanges_round_may_touch_the_holes_too(double clear)
    {
        Shape part = Flange(16, 10, 6, 10, 3, 4.5, 10 - clear);
        Right(Taken(true, 1.5, 16, 3, 4.5, 10 - clear), part, Blend(true, part, Rim(part, 16, 10), 1.5));
    }

    // A boss bored through or cut by a hole on its far side, its foot in the blend: still refused, and still said to stand there
    [Theory]
    [InlineData(true, 0.01)]
    [InlineData(true, 0.5)]
    [InlineData(false, 0.01)]
    [InlineData(false, 0.5)]
    public void A_boss_with_a_hole_in_it_still_stops_a_blend_that_reaches_its_foot(bool bored, double past)
    {
        double at = 11 + past;
        Shape part = Only(Rod(0, 0, 16, 0, 10).Fuse(Rod(at, 0, 3, 9, 16)).Value.Shape.Cut(bored ? Rod(at, 0, 1.5, -1, 17) : Rod(at - 3, 0, 2, -1, 10.5)).Value.Shape);
        Diagnostic said = Refused(Blend(false, part, Rim(part, 16, 10), 2));
        Assert.Contains("standing on it", said.Message, StringComparison.Ordinal);
        Assert.True(said.TryGetValue(DiagnosticValue.Limit, out double limit));
        Assert.Equal(2 - past, limit, 1e-9);
    }

    private static Shape Box(double x0, double y0, double z0, double x1, double y1, double z1) => Solid.Box(new Point3D(x0, y0, z0), new Point3D(x1, y1, z1)).Value.Shape;

    private static Shape Fused(Shape part, params Shape[] others) => others.Aggregate(part, static (p, q) => p.Fuse(q).Value.Shape);

    private static Shape Less(Shape part, params Shape[] others) => Only(others.Aggregate(part, static (p, q) => p.Cut(q).Value.Shape));

    private static Edge[] Rims(Shape part, bool four)
    {
        Point3D[] at = [new(9, 0, 10), new(9, 20, 10), new(0, 6, 10), new(30, 6, 10)];
        return [.. at.Take(four ? 4 : 1).Select(p => part.AllEdges().MinBy(e => e.Distance(ShapeFactory.VertexAt(p)).Value.Value))];
    }

    private static Result<ShapeWithHistory<Shape>> Blend(bool round, Shape part, Edge[] edges, double size) => round ? part.Fillet(edges, size) : part.Chamfer(edges, size);

    // A chamfer of the front edge of a block 40 long, but for a hole of radius 4 centred 5.5 from the edge that cuts into a boss
    [Theory]
    [InlineData(6, 80)]
    [InlineData(5.5, 79.7369361)]
    [InlineData(5, 78.5326435)]
    public void A_blocks_chamfer_is_cut_by_a_hole_that_cuts_into_a_boss(double middle, double taken)
    {
        Shape part = Less(Fused(Box(0, 0, 0, 40, 34, 10), Rod(20, middle + 8, 6, 9, 18)), Rod(20, middle, 4, -1, 10.5));
        Right(taken, part, Blend(false, part, Rims(part, false), 2));
    }

    // GitHub issue 219's block and pin, a hole in the pin's foot on every side of it, blind or through
    [Theory]
    [InlineData(0, 0)]
    [InlineData(0, 2)]
    [InlineData(90, 0)]
    [InlineData(180, 0)]
    [InlineData(180, 2)]
    [InlineData(240, 0)]
    public void Issue_219s_pin_with_a_hole_in_its_foot_isnt_lost(double turn, double deep)
    {
        double a = turn * Math.PI / 180;
        Shape part = Less(Fused(Box(0, 0, 0, 30, 20, 10), Rod(2.5, 11.3, 1, 9, 12)), Rod(2.5 + 1.1 * Math.Cos(a), 11.3 + 1.1 * Math.Sin(a), 0.6, deep > 0 ? 10 - deep : -1, 10.5));
        foreach (double size in new[] { 1.51, 1.7, 2, 3, 4 }.Where(s => turn != 180 || s > 1.66)) // where the hole takes the near side of the foot, the rest begins 1.659 in
        {
            Diagnostic said = Refused(Blend(false, part, Rims(part, true), size));
            Assert.Contains("standing on it", said.Message, StringComparison.Ordinal);
        }
    }

    // The hole nearer the edge than what it left of the pin's foot: it's the hole that is in the way, and the message says so and where
    [Fact]
    public void A_refusal_for_the_hole_names_the_hole()
    {
        Shape part = Less(Fused(Box(0, 0, 0, 30, 20, 10), Rod(2.5, 11.3, 1, 9, 12)), Rod(1.4, 11.3, 0.6, -1, 10.5));
        Diagnostic said = Refused(Blend(false, part, Rims(part, true), 1.6));
        Assert.Contains("the one sunk in it at (0.8, 11.3, 10) runs into what stands there", said.Message, StringComparison.Ordinal);
        Assert.DoesNotContain("standing", said.Message, StringComparison.Ordinal);
        Assert.True(said.TryGetValue(DiagnosticValue.Limit, out double limit));
        Assert.Equal(0.8, limit, 1e-9);
    }

    // Two bosses that one hole joins, the first beside the edge and the second clear of the blend
    [Theory]
    [InlineData(true)]
    [InlineData(false)]
    public void A_boss_joined_by_a_hole_to_one_that_is_clear_isnt_lost(bool four)
    {
        Shape part = Less(Fused(Box(0, 0, 0, 30, 20, 10), Rod(15, 3.5, 1.5, 9, 14), Rod(15, 9, 2, 9, 13)), Rod(15.2, 6, 1.5, -1, 10.5));
        Right(PlainTaken(four, 1.9), part, Blend(false, part, Rims(part, four), 1.9));
        Diagnostic said = Refused(Blend(false, part, Rims(part, true), 2.5));
        Assert.Contains("standing on it", said.Message, StringComparison.Ordinal);
    }

    // A bar over a hole that cuts right through its foot, so that it stands on two pieces: both clear, though the hole is chamfered, and one or both in the blend
    [Theory]
    [InlineData(false, 1.9, true)]
    [InlineData(false, 2.5, false)]
    [InlineData(true, 3.5, true)]
    [InlineData(true, 4.5, false)]
    public void A_bar_on_two_pieces_loses_neither(bool along, double size, bool right)
    {
        Shape part = along
            ? Less(Fused(Box(0, 0, 0, 30, 20, 10), Box(9, 4, 9, 21, 6, 13)), Rod(15, 5, 3, -1, 10.5))
            : Less(Fused(Box(0, 0, 0, 30, 20, 10), Box(14, 2, 9, 16, 12, 13)), Rod(15, 6.5, 1.7, -1, 10.5));
        Result<ShapeWithHistory<Shape>> made = Blend(false, part, Rims(part, !along || !right), size);
        if (right)
        {
            // Under the bar's hole along the edge: half the disc's chord times what is taken there
            Right(PlainTaken(!along, size) - (along ? OverHole(size, 5, 3) : 0), part, made);
        }
        else
        {
            Assert.Contains("standing on it", Refused(made).Message, StringComparison.Ordinal);
        }
    }

    private static double PlainTaken(bool four, double size) => four ? 2 * (30 + 20) * size * size / 2 - 4 * size * size * size / 3 : 30 * size * size / 2;

    // What a chamfer would take from over a hole of a radius whose middle is at a distance from the edge
    private static double OverHole(double size, double middle, double radius)
    {
        double sum = 0, from = middle - radius;
        const int n = 200_000;
        for (int i = 0; i < n; i++)
        {
            double t = Math.PI / 2 * (i + 0.5) / n, y = from + (size - from) * (1 - Math.Cos(t)), half = Math.Sqrt(Math.Max(0, radius * radius - (y - middle) * (y - middle)));
            sum += (size - y) * 2 * half * (size - from) * Math.Sin(t);
        }
        return size <= from ? 0 : sum * Math.PI / 2 / n;
    }
}
