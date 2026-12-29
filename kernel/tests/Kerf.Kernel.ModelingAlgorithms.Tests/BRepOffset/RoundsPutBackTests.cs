// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Booleans;
using Kerf.Features;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepOffset;

public class RoundsPutBackTests
{
    private static double Volume(Shape s) => s.IntegrateVolume(new MassOptions { Tolerance = 1e-10 }).Value;

    // A block with rounded edges, and one or two of its sides moved: the rounds beside them are taken off and put back. Only those come back: where
    // the top's four edges are rounded, the fillet carried the round put back on down the two sharp uprights at that side (84.98 of 76,834 too little,
    // valid, with only offset.unverified said; found on a second machine at ab4ad50cb). Refused there; the uprights alone rounded move right
    [Theory]
    [InlineData(70, 50, 23, 3, -2, "top", false)]
    [InlineData(75, 50, 28, 2, 1, "top", false)]
    [InlineData(65, 40, 14, 3, 2, "top", false)]
    [InlineData(70, 50, 23, 3, -2, "top", true)]
    [InlineData(70, 50, 23, 3, -2, "uprights", false)]
    [InlineData(75, 50, 28, 2, 1, "uprights", true)]
    [InlineData(65, 40, 14, 3, 2, "all", false)]
    public void A_rounded_blocks_side_moves_and_only_its_own_rounds_come_back(double a, double b, double h, double r, double by, string rounded, bool two)
    {
        Shape Block(double x, double y)
        {
            Shape box = Solid.Box(x, y, h).Value.Shape;
            return box.Fillet([.. box.AllEdges().Where(e => (e.AllVertices()[0].Point.Z, e.AllVertices()[1].Point.Z) is var (low, high)
                && (rounded == "all" || (rounded == "top" ? Math.Min(low, high) > h - 1e-9 : Math.Abs(low - high) > 1e-9)))], r).Value.Shape;
        }
        Shape part = Block(a, b);
        double far = part.AllVertices().Max(static v => v.Point.Y), wide = part.AllVertices().Max(static v => v.Point.X);
        Face[] sides = [.. part.AllFaces().Where(f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane
            && (f.AllVertices().All(v => Math.Abs(v.Point.Y - far) < 1e-6) || two && f.AllVertices().All(v => Math.Abs(v.Point.X - wide) < 1e-6)))];

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces(sides, by);

        if (rounded == "uprights")
        {
            Assert.True(made.IsSuccess, made.IsFailure ? made.Error!.Message : "");
        }
        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - Volume(Block(two ? a + by : a, b + by))) < 0.001,
            made.IsFailure ? "" : $"{Volume(made.Value.Shape)} for {Volume(Block(two ? a + by : a, b + by))}");
    }

    // A block notched in one end, its top edges rounded, and the top moved: the end is two faces in one plane, and the round of one of them came back
    // twice over and the other's not at all, with nothing said (at ab4ad50cb). Refused, unless both come back
    [Theory]
    [InlineData(-3, 12, 2, false)]
    [InlineData(-3, 12, -2, false)]
    [InlineData(-1, 20, 2, true)]
    [InlineData(-1, 20, -2, true)]
    public void A_notched_blocks_top_moves_and_the_rounds_of_both_halves_of_its_end_come_back(double notch, double half, double by, bool bottom)
    {
        Shape Block(double h)
        {
            Shape box = Solid.Box(new Point3D(0, -half, 0), new Point3D(26, half, h)).Value.Shape.Cut(
                Solid.Box(new Point3D(21, notch, -9), new Point3D(60, notch + 6, 60)).Value.Shape).Value.Shape.AllSolids().Single();
            bool Outer(Point3D p, Point3D q) => (p.X < 1e-6 && q.X < 1e-6) || (p.X > 26 - 1e-6 && q.X > 26 - 1e-6) || (Math.Abs(p.Y) > half - 1e-6 && Math.Abs(p.Y - q.Y) < 1e-6);
            return box.Fillet([.. box.AllEdges().Where(e => (e.AllVertices()[0].Point, e.AllVertices()[1].Point) is var (p, q) && Outer(p, q)
                && ((p.Z > h - 1e-6 && q.Z > h - 1e-6) || (bottom && p.Z < 1e-6 && q.Z < 1e-6)))], 1.5).Value.Shape;
        }
        Shape part = Block(14);

        Result<ShapeWithHistory<Shape>> made = part.OffsetFaces([.. part.AllFaces().Where(static f => f.AllVertices().All(static v => Math.Abs(v.Point.Z - 14) < 1e-6))], by);

        Assert.True(made.IsFailure || Math.Abs(Volume(made.Value.Shape) - Volume(Block(14 + by))) < 0.001, made.IsFailure ? "" : $"{Volume(made.Value.Shape)} for {Volume(Block(14 + by))}");
    }
}
