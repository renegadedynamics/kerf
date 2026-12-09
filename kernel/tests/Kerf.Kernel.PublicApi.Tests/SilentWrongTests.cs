// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// Results that were wrong without a word, found by the exactness audit and the loft-control spike (branch
/// fix/silent-wrongs): a closed loft that folds back on itself, and a 2D offset with a polyline in place of a tight bend.
/// </summary>
public class SilentWrongTests
{
    // A 9 by 9 square square to the circle of radius 30 about Z, at the given angle round it: its sides along Z and along
    // the radius
    private static Wire RingSquare(double degrees)
    {
        double t = degrees * Math.PI / 180, c = Math.Cos(t), s = Math.Sin(t);
        Point3D At(double up, double outwards) => new((30 + outwards) * c, (30 + outwards) * s, up);
        return Wire.Polygon([At(-4.5, -4.5), At(4.5, -4.5), At(4.5, 4.5), At(-4.5, 4.5)], closed: true).Value;
    }

    [Fact]
    public void A_closed_loft_that_folds_fails_carrying_it()
    {
        Wire first = RingSquare(0);
        Shape[] sections = [first, RingSquare(120), RingSquare(240), first];

        Result<ShapeWithHistory<Shape>> loft = Sweeps.Loft(sections, new LoftOptions { MakeSolid = true });

        Assert.Equal(ConstructionDiagnostics.LoftFolds, loft.Error!.Code);
        Assert.True(loft.TryGetInvalid(out ShapeWithHistory<Shape>? folded));
        // The validity check passes it, holding a third of the volume its sections do, or less: straight segments between
        // them alone hold 81 times the triangle's perimeter
        Assert.True(folded.Shape.Validate().IsValid);
        Assert.InRange(Math.Abs(folded.Shape.IntegrateVolume().Value), 0, 0.5 * 81 * 3 * 30 * Math.Sqrt(3));
        // Unchecked, as a caller may ask, it's made as before
        Assert.True(Sweeps.Loft(sections, new LoftOptions { MakeSolid = true, CheckResult = false }).IsSuccess);
    }

    [Fact]
    public void A_closed_loft_of_circles_is_made()
    {
        static Wire Circle(double degrees)
        {
            double t = degrees * Math.PI / 180;
            // Each circle starts at its top, as Kerf.Modeling's ring of the same circles
            var frame = new Frame3D(new Point3D(30 * Math.Cos(t), 30 * Math.Sin(t), 0), new Direction3D(-Math.Sin(t), Math.Cos(t), 0), Direction3D.UnitZ);
            return Wire.FromEdges([Edge.Circle(new Circle3D(frame, 5)).Value]).Value;
        }
        Wire first = Circle(0);

        Result<ShapeWithHistory<Shape>> loft = Sweeps.Loft([first, Circle(120), Circle(240), first], new LoftOptions { MakeSolid = true });

        Assert.True(loft.IsSuccess, loft.Error?.Message);
        Assert.Equal(12396.19, loft.Value.Shape.IntegrateVolume().Value, 0.01);
    }

    // An ellipse 20 by 2, in two halves (the offset of a wire of one closed edge isn't reliable)
    private static Face Ellipse()
    {
        var curve = new EllipseCurve3D(Frame3D.World, 20, 2);
        return Face.FromWire(Wire.FromEdges([Edge.FromCurve(curve, new Interval(0, Math.PI)).Value,
                                             Edge.FromCurve(curve, new Interval(Math.PI, 2 * Math.PI)).Value]).Value).Value;
    }

    [Fact]
    public void An_offset_with_a_polyline_for_a_tight_bend_warns()
    {
        // Its tightest radius, at the ends, is 0.2: drawn in by 0.705, a polyline stands in there, 0.1% of the distance off
        Result<ShapeWithHistory<Shape>> offset = Ellipse().Offset2D(-0.705);

        Assert.True(offset.IsSuccess, offset.Error?.Message);
        Diagnostic warning = Assert.Single(offset.Diagnostics, d => d.Code == OffsetDiagnostics.Approximated);
        Assert.Equal(Severity.Warning, warning.Severity);
        double largest = warning.Values.Single(v => v.Name == "largest").Value;
        Assert.InRange(largest, 1e-4, 1.2e-3 * 0.705);
        Assert.Equal(0.705, warning.Values.Single(v => v.Name == "distance").Value, 12);
        Assert.Equal(0.000705, warning.Values.Single(v => v.Name == "deflection").Value, 12);
    }

    [Fact]
    public void An_exact_offset_says_nothing()
    {
        // Outwards the ellipse bends away from the offset, which is exact
        Assert.Empty(Ellipse().Offset2D(0.705).Diagnostics);
        Face disc = Face.FromWire(Wire.FromEdges([Edge.Circle(new Circle3D(Frame3D.World, 10)).Value]).Value).Value;
        Assert.Empty(disc.Offset2D(-2).Diagnostics);
    }
}
