// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Curves;
using Kerf.Engine.Features.Api;
using Kerf.Engine.Fillets;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>
/// Lane U4 of the upstream review (decisions 2971 to 2976): the trefoil's collapsed fillet (upstream 3f3d32d9f3, refused by
/// Kerf's bend limit), shallow corners rounded and edges left out refused, and a closed fillet's seam knot (upstream f2929057ea).
/// Every volume is checked against a closed form worked out apart from how the fillet is built.
/// </summary>
public class FilletUpstreamU4Tests
{
    // Upstream's trefoil slab (OCC828): three convex lobes of radius about 10 joined tangentially by segments, 111 high
    private static readonly Point3D[] Lobes =
    [
        new(-27.598139, -7.0408573, 0), new(-28.483755, -17.487625, 0), new(-19.555504, -22.983587, 0),
        new(12.125083, -22.983587, 0), new(21.1572, -17.27554, 0), new(19.878168, -6.6677585, 0),
        new(3.265825, 13.724955, 0), new(-4.7233953, 17.406338, 0), new(-12.529893, 13.351856, 0),
    ];

    private static readonly Shape Trefoil = MakeTrefoil();

    private static Shape MakeTrefoil()
    {
        var wire = new MakeWire();
        for (int i = 0; i < 3; i++)
        {
            wire.Add(new MakeEdge(new MakeArcOfCircle(Lobes[3 * i], Lobes[3 * i + 1], Lobes[3 * i + 2]).Value()).Edge());
            wire.Add(new MakeEdge(new MakeSegment(Lobes[3 * i + 2], Lobes[(3 * i + 3) % 9]).Value()).Edge());
        }
        Face face = new MakeFace(wire.Wire()).Face();
        return new ApiMakePrism(face, new Vector3D(0, 0, 111), true).Shape();
    }

    private static Edge TopArc => Trefoil.AllEdges().First(e => new EdgeCurveAdaptor(e).GetType() == CurveKind.Circle
                                                                && e.AllVertices().All(v => Math.Abs(v.Point.Z - 111) < 1e-9));

    // The tightest lobe, from its three points: 9.9999996456, said to nine places without rounding up
    private const double Tightest = 9.999999645;

    // The top loop filleted r, by Pappus: the section r²(1 - π/4) swept round the outline, its centroid
    // r(10 - 3π)/(12 - 3π) in from it, so along the outline's perimeter less 2π times that (the lobes turn 2π in all)
    private static double Pappus(double r)
    {
        double perimeter = Trefoil.AllFaces().First(f => f.AllVertices().All(v => Math.Abs(v.Point.Z) < 1e-9)).IntegrateLength().Value;
        double section = r * r * (1 - Math.PI / 4), centroid = r * (10 - 3 * Math.PI) / (12 - 3 * Math.PI);
        return Trefoil.IntegrateVolume().Value - section * (perimeter - 2 * Math.PI * centroid);
    }

    [Theory]
    [InlineData(5.0)]
    [InlineData(9.9)]
    [InlineData(9.999)]
    [InlineData(9.999999)]
    public void The_trefoils_top_loop_below_its_tightest_lobe_is_right_by_pappus(double r)
    {
        Result<ShapeWithHistory<Shape>> made = Trefoil.Fillet([TopArc], r);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(Pappus(r), made.Value.Shape.IntegrateVolume().Value, 1e-4);
    }

    [Theory]
    [InlineData(9.9999999)]
    [InlineData(10.0)]
    [InlineData(10.0000001)]
    [InlineData(10.01)]
    [InlineData(11.0)]
    [InlineData(12.0)]
    [InlineData(17.75)]
    public void The_trefoils_top_loop_at_or_past_its_tightest_lobe_is_refused(double r)
    {
        // OCCT built each of these, valid and 68 to 1,360 mm³ low (decision 2974)
        Result<ShapeWithHistory<Shape>> made = Trefoil.Fillet([TopArc], r);
        Assert.True(made.IsFailure);
        Assert.False(made.TryGetInvalid(out _));
        Assert.Equal(FilletDiagnostics.TooLarge, made.Error!.Code);
        Assert.True(made.Error.TryGetValue(DiagnosticValue.Limit, out double limit));
        Assert.Equal(Tightest, limit, 1e-9);
        Assert.Contains("convex arc of radius 9.999999646", made.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void The_trefoils_limit_is_its_tightest_lobe_and_just_below_it_is_right()
    {
        // MaxFillet's upper bound: OCCT's search found 17.75, built wrong
        SizeBound limit = Trefoil.FilletRadiusBound([TopArc]).Value!.Value;
        Assert.Equal(Tightest, limit.Value, 1e-9);
        double below = limit.SafeMaximum;
        Result<ShapeWithHistory<Shape>> made = Trefoil.Fillet([TopArc], below);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(Pappus(below), made.Value.Shape.IntegrateVolume().Value, 1e-4);
    }

    [Fact]
    public void A_fillet_past_the_arcs_of_a_rounded_box_is_refused_where_a_chamfer_was()
    {
        // A box with upright edges rounded 1.7: its top loop, filleted past 1.7, has no ball along the arcs (decision 2974)
        Solid box = Solid.Box(40, 30, 30).Value;
        Edge[] upright = [.. box.AllEdges().Where(e => Math.Abs(e.AllVertices()[0].Point.Z - e.AllVertices()[1].Point.Z) > 1e-9)];
        Shape prism = box.Fillet(upright, 1.7).Value.Shape;
        Edge[] top = [.. prism.AllEdges().Where(e => e.AllVertices().All(v => Math.Abs(v.Point.Z - 30) < 1e-9))];
        Result<ShapeWithHistory<Shape>> made = prism.Fillet(top, 2);
        Assert.Equal(FilletDiagnostics.TooLarge, made.Error!.Code);
        Assert.True(made.Error.TryGetValue(DiagnosticValue.Limit, out double most));
        Assert.Equal(1.7, most, 1e-9);
        Assert.Equal(1.7, prism.FilletRadiusBound(top).Value!.Value.Value, 1e-9);

        // Below it, right by its section: straight 126.4 with a quarter round, the arcs' tori by Pappus
        double r = 1.5, a = r * r * (1 - Math.PI / 4), d = r * (10 - 3 * Math.PI) / (12 - 3 * Math.PI);
        double expected = prism.IntegrateVolume().Value - a * (126.4 + 2 * Math.PI * (1.7 - d));
        Assert.Equal(expected, prism.Fillet(top, r).Value.Shape.IntegrateVolume().Value, 1e-6);
    }

    // A 40 by 30 by 20 box with its upright edges rounded rho, and its top loop, and the top loop filleted r by Pappus: straight
    // runs of 2(40 - 2rho) + 2(30 - 2rho), and the arcs' centroid path 2π(rho - d)
    private static (Shape Prism, Edge[] Top, Func<double, double> Expected) RoundedBox(double rho)
    {
        Solid box = Solid.Box(40, 30, 20).Value;
        Edge[] upright = [.. box.AllEdges().Where(e => Math.Abs(e.AllVertices()[0].Point.Z - e.AllVertices()[1].Point.Z) > 1e-9)];
        Shape prism = box.Fillet(upright, rho).Value.Shape;
        Edge[] top = [.. prism.AllEdges().Where(e => e.AllVertices().All(v => Math.Abs(v.Point.Z - 20) < 1e-9))];
        double volume = prism.IntegrateVolume().Value;
        return (prism, top, r =>
        {
            double a = r * r * (1 - Math.PI / 4), d = r * (10 - 3 * Math.PI) / (12 - 3 * Math.PI);
            return volume - a * (2 * (40 - 2 * rho) + 2 * (30 - 2 * rho) + 2 * Math.PI * (rho - d));
        });
    }

    [Theory]
    [InlineData(5 - 1e-7)]
    [InlineData(5.0)]
    [InlineData(5 + 5e-8)]
    [InlineData(5 + 1e-7)]
    public void A_radius_within_the_band_of_a_bend_is_its_limit_and_right(double r)
    {
        // Review 1's finding 1: at 5 + 1e-7, the band's edge, ChFi3d built a valid solid 2.145 mm³ low; within the band the radius
        // is now the limit, where ChFi3d is right
        (Shape prism, Edge[] top, Func<double, double> expected) = RoundedBox(5);
        Result<ShapeWithHistory<Shape>> made = prism.Fillet([top.First(e => new EdgeCurveAdaptor(e).GetType() == CurveKind.Circle)], r);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(expected(Math.Min(r, 5)), made.Value.Shape.IntegrateVolume().Value, 1e-5);
    }

    [Fact]
    public void Past_the_band_of_a_bend_is_refused()
    {
        (Shape prism, Edge[] top, _) = RoundedBox(5);
        Result<ShapeWithHistory<Shape>> made = prism.Fillet([top.First(e => new EdgeCurveAdaptor(e).GetType() == CurveKind.Circle)], 5 + 1.01e-7);
        Assert.Equal(FilletDiagnostics.TooLarge, made.Error!.Code);
    }

    [Fact]
    public void Each_contour_is_judged_by_its_own_radius()
    {
        // Review 1's finding 2: a bottom edge at another radius took the check away from the whole call, and the top loop past its
        // arcs built 6.5 mm³ low (on the trefoil, 185 to 307)
        (Shape prism, Edge[] top, Func<double, double> expected) = RoundedBox(5);
        Edge arc = top.First(e => new EdgeCurveAdaptor(e).GetType() == CurveKind.Circle);
        Edge bottom = prism.AllEdges().First(e => e.AllVertices().All(v => Math.Abs(v.Point.Z) < 1e-9) && new EdgeCurveAdaptor(e).GetType() == CurveKind.Line);
        Result<ShapeWithHistory<Shape>> past = prism.Fillet([new EdgeFillet(arc, 5.5), new EdgeFillet(bottom, 1)]);
        Assert.Equal(FilletDiagnostics.TooLarge, past.Error!.Code);
        Assert.True(past.Error.TryGetValue(DiagnosticValue.Limit, out double most));
        Assert.Equal(5, most, 1e-12);

        // Below, both contours built: the top loop as alone, and the bottom loop's own (its arcs' path the same, its d of 1)
        Result<ShapeWithHistory<Shape>> below = prism.Fillet([new EdgeFillet(arc, 4.5), new EdgeFillet(bottom, 1)]);
        double bottomLoop = expected(1) - prism.IntegrateVolume().Value;
        Assert.Equal(expected(4.5) + bottomLoop, below.Value.Shape.IntegrateVolume().Value, 1e-5);

        // The trefoil's top loop past its lobes with a bottom edge at 1
        Edge trefoilBottom = Trefoil.AllEdges().First(e => e.AllVertices().All(v => Math.Abs(v.Point.Z) < 1e-9) && new EdgeCurveAdaptor(e).GetType() == CurveKind.Line);
        Assert.Equal(FilletDiagnostics.TooLarge, Trefoil.Fillet([new EdgeFillet(TopArc, 10.5), new EdgeFillet(trefoilBottom, 1)]).Error!.Code);
    }

    [Fact]
    public void A_variable_fillet_reaching_past_a_bend_is_refused()
    {
        (Shape prism, Edge[] top, _) = RoundedBox(5);
        Edge line = top.First(e => new EdgeCurveAdaptor(e).GetType() == CurveKind.Line);
        // The law runs round the whole loop (lane VRF), so one that ends where it began
        Result<ShapeWithHistory<Shape>> made = prism.Fillet([EdgeFillet.Along(line, RadiusLaw.Spline(1, [0, 0, 0.5, 1, 1], [2, 6, 2]))]);
        Assert.Equal(FilletDiagnostics.TooLarge, made.Error!.Code);
        // The room is said, the loop's bends being 5. No limit is: a limit is a size that builds (lane VRF, decision 81118), and
        // a tent round this loop isn't built at any scale (a radius changing at a corner)
        Assert.True(made.Error.TryGetValue("room", out double room), made.Error.Message);
        Assert.True(room is > 4.5 and < 5.0 + 1e-6, made.Error.Message);
        Assert.False(made.Error.TryGetValue(DiagnosticValue.Limit, out _), made.Error.Message);
        Assert.Equal(FilletDiagnostics.LawNotClosed, prism.Fillet([new EdgeFillet(line, 2, 6)]).Error!.Code);
    }

    [Theory]
    [InlineData(5e-7)]
    [InlineData(2e-6)]
    [InlineData(1e-5)]
    [InlineData(1e-4)]
    public void A_corner_within_the_radiuss_tolerance_of_flat_is_left_and_the_rest_built(double angle)
    {
        // Review 1's finding 4: every edge filleted 1 failed from 2e-6 to 1e-4, where the base left the corner, within r·θ²/8 of its
        // fillet; it's left again, so the rest builds
        Shape prism = ShallowPrism(angle);
        Result<ShapeWithHistory<Shape>> made = prism.Fillet(prism.AllEdges(), 1);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Shape.Validate().IsValid);
    }

    // A prism whose profile turns by `angle` at the origin: its upright edge there is a shallow corner
    private static Shape ShallowPrism(double angle)
    {
        Point3D[] points =
        [
            new(-10, 0, 0), new(0, 0, 0), new(10 * Math.Cos(angle), 10 * Math.Sin(angle), 0),
            new(10 * Math.Cos(angle) - 10 * Math.Sin(angle), 10 * Math.Sin(angle) + 10 * Math.Cos(angle), 0), new(-10, 10, 0),
        ];
        Face face = Face.FromWire(Wire.Polygon(points, closed: true).Value, planarOnly: true).Value;
        return face.Extrude(new Vector3D(0, 0, 20)).Value.Shape;
    }

    private static Edge Upright(Shape shape, double x, double y) =>
        shape.AllEdges().First(e => e.AllVertices().All(v => Math.Abs(v.Point.X - x) < 1e-9 && Math.Abs(v.Point.Y - y) < 1e-9));

    [Theory]
    [InlineData(0.0001)]
    [InlineData(0.001)]
    [InlineData(0.02)]
    [InlineData(0.09)]
    [InlineData(0.11)]
    public void A_shallow_corner_with_a_sharp_one_is_rounded_and_right(double angle)
    {
        // OCCT left a corner under 0.1 radians as it was, and the result was the sharp edge's alone (decision 2973)
        Shape prism = ShallowPrism(angle);
        Edge shallow = Upright(prism, 0, 0), sharp = Upright(prism, -10, 0);
        double volume = prism.IntegrateVolume().Value;
        const double r = 1, h = 20;

        // A fillet of r takes r²(tan(θ/2) - θ/2) from a corner that turns by θ; a chamfer of d on both faces ½d² sin θ
        double fillet = volume - r * r * (1 - Math.PI / 4) * h - r * r * (Math.Tan(angle / 2) - angle / 2) * h;
        double chamfer = volume - r * r / 2 * h - r * r / 2 * Math.Sin(angle) * h;
        Assert.Equal(fillet, prism.Fillet([shallow, sharp], r).Value.Shape.IntegrateVolume().Value, 1e-6);
        Assert.Equal(chamfer, prism.Chamfer([shallow, sharp], r).Value.Shape.IntegrateVolume().Value, 1e-6);

        // Alone: rounded where its fillet differs from the corner by more than the tolerance; under √(8e-7/r) radians there's nothing
        // to round, as for any smooth edge asked alone
        Result<ShapeWithHistory<Shape>> alone = prism.Fillet([shallow], r);
        if (angle > Math.Sqrt(8e-7 / r))
        {
            Assert.Equal(volume - r * r * (Math.Tan(angle / 2) - angle / 2) * h, alone.Value.Shape.IntegrateVolume().Value, 1e-6);
        }
        else
        {
            Assert.True(alone.IsFailure);
        }
    }

    [Fact]
    public void A_shallow_corner_of_a_prism_is_stored_C0_and_isnt_regular()
    {
        // BRepSweep_Trsf coded a corner under 0.1 degree G1 (upstream 3f3d32d9f3)
        Shape prism = ShallowPrism(0.001);
        Edge shallow = Upright(prism, 0, 0);
        Face[] faces = [.. prism.AllFaces().Where(f => f.AllEdges().Any(e => e.IsSame(shallow)))];
        Assert.Equal(2, faces.Length);
        Assert.Equal(Continuity.C0, Tool.Continuity(shallow, faces[0], faces[1]));
        Assert.False(ChFi3d.IsRegularEdge(shallow, faces[0], faces[1]));
        Assert.True(ChFi3d.IsTangentFaces(shallow, faces[0], faces[1]));
        Assert.True(ChFi3d.IsTangentFacesWithin(shallow, faces[0], faces[1], 0.1));
        Assert.False(ChFi3d.IsTangentFacesWithin(shallow, faces[0], faces[1], 1e-12));
    }

    [Fact]
    public void A_smooth_edge_asked_for_is_left_out_without_a_word()
    {
        // A box's upright edge rounded: the round's edges are tangent, so nothing is there to round, and a fillet of all the edges
        // builds, as it did
        Solid box = Solid.Box(20, 20, 20).Value;
        Edge upright = box.AllEdges().First(e => Math.Abs(e.AllVertices()[0].Point.Z - e.AllVertices()[1].Point.Z) > 1e-9);
        Shape rounded = box.Fillet([upright], 3).Value.Shape;
        Result<ShapeWithHistory<Shape>> all = rounded.Fillet(rounded.AllEdges(), 1);
        Assert.True(all.IsSuccess, all.Error?.Message);
    }

    [Fact]
    public void A_free_edge_asked_for_with_another_is_refused_and_named()
    {
        // An open box, a shell: the rim's edges each bound one face, and ChFi3d makes no contour of them (decision 2972)
        Solid box = Solid.Box(20, 20, 20).Value;
        Face top = box.AllFaces().First(f => f.AllVertices().All(v => Math.Abs(v.Point.Z - 20) < 1e-9));
        var builder = new BrepBuilder();
        Shell open = new();
        builder.MakeShell(ref open);
        foreach (Face face in box.AllFaces().Where(f => !f.IsSame(top)))
        {
            builder.Add(open, face);
        }
        Edge rim = open.AllEdges().First(e => e.AllVertices().All(v => Math.Abs(v.Point.Z - 20) < 1e-9));
        Edge upright = open.AllEdges().First(e => Math.Abs(e.AllVertices()[0].Point.Z - e.AllVertices()[1].Point.Z) > 1e-9);
        Result<ShapeWithHistory<Shape>> made = open.Fillet([upright, rim], 1);
        Assert.True(made.IsFailure);
        Assert.Equal(FilletDiagnostics.NotRounded, made.Error!.Code);
        Assert.Single(made.Error.Shapes);
        Assert.True(made.Error.Shapes[0].IsSame(rim));
    }

    [Fact]
    public void A_closed_fillet_round_a_tapered_loft_has_no_C0_knot_inside()
    {
        // Upstream f2929057ea's case: a ruled loft tapering 10 degrees, its upright edges filleted 10, then the bottom loop 5 from
        // one of its edges. The seam knot of the closed guide was left C0 where the closure isn't G2 (decision 2975)
        static Shape Rect(double w, double d, double z) =>
            Wire.Polygon([new(-w / 2, -d / 2, z), new(w / 2, -d / 2, z), new(w / 2, d / 2, z), new(-w / 2, d / 2, z)], closed: true).Value;
        double h = 30, g = 2 * h * Math.Tan(10 * Math.PI / 180);
        Shape loft = Sweeps.Loft([Rect(50, 70, 0), Rect(50 + g, 70 + g, h)], new LoftOptions { Ruled = true }).Value.Shape;
        Edge[] upright = [.. loft.AllEdges().Where(e => Math.Abs(Math.Abs(e.AllVertices()[0].Point.Z - e.AllVertices()[1].Point.Z) - h) < 1e-6)];
        Shape rounded = loft.Fillet(upright, 10).Value.Shape;
        Edge bottom = rounded.AllEdges().First(e => e.AllVertices().All(v => Math.Abs(v.Point.Z) < 1e-7));
        Shape made = rounded.Fillet([bottom], 5).Value.Shape;
        Assert.Equal(18, made.AllFaces().Length);
        Assert.Equal(0, made.AllFaces().Count(f => Tool.Surface(f) is BSplineSurface b
                                                   && (b.UMultiplicities.Skip(1).SkipLast(1).Any(m => m >= b.UDegree)
                                                       || b.VMultiplicities.Skip(1).SkipLast(1).Any(m => m >= b.VDegree))));
    }
}
