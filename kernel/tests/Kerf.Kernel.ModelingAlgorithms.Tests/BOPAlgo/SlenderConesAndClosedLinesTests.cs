// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Diagnostics;
using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Booleans;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Lane BOOLFIX: the line round a cone or a sphere keeps its first point's parameter on it off the apex or pole (decision
/// 3017), and a walk that goes round a closed line again and again is cut to its first round, said (decision
/// 3019).
/// </summary>
public class SlenderConesAndClosedLinesTests
{
    private static Shape HalfTorus() => BooleanOperations.Cut([Primitives.Torus(10, 3).Value.Shape],
                                                              [Primitives.Box(new Point3D(-20, 0, -5), new Point3D(20, 20, 5)).Value.Shape]).Value.Shape;

    private static double Volume(Shape shape) => shape.IntegrateVolume().Value;

    [Fact]
    public void The_line_round_a_slender_cone_through_a_torus_is_on_both_to_their_tolerance()
    {
        // A cone of 0.5 at (7.8, −6.5, −6), tapered 4 degrees, 4 high, through the halved torus's underside: the line round it
        // is 0.29 across, its walk's points 0.12 apart in the cone's U. OCCT's ToSmooth took the first point's U from the
        // second's wherever the step in U passed π/32 off the seam, meaning the apex: the curves were approximated through a
        // point 0.035 off and were 0.0055 off the cone (tolerance 3.5e-2, where 1e-7 is right)
        Shape torus = HalfTorus();
        Shape cone = Primitives.Cone(0.5, 0.5 - (4 * Math.Tan(4 * Math.PI / 180)), 4,
                                     new Frame3D(new Point3D(7.80000006, -6.500000049999999, -6.000000099999999), Direction3D.UnitZ)).Value.Shape;
        Face torusFace = torus.AllFaces().First(f => Tool.Surface(f) is ToroidalSurface);
        Face coneFace = cone.AllFaces().First(f => Tool.Surface(f) is ConicalSurface);
        var intersection = new FaceFace();
        intersection.SetParameters(true, true, true, 1e-7);
        intersection.Perform(coneFace, torusFace);
        Assert.True(intersection.IsDone);
        IntersectionCurve[] lines = [.. intersection.Lines()];
        Assert.Equal(2, lines.Length);
        foreach (IntersectionCurve line in lines)
        {
            Assert.True(line.Tolerance() < 1e-6, $"a curve's tolerance is {line.Tolerance():E2}");
        }
    }

    [Theory]
    [InlineData(7.8, -6.5, 4.0, 5.0, 889.7722, 887.9512)]
    [InlineData(8.2, -6.5, 8.0, 3.2, 889.1929, 888.2624)]
    [InlineData(0.0, -10.15, 8.0, 3.2, 889.1923, 888.2618)]
    [InlineData(6.2, -7.8, 8.0, 3.2, 889.1922, 888.2618)]
    [InlineData(-7.8, -6.5, 8.0, 3.2, 889.1923, 888.2618)]
    public void Slender_cones_through_a_halved_torus_fuse_cut_and_common_right(double x, double y, double taper, double height, double fused, double cut)
    {
        // Each was refused (kerf.invalid-result) for at least its common part before decision 3017; the line round a cone of any taper or size whose walk's first step in U passed π/32 was made so; the figures are the
        // frustum's common part with the torus integrated apart, by quadrature (lane BOOLFIX's sweep), to 2e-4
        Shape torus = HalfTorus();
        double r1 = 0.5 - (height * Math.Tan(taper * Math.PI / 180));
        Shape cone = Primitives.Cone(0.5, r1, height, new Frame3D(new Point3D(x, y, -6), Direction3D.UnitZ)).Value.Shape;
        double coneVolume = Math.PI * height / 3 * (0.25 + (0.5 * r1) + (r1 * r1));
        double torusVolume = Math.PI * Math.PI * 10 * 9;
        var f = BooleanOperations.Fuse([torus], [cone]);
        var c = BooleanOperations.Cut([torus], [cone]);
        var i = BooleanOperations.Intersect([torus], [cone]);
        Assert.True(f.IsSuccess, f.Error?.Message);
        Assert.True(c.IsSuccess, c.Error?.Message);
        Assert.True(i.IsSuccess, i.Error?.Message);
        Assert.Equal(fused, Volume(f.Value.Shape), 2e-4);
        Assert.Equal(cut, Volume(c.Value.Shape), 2e-4);
        Assert.Equal(torusVolume - cut, Volume(i.Value.Shape), 2e-4);
        Assert.Equal(torusVolume + coneVolume - (torusVolume - cut), fused, 2e-4);
    }

    private static (Shape Outer, Shape Inner) Lofts(int sections, double wall, double wobble = 1)
    {
        Shape Ring(int i, double less) => ShapeFactory.FromEdges([ShapeFactory.Circle(new Circle3D(new Frame3D(
            new Point3D(Math.Sin(i * 1.3) * 2 * wobble, Math.Cos(i * 0.7) * wobble, i * 20.0 / (sections - 1)), Direction3D.UnitZ),
            (i == 0 ? 10 : 7 + (3 * Math.Abs(Math.Sin(i * 0.9)))) - less)).Value]).Value;
        // Unchecked (decision 93802): through 12 or 14 rings the smooth loft overshoots below its first ring (to z = -1.5
        // and -3.1) and back through its cap, which the loft now refuses; these tests are of the Booleans between such
        // surfaces, as they always were
        LoftOptions asMade = new() { CheckResult = false };
        return (Sweeps.Loft([.. Enumerable.Range(0, sections).Select(i => Ring(i, 0))], asMade).Value.Shape,
                Sweeps.Loft([.. Enumerable.Range(0, sections).Select(i => Ring(i, wall))], asMade).Value.Shape);
    }

    [Theory]
    [InlineData(12, 0.5, 1.0, 45.572)]
    [InlineData(14, 0.3, 1.7, 92.786)]
    public void A_walk_round_a_closed_line_stops_at_its_first_round(int sections, double wall, double wobble, double round)
    {
        // Two lofts of 12 circles, the second's 0.5 smaller, cross along a closed line 45.6 long. The walk the Boolean's filler
        // starts on it didn't see it close and went round 47.7 times, to its bound of 250,000 points: a line 2,175.7 long,
        // whose curve of 17,952 poles cost every later step 100 s (lane volchk's review 1, "Outside this lane"). Cut to its
        // first round, closed, each section curve is a few hundred poles long and no longer than the lofts' sides allow. Review
        // 1's lofts of 14, a wall of 0.3 and their centers wobbling 1.7 times as far, went round 26.8 times (24,042 poles, 2,484.6
        // long, 125 s a cut); their round is 92.786 long
        (Shape outer, Shape inner) = Lofts(sections, wall, wobble);
        var filler = new PaveFiller();
        filler.AddArgument(outer);
        filler.AddArgument(inner);
        HangGuard.Within(TimeSpan.FromSeconds(60), () => filler.Perform());
        var closed = new List<double>();
        foreach (var ff in filler.DS().InterfFF())
        {
            foreach (var section in ff.Curves())
            {
                if (section.Curve().Curve() is not BSplineCurve3D curve)
                {
                    continue;
                }
                Assert.True(curve.ControlPointCount < 2000, $"a section curve has {curve.ControlPointCount} poles");
                double length = curve.LengthBetween(curve.FirstParameter, curve.LastParameter);
                Assert.True(length < 2 * round, "a section curve goes round its line more than once");
                if (curve.Evaluate(curve.FirstParameter).DistanceTo(curve.Evaluate(curve.LastParameter)) < 1e-7)
                {
                    closed.Add(length);
                }
            }
        }
        // The closed line, whole: one round, closed on itself (review 1's F7; the base's rounds retraced it to 5e-3 and 9e-4)
        Assert.Equal(round, Assert.Single(closed), 0.01);
    }

    [Fact]
    public void The_cut_of_two_lofts_of_twelve_sections_returns_quickly()
    {
        // It ran 418 s (seven Booleans made, each 100 s where the walk went round 47.7 times), past the never-hang bar; now about
        // 7 s. Its result isn't valid (the lofts' sides cross where the walls are 0.5 apart, and the cut is refused, loud),
        // which is the Boolean's own verdict, unchanged: the bound is on the time, far above what the work takes
        (Shape outer, Shape inner) = Lofts(12, 0.5);
        var clock = Stopwatch.StartNew();
        Result<ShapeWithHistory<Shape>> cut = HangGuard.Within(TimeSpan.FromSeconds(120), () => BooleanOperations.Cut([outer], [inner]));
        Assert.True(clock.Elapsed < TimeSpan.FromSeconds(120));
        if (cut.IsSuccess)
        {
            double right = Volume(outer) - Volume(inner);
            Assert.Equal(right, Volume(cut.Value.Shape), 1e-4 * Volume(outer));
        }
        else
        {
            Assert.Equal(DiagnosticCode.InvalidResult, cut.Error!.Code);
        }
        // The walk that went to its bound is said, cut to its first round (review 1's F2)
        Diagnostic walked = Assert.Single(cut.Diagnostics, d => d.Code == GeometryDiagnostics.WalkAtBound);
        Assert.False(walked.IsError);
        Assert.Contains("cut to its first round", walked.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void A_sphere_whose_pole_pokes_through_a_torus_is_cut_out_whole()
    {
        // A sphere of 1 inside the halved torus at (−8.5, −5), its south pole 1e-6 through the underside: the line round the pole
        // is tiny, and its end point's U is undetermined there. Measured against the line's point (off the sphere by the walk's
        // own error), the first form of decision 3017 refused the move at the pole, and the cut kept part of the sphere
        // (884.1000, valid, where the base was right); measured as a move on the sphere it is the pole's (review 1's F1). The
        // torus less the sphere: π² · 90 − 4π/3 (the cap outside is under 1e-5)
        double rho = Math.Sqrt((8.5 * 8.5) + (5.0 * 5.0));
        double underside = -Math.Sqrt(9 - ((rho - 10) * (rho - 10)));
        Shape sphere = Primitives.Sphere(1, new Frame3D(new Point3D(-8.5, -5, underside + 1 - 1e-6), Direction3D.UnitZ)).Value.Shape;
        var cut = BooleanOperations.Cut([HalfTorus()], [sphere]);
        Assert.True(cut.IsSuccess, cut.Error?.Message);
        Assert.Equal((Math.PI * Math.PI * 90) - (4 * Math.PI / 3), Volume(cut.Value.Shape), 1e-4);
    }
}
