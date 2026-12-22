// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// The kernel's sweep along a wire (decisions 3381–3388): its defaults (the minimal-twist frame, right corners), the
/// warning on a transformed corner, <see cref="Sweeps.Measure"/>, <see cref="Sweeps.PathFrames"/>, the minimal-twist
/// frame of a curve, the closing twist spread round a closed spine, the crossing check, the first cap's facing and the
/// tolerance census.
/// </summary>
public class SweepWireKernelTests
{
    private static Wire Disc(Point3D at, Vector3D normal, double radius) =>
        Wire.FromEdges([Edge.Circle(new Circle3D(new Frame3D(at, new Direction3D(normal)), radius)).Value]).Value;

    private static double Volume(Shape shape) => MeasureOperations.IntegrateVolume(shape).Value;

    private static Wire L() => ShapeFactory.Polygon([new Point3D(0, 0, 0), new Point3D(20, 0, 0), new Point3D(20, 20, 0)]).Value;

    [Fact]
    public void The_defaults_are_the_minimal_twist_frame_and_right_corners()
    {
        Assert.Equal(SweepFrame.MinimalTwist, SweepOptions.Default.Frame);
        Assert.Equal(TransitionMode.RightCorner, SweepOptions.Default.Transition);
        Assert.Equal(SweepFrame.MinimalTwist, new SweepOptions().Frame);
        Assert.Equal(TransitionMode.RightCorner, new SweepOptions().Transition);
    }

    // A disc round a right-angled corner: by default (right corners) the area times the path's length, exactly, as a miter
    // between straight edges is; transformed, the section is turned round the corner, the volume is wrong, and it says so
    [Fact]
    public void A_corner_is_right_by_default_and_a_transformed_one_warns()
    {
        Wire disc = Disc(Point3D.Origin, new Vector3D(1, 0, 0), 1);
        var right = Sweeps.Sweep(disc, L());
        Assert.True(right.IsSuccess, right.Error?.Message);
        Assert.DoesNotContain(right.Diagnostics, d => d.Code == ConstructionDiagnostics.SweepTransformedCorner);
        Assert.Equal(Math.PI * 40, Volume(right.Value.Shape), Math.PI * 40 * 1e-6);

        var transformed = Sweeps.Sweep(disc, L(), new SweepOptions { Transition = TransitionMode.Transformed });
        Assert.True(transformed.IsSuccess, transformed.Error?.Message);
        Diagnostic warning = Assert.Single(transformed.Diagnostics, d => d.Code == ConstructionDiagnostics.SweepTransformedCorner);
        Assert.Equal(Severity.Warning, warning.Severity);
        Assert.Equal(1, warning.Values.Single(v => v.Name == "corners").Value);
        Assert.Equal(90, warning.Values.Single(v => v.Name == "degrees").Value, 6);
        Assert.Contains("(20, 0, 0)", warning.Message, StringComparison.Ordinal);
        Assert.True(Math.Abs(Volume(transformed.Value.Shape) - Math.PI * 40) > 0.01 * Math.PI * 40);

        // a smooth path has no corner, so transformed says nothing
        Wire arc = Wire.FromEdges([Edge.Arc(new Circle3D(Frame3D.XY, 10), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value]).Value;
        var smooth = Sweeps.Sweep(Disc(new Point3D(10, 0, 0), new Vector3D(0, 1, 0), 1), arc, new SweepOptions { Transition = TransitionMode.Transformed });
        Assert.True(smooth.IsSuccess, smooth.Error?.Message);
        Assert.DoesNotContain(smooth.Diagnostics, d => d.Code == ConstructionDiagnostics.SweepTransformedCorner);
    }

    [Fact]
    public void Measure_gives_the_reach_the_tightest_bend_and_the_joins()
    {
        Wire arc = Wire.FromEdges([Edge.Arc(new Circle3D(Frame3D.XY, 4), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value]).Value;
        SweepMeasure bend = Sweeps.Measure([Disc(new Point3D(4, 0, 0), new Vector3D(0, 1, 0), 1)], arc).Value;
        // the reach is a bound, the section's support points refined to a millionth of it
        Assert.InRange(bend.Reach, 1, 1 + 2e-6);
        Assert.Equal(0.25, bend.Tightest.Ratio, 6);
        Assert.Equal(4, bend.Tightest.Radius, 6);
        Assert.Empty(bend.Joins);
        Assert.Equal(2 * Math.PI, Assert.Single(bend.EdgeLengths), 6);
        Assert.Null(bend.ClosingTwist);
        Assert.Equal(0, bend.LargestTwist.Degrees, 6);

        SweepMeasure corner = Sweeps.Measure([Disc(Point3D.Origin, new Vector3D(1, 0, 0), 1)], L()).Value;
        SweepJoin join = Assert.Single(corner.Joins);
        Assert.Equal(90, join.Turn.Degrees, 6);
        Assert.Equal(20, join.Point.X, 9);
        Assert.Equal(0, join.Point.Y, 9);
        Assert.Equal(0, corner.Tightest.Ratio, 9);
        Assert.Equal([20.0, 20.0], corner.EdgeLengths.Select(l => Math.Round(l, 9)));
    }

    // Decision 92701: a disc of the bend's own radius reaches its centre and doesn't pass it (Touches, the ratio 1, proved);
    // within the tolerance either side of it is at it; a hair past it, by more than the tolerance, folds (found at or past
    // 1, not a touch); a hair inside it by more, which the support's polygons (a millionth of the reach above it) may take as
    // reaching it, is under 1
    [Theory]
    [InlineData(0.0, true, true)]
    [InlineData(5e-8, true, true)]
    [InlineData(-5e-8, true, true)]
    [InlineData(1e-6, false, true)]
    [InlineData(-1e-6, false, false)]
    public void Measure_tells_a_section_reaching_a_bend_s_centre_from_one_past_it(double past, bool touches, bool atOrPast)
    {
        Wire arc = Wire.FromEdges([Edge.Arc(new Circle3D(Frame3D.XY, 4), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value]).Value;
        // the disc centred off the path by half its excess, so its reach towards the centre is 4 + past
        Wire disc = Disc(new Point3D(4 - past / 2, 0, 0), new Vector3D(0, 1, 0), 4 + past / 2);
        SweepBend bend = Sweeps.Measure([disc], arc).Value.Tightest;
        Assert.True(bend.Proven);
        Assert.Equal(touches, bend.Touches);
        Assert.Equal(atOrPast, bend.Ratio >= 1);
        if (touches)
        {
            Assert.Equal(1, bend.Ratio);
            Assert.InRange(bend.Extent, 4 - 1e-7, 4 + 1e-7);
        }
        else if (atOrPast)
        {
            Assert.InRange(bend.Extent, 4 + past - 1e-10, 4 + past + 1e-5);
        }
        else
        {
            // the polygons' bound, or the exact one where that came within the tolerance of 1
            Assert.InRange(bend.Ratio, (4 + past - 1e-10) / 4, 1 - 1e-7 / 4);
        }
    }

    // Decision 92701: the sweep's own fold check takes a torus whose tube reaches its axis to within the tolerance as a horn
    // torus, which touches the axis, and one whose tube passes it by more as passing through it (decision 2866)
    [Theory]
    [InlineData(0.0, true)]
    [InlineData(5e-8, true)]
    [InlineData(1e-6, false)]
    public void A_horn_torus_builds_and_one_past_it_folds(double past, bool builds)
    {
        Wire arc = Wire.FromEdges([Edge.Arc(new Circle3D(Frame3D.XY, 4), Angle.FromDegrees(0), Angle.FromDegrees(90)).Value]).Value;
        Wire disc = Disc(new Point3D(4, 0, 0), new Vector3D(0, 1, 0), 4 + past);
        var swept = Sweeps.Sweep(disc, arc);
        if (builds)
        {
            Assert.True(swept.IsSuccess, swept.Error?.Message);
            double expected = Math.PI * Math.Pow(4 + past, 2) * 2 * Math.PI;
            Assert.Equal(expected, Volume(swept.Value.Shape), expected * 1e-9);
        }
        else
        {
            Assert.Equal(ConstructionDiagnostics.SweepFolds, swept.Error?.Code);
        }
    }

    // The minimal-twist frame turns about the tangent as little as can be: each frame is the one before carried along by
    // the double reflection (Wang et al. 2008) to within the samples' error, on a helix, where Frenet turns by the torsion
    [Fact]
    public void The_minimal_twist_frame_does_not_turn_about_the_tangent()
    {
        Wire helix = Sweeps.Helix(5, 20, 40).Value;
        SweepPathFrames path = Sweeps.PathFrames(helix, new SweepOptions { Frame = SweepFrame.MinimalTwist }, 256).Value;
        Assert.Null(path.ClosingTwist);
        AssertMinimalTwist(path.Edges.SelectMany(e => e).ToArray());

        EdgeCurve curve = helix.AllEdges()[0].ToCurve();
        double[] parameters = [.. Enumerable.Range(0, 257).Select(i => curve.Range.Minimum + (curve.Range.Maximum - curve.Range.Minimum) * i / 256)];
        CurveFrame[] frames = [.. curve.Frames(parameters, CurveFrameMode.MinimalTwist)];
        AssertMinimalTwist(frames);
        CurveFrame[] frenet = [.. curve.Frames(parameters, CurveFrameMode.Frenet)];
        // Frenet turns about a helix's tangent by its torsion: 0.0147 rad a step here, a hundred times the bound above
        Assert.True(Turned(frenet) > 0.01, $"Frenet turned {Turned(frenet)} rad a step");
    }

    // Decision 3237: a frame law set up once gives the frames Frames gives, to the bit, whatever it was asked before (its
    // start's frame first, before the law has carried its frame along the curve, then the rest in any order)
    [Fact]
    public void A_frame_law_set_up_once_gives_the_same_frames()
    {
        EdgeCurve curve = Sweeps.Helix(5, 20, 40).Value.AllEdges()[0].ToCurve();
        double[] parameters = [.. Enumerable.Range(0, 33).Select(i => curve.Range.Minimum + (curve.Range.Maximum - curve.Range.Minimum) * i / 32)];
        foreach (var mode in new[] { CurveFrameMode.MinimalTwist, CurveFrameMode.Frenet })
        {
            CurveFrameLaw law = curve.FrameLaw(mode);
            Assert.Equal(curve.Frames(parameters.AsSpan(0, 1), mode)[0], law.Frames(parameters.AsSpan(0, 1))[0]);
            foreach (var at in parameters.Reverse())
                Assert.Equal(curve.Frames([at], mode)[0], law.Frames([at])[0]);
            var (fresh, again) = (curve.Frames(parameters, mode), law.Frames(parameters));
            for (int i = 0; i < parameters.Length; i++)
                Assert.True(fresh[i] == again[i], $"{mode} {i}: {fresh[i]} against {again[i]}");
        }
    }

    private static void AssertMinimalTwist(CurveFrame[] frames)
    {
        foreach (CurveFrame f in frames)
        {
            Assert.Equal(0, f.Tangent.Dot(f.Normal), 9);
            Assert.Equal(1, f.Normal.Magnitude, 9);
            Assert.Equal(1, f.Tangent.Magnitude, 9);
        }

        Assert.True(Turned(frames) < 1e-4, $"turned {Turned(frames)} rad");
    }

    // The largest angle between a frame's normal and the one before it carried on by the double reflection
    private static double Turned(CurveFrame[] frames)
    {
        double most = 0;
        for (int i = 1; i < frames.Length; i++)
        {
            CurveFrame a = frames[i - 1], b = frames[i];
            Vector3D v1 = new(a.Point, b.Point);
            double c1 = v1.Dot(v1);
            if (c1 < 1e-24)
            {
                continue;
            }

            Vector3D n = a.Normal - v1 * (2 / c1 * v1.Dot(a.Normal)), t = a.Tangent - v1 * (2 / c1 * v1.Dot(a.Tangent));
            Vector3D v2 = b.Tangent - t;
            double c2 = v2.Dot(v2);
            Vector3D carried = c2 < 1e-24 ? n : n - v2 * (2 / c2 * v2.Dot(n));
            most = Math.Max(most, Math.Atan2(carried.Cross(b.Normal).Magnitude, carried.Dot(b.Normal)));
        }

        return most;
    }

    // Round a closed spine that isn't planar the minimal-twist frame comes back turned; the turn is spread along the spine
    // by length, so the last frame is the first again, and the turn is reported
    [Fact]
    public void The_closing_twist_is_spread_so_the_frame_comes_back_to_itself()
    {
        Point3D[] points = [new(10, 0, 0), new(0, 10, 4), new(-10, 0, -3), new(0, -10, 5)];
        BSplineCurve3D loop = GeometryOperations.Interpolate(points, new InterpolationOptions { Periodic = true }).Value;
        Wire spine = Wire.FromEdges([Edge.FromCurve(loop).Value]).Value;
        SweepPathFrames path = Sweeps.PathFrames(spine, new SweepOptions { Frame = SweepFrame.MinimalTwist }).Value;
        Angle closing = Assert.NotNull(path.ClosingTwist);
        Assert.True(Math.Abs(closing.Degrees) > 1, $"closing twist {closing.Degrees}°");
        CurveFrame first = path.Edges[0][0], last = path.Edges[^1][^1];
        Assert.True(first.Normal.Cross(last.Normal).Magnitude < 1e-6 && first.Normal.Dot(last.Normal) > 0, "the frame comes back to itself");

        // the measure reports the same turn
        Wire disc = Disc(first.Point, first.Tangent, 0.5);
        SweepMeasure measure = Sweeps.Measure([disc], spine).Value;
        Assert.Equal(closing.Degrees, Assert.NotNull(measure.ClosingTwist).Degrees, 6);
        var swept = Sweeps.Sweep(disc, spine);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.True(Kerf.Healing.HealingOperations.Validate(swept.Value.Shape).IsValid);
    }

    // A thin tube fitted closely: OCCT's ray from infinity turned it inside out, its volume the right one's negative, and it
    // was refused as crossing itself; the first cap facing back along the spine orients it (decision 3389)
    [Theory]
    [InlineData(1e-4)]
    [InlineData(1e-5)]
    [InlineData(1e-6)]
    public void A_thin_tube_fitted_closely_faces_out(double tolerance)
    {
        Wire helix = Sweeps.Helix(8, 40, 80).Value;
        CurveFrame start = Sweeps.PathFrames(helix, perEdge: 1).Value.Edges[0][0];
        var swept = Sweeps.Sweep(Disc(start.Point, start.Tangent, 0.01), helix, new SweepOptions { Tolerance = tolerance });
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        double length = Math.Sqrt(Math.Pow(2 * Math.PI * 8, 2) + 40 * 40) * 2;
        Assert.Equal(Math.PI * 1e-4 * length, Volume(swept.Value.Shape), Math.PI * 1e-4 * length * 1e-4);
    }

    // The tolerance census (decision 3388): a disc of radius 4 round a corner turning by about 150°, right-cornered, fills
    // the corner with a vertex whose stored tolerance grows to about 0.047 where 1e-4 was asked; that is said, as a fit kept
    // past its tolerance is, and the corner's result is refused as invalid rather than given
    [Fact]
    public void A_corner_whose_stored_tolerances_grew_says_so()
    {
        Point3D[] corner = [new Point3D(0, 0, 0), new Point3D(20, 0, 0), new Point3D(2, 6, 3)];
        var swept = Sweeps.Sweep(Disc(corner[0], new Vector3D(1, 0, 0), 4), ShapeFactory.Polygon(corner).Value);
        Assert.False(swept.IsSuccess);
        Diagnostic grown = Assert.Single(swept.Diagnostics, d => d.Code == GeometryDiagnostics.ConversionInexact);
        Assert.Equal(Severity.Warning, grown.Severity);
        Assert.Contains("stored tolerances grew", grown.Message, StringComparison.Ordinal);

        // a smaller disc round the same corner keeps its tolerances, and says nothing
        var small = Sweeps.Sweep(Disc(corner[0], new Vector3D(1, 0, 0), 0.5), ShapeFactory.Polygon(corner).Value);
        Assert.True(small.IsSuccess, small.Error?.Message);
        Assert.DoesNotContain(small.Diagnostics, d => d.Code == GeometryDiagnostics.ConversionInexact);
    }

    // Review 1's closed 3D pentagon (decision 3390): round it the minimal-twist frame comes back turned by 5.3864°, spread
    // along it, and OCCT can't cut its corners where the section turns; the failure says so, under either rule. A square
    // lifted at one corner comes back untwisted, and builds
    [Theory]
    [InlineData(TransitionMode.RightCorner)]
    [InlineData(TransitionMode.RoundCorner)]
    public void A_closed_path_with_corners_whose_frame_comes_back_turned_says_so(TransitionMode transition)
    {
        Point3D[] pentagon = [new(0, 0, 0), new(20, 0, 3), new(26, 15, -2), new(10, 25, 5), new(-6, 14, 0), new(0, 0, 0)];
        Wire disc = Disc(pentagon[0], new Vector3D(20, 0, 3), 0.5);
        var swept = Sweeps.Sweep(disc, ShapeFactory.Polygon(pentagon).Value, new SweepOptions { Transition = transition });
        Assert.False(swept.IsSuccess);
        Assert.Equal(ConstructionDiagnostics.SweepClosedCornersTurned, swept.Error!.Code);
        Assert.Equal(5.3864, swept.Error.Values.Single(v => v.Name == "closing-turn").Value, 4);
        Assert.Equal(5, swept.Error.Values.Single(v => v.Name == "corners").Value);
        Assert.Contains("Fillet the path's corners", swept.Error.Message, StringComparison.Ordinal);

        Point3D[] lifted = [new(0, 0, 0), new(20, 0, 0), new(20, 20, 6), new(0, 20, 0), new(0, 0, 0)];
        var square = Sweeps.Sweep(Disc(lifted[0], new Vector3D(1, 0, 0), 0.5), ShapeFactory.Polygon(lifted).Value, new SweepOptions { Transition = transition });
        Assert.True(square.IsSuccess, square.Error?.Message);
    }

    // The same pentagon in the corrected Frenet frame: its failure says the turn the frame comes back by, as the value
    // closing-turn (named closingTurn at first, which a value's name can't be, so saying it threw)
    [Fact]
    public void A_closed_path_failing_in_the_corrected_frenet_frame_says_its_closing_turn()
    {
        Point3D[] pentagon = [new(0, 0, 0), new(20, 0, 3), new(26, 15, -2), new(10, 25, 5), new(-6, 14, 0), new(0, 0, 0)];
        Wire disc = Disc(pentagon[0], new Vector3D(20, 0, 3), 0.5);
        var swept = Sweeps.Sweep(disc, ShapeFactory.Polygon(pentagon).Value,
                                 new SweepOptions { Frame = SweepFrame.CorrectedFrenet, Transition = TransitionMode.RoundCorner });
        Assert.False(swept.IsSuccess);
        Assert.Contains(swept.Error!.Values, v => v.Name == "closing-turn");
        Assert.Contains("comes back turned by", swept.Error.Message, StringComparison.Ordinal);
    }

    // Review 2, S1 to S3: under a constant binormal the clearance of the path's tangent from it is a bound refined where
    // the curvature between the points checked leaves it loose: on this 3D spline, whose tangent keeps 34.37° off Z at
    // the least, it is shown to within 1.3° of that, where 64 points to the edge had shown 1.1°
    [Fact]
    public void The_up_clearance_is_a_close_bound()
    {
        Curve3D spline = BSplineCurve3D.Interpolate([new Point3D(0, 0, 0), new Point3D(20, 20, 10), new Point3D(40, -20, 20), new Point3D(60, 20, 0), new Point3D(80, 0, 40)]).Value;
        Wire spine = Wire.FromEdges([Edge.FromCurve(spline).Value]).Value;
        CurveFrame start = Sweeps.PathFrames(spine, perEdge: 1).Value.Edges[0][0];
        var options = new SweepOptions { Frame = SweepFrame.Binormal, Binormal = new Direction3D(0, 0, 1) };
        SweepMeasure measure = Sweeps.Measure([Disc(start.Point, start.Tangent, 0.5)], spine, options).Value;
        double least = double.MaxValue;
        for (int i = 0; i <= 20000; i++)
        {
            Vector3D d = spline.Derivative(spline.FirstParameter + (spline.LastParameter - spline.FirstParameter) * i / 20000, 1);
            least = Math.Min(least, Math.Acos(Math.Abs(d.Z) / d.Magnitude));
        }
        double truth = least * 180 / Math.PI;
        Assert.InRange(measure.UpClearance!.Value.Degrees, 0.9 * truth, truth);
        Assert.True(measure.Tightest.Proven);
        Assert.True(measure.Tightest.Ratio < 1);
    }

    // OCCT #1630's cubic: the corrected Frenet frame's binormal flips half-way, and the minimal-twist frame (the default) builds
    [Fact]
    public void The_default_frame_sweeps_a_disc_round_occt_1630s_cubic()
    {
        Curve3D cubic = new BezierCurve3D([new Point3D(0, 0, 0), new Point3D(0, 0, 15), new Point3D(15, 15, 15), new Point3D(15, 15, 0)]);
        Wire spine = Wire.FromEdges([Edge.FromCurve(cubic).Value]).Value;
        Wire disc = Disc(Point3D.Origin, new Vector3D(0, 0, 1), 1);
        var swept = Sweeps.Sweep(disc, spine);
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.DoesNotContain(swept.Diagnostics, d => d.Code == ConstructionDiagnostics.SweptWithFrenet);
        // Fitted to 1e-5 (decision 93201, placeholder; 108.904680 at 1e-4). Pappus: pi times the cubic's length, 34.6654317,
        // is 108.9046654: 1.5e-7 of itself under, as 1e-4's was over, both far inside what the fit allows (its area times
        // the tolerance, 2e-3)
        Assert.Equal(108.904649, Volume(swept.Value.Shape), 5);
        Assert.Equal(108.9046654, Volume(swept.Value.Shape), 3e-5);
        Assert.Equal(0, Sweeps.Measure([disc], spine).Value.LargestTwist.Degrees, 3);
    }
}
