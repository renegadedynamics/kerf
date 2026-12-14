// The loft's throws on legitimate input (lane FA, decisions 90301 to 90304): a centerline that stops (coincident poles),
// knots a few ulps apart at a high degree, the safety net that turns a fault into kerf.engine-fault, and the inversion of a
// rail's arc length across a degree-1 corner inside an even cell. Each checked against geometry computed here, from the
// poles or the lines, not by the code under test.
using System.Reflection;
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class LoftThrowsTests
{
    // The loft-hang review's "stall:deg:count" wave: poles (0.25i, 0, amp·sin 0.3i), the middle one repeated degree + 1
    // times in all, uniform clamped knots
    private static Point3D Wave(int i, double amp) => new(0.25 * i, 0, amp * Math.Sin(0.3 * i));

    private static (Curve Path, Point3D[] Poles) Stall(int degree, int count, double amp)
    {
        var poles = Enumerable.Range(0, count).Select(i => Wave(i < count / 2 ? i : i < count / 2 + degree ? count / 2 : i - degree, amp)).ToArray();
        var spans = count - degree;
        var knots = Enumerable.Range(0, spans + 1).Select(i => (double)i / spans).ToArray();
        var mults = Enumerable.Range(0, spans + 1).Select(i => i == 0 || i == spans ? degree + 1 : 1).ToArray();
        var edge = ShapeFactory.FromCurve(new BSplineCurve3D(poles, knots, mults, degree)).Value;
        return (new Curve([edge]), poles);
    }

    private static Result<LoftedPart> Along(Curve path, double radius) =>
        Loft([.. new[] { 0.0, 1.0 }.Select(f => (Shape)(path.PlacementAt(f) * new Circle(radius)).Faces()[0])], new ModelLoftOptions { Centerline = path });

    [Fact]
    public void A_centerline_that_stops_and_turns_is_refused_as_a_corner_of_its_one_sided_tangents()
    {
        // stall:3:30: poles 15 to 18 at one place Q. The span before is P14 Q Q Q, a straight line into Q along Q − P14; the
        // span after Q Q Q P19, straight out along P19 − Q; the span between is the point Q. Before decision 90301 it threw
        // "vector has zero norm" (Piece.Tangent at the knot)
        var (path, poles) = Stall(3, 30, 0.5);
        var made = Along(path, 1);
        Assert.True(made.IsFailure);
        var error = made.Error!;
        Assert.Equal(ModelingDiagnostics.LoftCenterlineCorner, error.Code);
        var (into, outOf) = (poles[15] - poles[14], poles[19] - poles[15]);
        var expected = Math.Atan2(into.Cross(outOf).Magnitude, into.Dot(outOf));
        Assert.InRange(expected, 0.17, 0.175);
        Assert.Equal(expected, LoftEndsTests.Value(error, "angle"), 1e-9);
        Assert.Equal(poles[15].X, LoftEndsTests.Value(error, "x"), 1e-12);
        Assert.Equal(poles[15].Z, LoftEndsTests.Value(error, "z"), 1e-12);
    }

    [Theory]
    [InlineData(3, 0.0)]
    [InlineData(5, 0.0)]
    [InlineData(5, 0.5)]
    public void A_centerline_that_stops_is_refused_where_it_stops_not_thrown(int degree, double amp)
    {
        // A stop that goes on the same way (amp 0: all poles on the x axis) is refused as a stop, as the kernel's
        // MinimalTwist frames can't be taken there; at degree 5 the knot isn't one the loft's faces are cut at (C4), and a
        // stop there threw from the frames too (decision 90301). With the wave, degree 5 turns the same corner as degree 3
        var (path, poles) = Stall(degree, 30, amp);
        var made = Along(path, 1);
        Assert.True(made.IsFailure);
        var error = made.Error!;
        Assert.Equal(amp == 0 ? ModelingDiagnostics.LoftCenterlineAmbiguous : ModelingDiagnostics.LoftCenterlineCorner, error.Code);
        Assert.Equal(poles[15].X, LoftEndsTests.Value(error, "x"), 1e-12);
        Assert.Equal(poles[15].Z, LoftEndsTests.Value(error, "z"), 1e-12);
        if (amp != 0)
        {
            var (into, outOf) = (poles[15] - poles[14], poles[15 + degree + 1] - poles[15]);
            Assert.Equal(Math.Atan2(into.Cross(outOf).Magnitude, into.Dot(outOf)), LoftEndsTests.Value(error, "angle"), 1e-9);
        }
    }

    [Fact]
    public void A_degree_25_centerline_with_knots_five_ulps_apart_is_lofted()
    {
        // ulp5:25:60: every other interior knot moved to 5 ulps past the one before it. Before decision 90302 the Bézier
        // conversion of the curvature bound read past the poles (Geom_BSplineCurve::Pole) and the loft threw. Its surface is
        // checked at a radius from the centerline measured here (DistanceTo the centerline's edge)
        const int degree = 25, count = 60;
        var spans = count - degree;
        var knots = Enumerable.Range(0, spans + 1).Select(i => (double)i / spans).ToArray();
        for (int i = 2; i < knots.Length - 1; i += 2)
        {
            var x = knots[i - 1];
            for (int q = 0; q < 5; q++)
                x = Math.BitIncrement(x);
            knots[i] = x;
        }
        var mults = Enumerable.Range(0, spans + 1).Select(i => i == 0 || i == spans ? degree + 1 : 1).ToArray();
        var spline = new BSplineCurve3D([.. Enumerable.Range(0, count).Select(i => Wave(i, 0.5))], knots, mults, degree);
        var path = new Curve([ShapeFactory.FromCurve(spline).Value]);
        var made = Along(path, 1);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Part.IsValid);
        var center = ((IShape)path).AsShape();
        foreach (var face in made.Value.Part.Faces())
            if (face.TryGetSurface(out var surface) && surface is BSplineSurface b)
                for (int j = 0; j <= 6; j++)
                    for (int i = 0; i <= 6; i++)
                    {
                        var (u0, u1, v0, v1) = (b.UKnotSequence[0], b.UKnotSequence[^1], b.VKnotSequence[0], b.VKnotSequence[^1]);
                        Assert.Equal(1, center.DistanceTo(b.Evaluate(u0 + (u1 - u0) * i / 6, v0 + (v1 - v0) * j / 6)), 1e-6);
                    }
    }

    [Fact]
    public void A_fault_inside_the_loft_is_a_failure_and_misuse_still_throws()
    {
        // The net (decision 90303): the kernel's own failure (a zero vector normalized), a kernel argument refusal and a
        // bug's kind become kerf.engine-fault; the layer's own failure passes as it is; misuse and cancellation still throw
        var zero = Assert.Throws<ModelingException>(() => ControlledLoft.Netted<int>(() => { _ = new Vector3D(0, 0, 0).Normalized(); return 0; }));
        Assert.Equal(DiagnosticCode.EngineFault, zero.Diagnostics[0].Code);
        Assert.Contains("vector has zero norm", zero.Diagnostics[0].Message);
        var nul = Assert.Throws<ModelingException>(() => ControlledLoft.Netted<int>(() => throw new NullReferenceException()));
        Assert.Equal(DiagnosticCode.EngineFault, nul.Diagnostics[0].Code);
        Assert.Throws<ArgumentException>(() => ControlledLoft.Netted<int>(() => throw new ArgumentException("misuse")));
        Assert.Throws<ArgumentOutOfRangeException>(() => ControlledLoft.Netted<int>(() => throw new ArgumentOutOfRangeException("misuse")));
        Assert.Throws<OperationCanceledException>(() => ControlledLoft.Netted<int>(() => throw new OperationCanceledException()));
        // Through Loft: an interpolation not one of its values is misuse, thrown as before
        var sections = new[] { (Shape)LoftEndsTests.Circle(1, 0), LoftEndsTests.Circle(1, 5) };
        Assert.Throws<ArgumentOutOfRangeException>(() => Loft(sections, new ModelLoftOptions { Interpolation = (LoftInterpolation)99 }));
    }

    [Fact]
    public void A_degree_1_rail_s_arc_length_is_inverted_across_its_corners_inside_even_cells()
    {
        // LoftEndsTests' rail: straight, x = 10, z from 0 to 30 through eight points, its knot steps alternating 1 and 10,
        // so its speed jumps tenfold at every knot, inside the 32 even cells of a rail's table. Before decision 90304 TAt
        // missed by up to 0.052 mm there with no error; the point at arc length s is at z = s exactly
        const int count = 8;
        var heights = Enumerable.Range(0, count).Select(i => 30.0 * i / (count - 1)).ToArray();
        var steps = new List<double> { 0 };
        for (int i = 1; i < count; i++)
            steps.Add(steps[^1] + (i % 2 == 1 ? 1 : 10));
        List<double> knots = [0, 0, .. steps.Skip(1).Take(count - 2).Select(t => t / steps[^1]), 1, 1];
        var rail = new BSpline(heights.Select(z => new Point3D(10, 0, z)), knots, 1);
        var wire = ((IShape)rail).AsShape().Wires()[0];
        var read = typeof(ControlledLoft).GetMethod("ReadWire", BindingFlags.NonPublic | BindingFlags.Static)!;
        var section = read.Invoke(null, [wire, (Shape)wire, -1, -1, true, false])!;
        var piece = ((System.Collections.IList)section.GetType().GetProperty("Pieces")!.GetValue(section)!)[0]!;
        var (tAt, at) = (piece.GetType().GetMethod("TAt")!, piece.GetType().GetMethod("At")!);
        double worst = 0;
        for (int k = 1; k < 300; k++)
        {
            var s = 30.0 * k / 300;
            var t = (double)tAt.Invoke(piece, [s, LoftPairing.ArcLength])!;
            worst = Math.Max(worst, Math.Abs(((Point3D)at.Invoke(piece, [t])!).Z - s));
        }
        Assert.True(worst < 1e-8, $"worst miss {worst}");
    }
}
