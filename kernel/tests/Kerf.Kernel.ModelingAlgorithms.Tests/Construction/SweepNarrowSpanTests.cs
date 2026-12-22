// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.Construction;

/// <summary>
/// Lane KMU, review (F1; decision 99507, placeholder): sweeps whose fitted faces end in knot spans far narrower than the
/// crossing check's inset. The check's grid put its first (last) sample past its neighbours there, the cells' boxes came
/// out inverted, and walking such a box threw an ArgumentException out of the sweep.
/// </summary>
public class SweepNarrowSpanTests
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static BezierCurve3D B(params Point3D[] poles) => new(poles);

    // At rest at (10, 10, 3), the curvature finite there
    private static readonly BezierCurve3D IntoRest = B(P(0, 0, 0), P(8, 0, 0), P(10, 5, 1.5), P(10, 8, 2.4), P(10, 10, 3), P(10, 10, 3));

    private static Curve3D[] Path(string name) => name switch
    {
        // (20t, 8t³, 4t⁴): the curvature vanishes at the start, where the Frenet frame isn't defined
        "inflection at the start" => [B(P(0, 0, 0), P(5, 0, 0), P(10, 0, 0), P(15, 2, 0), P(20, 8, 4))],
        "rests at a joint" => [IntoRest, B(P(10, 10, 3), P(10, 10, 3), P(10, 12, 3.6), P(10, 15, 4.5), P(9, 20, 5), P(4, 24, 5))],
        // The same end over a range of a thousandth
        "short range" => [new BSplineCurve3D([.. Enumerable.Range(1, 6).Select(IntoRest.Pole)], [5, 5.001], [6, 6], 5)],
        "line, then from rest" => [B(P(-10, 0, 0), P(0, 0, 0)), B(P(0, 0, 0), P(0, 0, 0), P(2, 0, 0), P(5, 0, 0), P(9, 1, 1), P(10, 5, 1.5))],
        _ => throw new ArgumentException(name),
    };

    private static Wire Section(bool round, Point3D at, double scale)
    {
        // Every path here sets off along X
        var frame = new Frame3D(at, Direction3D.UnitX);
        Vector3D x = new(frame.XDirection.X, frame.XDirection.Y, frame.XDirection.Z), y = new(frame.YDirection.X, frame.YDirection.Y, frame.YDirection.Z);
        Point3D Q(double a, double b) => at + (x * a + y * b) * scale;
        return round ? Wire.FromEdges([Edge.Circle(new Circle3D(frame, 0.5 * scale)).Value]).Value
                     : Wire.Polygon([Q(-0.5, -0.3), Q(0.5, -0.3), Q(0.5, 0.3), Q(-0.5, 0.3)], true).Value;
    }

    private static Result<ShapeWithHistory<Shape>> Sweep(string path, bool round, SweepFrame frame, double scale)
    {
        Curve3D[] curves = [.. Path(path).Select(c => (Curve3D)c.Transformed(Transform3D.Scale(Point3D.Origin, scale)))];
        return Sweeps.Sweep(Section(round, curves[0].Evaluate(curves[0].FirstParameter), scale),
                            Wire.FromEdges(curves.Select(c => Edge.FromCurve(c).Value)).Value,
                            new SweepOptions { Frame = frame, TryOtherFrames = false, Tolerance = Math.Max(1e-5 * scale, 1e-7) });
    }

    [Theory]
    [InlineData("rests at a joint", false, SweepFrame.CorrectedFrenet, 1.0)]
    [InlineData("line, then from rest", false, SweepFrame.Frenet, 1.0)]
    [InlineData("inflection at the start", true, SweepFrame.CorrectedFrenet, 1.0)]
    public void Faces_crossing_in_a_narrow_span_are_refused_not_thrown(string path, bool round, SweepFrame frame, double scale)
    {
        var swept = Sweep(path, round, frame, scale);
        Assert.Equal("construction.sweep-folds", swept.Error?.Code.Value);
    }

    // The other side: on this path the only crossing was the grid's own, whose end cells doubled back over their
    // neighbours. The face is right to its end: each section on the circle about the path, square to it, and none behind
    // the last
    [Theory]
    [InlineData(SweepFrame.MinimalTwist)]
    [InlineData(SweepFrame.CorrectedFrenet)]
    public void A_face_clear_of_itself_to_its_narrow_last_span_builds(SweepFrame frame)
    {
        const double Scale = 1000, Radius = 0.5 * Scale;
        var swept = Sweep("short range", true, frame, Scale);
        Assert.True(swept.IsSuccess, swept.Error?.ToString());
        Shape made = swept.Value.Shape;

        var path = (Curve3D)Path("short range")[0].Transformed(Transform3D.Scale(Point3D.Origin, Scale));
        double first = path.FirstParameter, last = path.LastParameter, range = last - first;
        var side = Assert.Single(made.AllFaces().Select(f => Tool.Surface(f)).OfType<BSplineSurface>());
        side.ParameterBounds(out double u0, out double u1, out _, out _);
        Assert.True(side.VKnots.Reverse().Skip(1).First() > last - 1e-4 * range, "the fit has no narrow last span: the case tests nothing");

        // Evenly over the range, then ever closer to its end, to 1e-9 of it (closer in, the path's tangent is rounding)
        double[] gaps = [.. Enumerable.Range(0, 200).Select(i => range * (1 - i / 200.0)), .. Enumerable.Range(0, 140).Select(i => range * Math.Pow(10, -2.35 - 0.0475 * i))];
        double length = 0;
        Point3D before = path.Evaluate(first);
        for (int i = 1; i <= 20000; i++)
        {
            Point3D at = path.Evaluate(first + range * i / 20000);
            length += before.DistanceTo(at);
            before = at;
        }

        for (int j = 0; j < 12; j++)
        {
            double u = u0 + (u1 - u0) * j / 12;
            Point3D? previous = null;
            foreach (double gap in gaps)
            {
                double v = last - gap;
                Point3D x = side.Evaluate(u, v);
                Vector3D along = path.DN(v, 1).Normalized(), outward = new(path.Evaluate(v), x);
                Assert.Equal(Radius, outward.Magnitude, 1e-4);
                Assert.Equal(0, outward.Dot(along), 1e-2);
                // By more than rounding (1e-9 of the size)
                Assert.True(previous is not { } p || new Vector3D(p, x).Dot(along) > -1e-6, $"behind the last section at {gap / range:G3} of the range from the end");
                previous = x;
            }
        }

        Assert.Equal(Math.PI * Radius * Radius * length, made.IntegrateVolume().Value, 1e-6 * Math.PI * Radius * Radius * length);
    }
}
