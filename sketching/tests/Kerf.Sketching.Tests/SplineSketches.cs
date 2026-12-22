namespace Kerf.Sketching.Tests;

/// <summary>Sketches with splines (unit 19D2), drawn roughly, written fresh for these tests, each fully constrained.</summary>
internal static class SplineSketches
{
    /// <summary>
    /// A 40 × 20 rectangle whose top is a cubic spline of one span bulging up, tangent to the sides at its ends, its inner
    /// control points 10 above its ends: solved, start (40, 20), p1 (40, 30), p2 (0, 30), end (0, 20). The face is the
    /// rectangle's 800 mm² and the 240 mm² between the spline and its chord (worked in SplineTests): 1040 mm².
    /// </summary>
    public static ConstrainedSketch Profile() => new ConstrainedSketch()
        .Line("bottom", new(0.4, -0.3), new(39.2, 0.6)).Line("right", new(39.2, 0.6), new(40.5, 19.4))
        .Spline("top", [new(40.5, 19.4), new(41, 31), new(-1, 29), new(0.6, 20.7)])
        .Line("left", new(0.6, 20.7), new(0.4, -0.3))
        .Coincident("c1", "bottom.end", "right.start").Coincident("c2", "right.end", "top.start")
        .Coincident("c3", "top.end", "left.start").Coincident("c4", "left.end", "bottom.start")
        .Horizontal("h", "bottom").Vertical("v1", "right").Vertical("v2", "left")
        .Length("width", "bottom", 40).Length("height", "left", 20).Length("height2", "right", 20)
        .Tangent("t1", "top.start", "right.end").Tangent("t2", "top.end", "left.start")
        .Distance("rise1", "top.start", "top.p1", 10).Distance("rise2", "top.end", "top.p2", 10)
        .Fix("origin", "bottom.start", new(0, 0));

    /// <summary>
    /// A quarter arc of radius 10 about the origin, from (10, 0) to (0, 10), and a cubic spline of two spans leaving its end
    /// along its tangent, the leg 6 long, its last three control points fixed; a point on the spline 10 to the right of its end.
    /// </summary>
    public static ConstrainedSketch OnSpline() => new ConstrainedSketch()
        .Arc("a", new(0.2, -0.3), new(9.6, 0.4), new(0.5, 10.3))
        .Spline("s", [new(0.3, 10.2), new(-5, 10.5), new(-12, 14), new(-18, 8), new(-25, 9)])
        .Point("m", new(-14, 12))
        .Fix("centre", "a.center", new(0, 0)).Radius("r", "a", 10).SweepAngle("quarter", "a", Angle.FromDegrees(90)).Horizontal("level", "a.center", "a.start")
        .Coincident("join", "s.start", "a.end").Tangent("smooth", "s.start", "a.end").Distance("leg", "s.start", "s.p1", 6)
        .Fix("f2", "s.p2").Fix("f3", "s.p3").Fix("f4", "s.end")
        .On("on", "m", "s").HorizontalDistance("across", "s.end", "m", 10);
}
