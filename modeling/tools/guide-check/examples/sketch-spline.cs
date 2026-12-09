#:package Kerf.Sketching@0.9.0
#:property PublishAot=false
// The guide's "Constrained sketches (Kerf.Sketching)", "Splines": a rectangle whose top is a spline tangent to its sides
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using Kerf.Sketching;
using static Kerf.Modeling.Operations;

// The top runs from the right side's end to the left side's start, a cubic of four control points
var sketch = new ConstrainedSketch(Frame3D.XY)
    .Line("bottom", new(0, 0), new(39, 1))
    .Line("right", new(39, 1), new(40, 19))
    .Spline("top", [new(40, 19), new(41, 31), new(-1, 29), new(1, 21)])
    .Line("left", new(1, 21), new(0, 0))
    .Coincident("c1", "bottom.end", "right.start").Coincident("c2", "right.end", "top.start")
    .Coincident("c3", "top.end", "left.start").Coincident("c4", "left.end", "bottom.start")
    .Horizontal("h", "bottom").Vertical("v1", "right").Vertical("v2", "left")
    .Length("width", "bottom", 40).Length("height", "left", 20).Length("height2", "right", 20)
    .Tangent("t1", "top.start", "right.end").Tangent("t2", "top.end", "left.start")
    .Distance("rise1", "top.start", "top.p1", 10).Distance("rise2", "top.end", "top.p2", 10)
    .Fix("origin", "bottom.start")
    .Point("peak", new(19, 28)).On("on", "peak", "top").HorizontalDistance("middle", "bottom.start", "peak", 20);

Result<SketchSolution> solved = sketch.Solve();
if (!solved.TryGetValue(out var solution)) { Console.WriteLine(solved.Error); return; }
var top = (SketchSpline)solution.Entity("top");
Console.WriteLine("1 top " + string.Join(" ", top.ControlPoints.Select(p => $"({p.X:F6}, {p.Y:F6})")) + " (guide: (40, 20) (40, 30) (0, 30) (0, 20))");
Console.WriteLine($"2 degree {top.Degree}, knots {string.Join(" ", top.Knots)}, degrees of freedom {solution.DegreesOfFreedom} (guide: 3; 0 0 0 0 1 1 1 1; 0)");
Point2D peak = solution.Position("peak");
Console.WriteLine($"3 peak ({peak.X:F6}, {peak.Y:F6}) (guide: 20, 27.5)");
Sketch face = FillOutline(solution.Edges().Select(e => (Shape)e.Edge)).Value;
Part block = Extrude(face, 10).Value;
Console.WriteLine($"4 face {face.Area:F3}, volume {block.Volume:F3} (guide: 1040, 10400)");
try { sketch.Tangent("t3", "top", "right"); }
catch (ArgumentException e) { Console.WriteLine("5 " + e.Message); }

// Expected output (unit 19D2, from Kerf.Sketching built from source, before 0.9.0 is packed; a release saves it as
// expected/0.9.0/sketch-spline.out):
// 1 top (40.000000, 20.000000) (40.000000, 30.000000) (-0.000000, 30.000000) (-0.000000, 20.000000) (guide: (40, 20) (40, 30) (0, 30) (0, 20))
// 2 degree 3, knots 0 0 0 0 1 1 1 1, degrees of freedom 0 (guide: 3; 0 0 0 0 1 1 1 1; 0)
// 3 peak (20.000000, 27.500000) (guide: 20, 27.5)
// 4 face 1040.000, volume 10400.000 (guide: 1040, 10400)
// 5 A spline is tangent only at its ends, not along it: name its end point ('top.start' or 'top.end') and the other curve's end point. (Parameter 'first')
// exit 0
