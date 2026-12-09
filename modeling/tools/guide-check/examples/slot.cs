#:package Kerf.Sketching@0.8.0
#:property PublishAot=false
// The guide's "Constrained sketches (Kerf.Sketching)": a slot, two lines and two arcs tangent at their ends
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using Kerf.Sketching;
using static Kerf.Modeling.Operations;

// Arcs run counter-clockwise from start to end: the right one up its right side, the left one down its left
var slot = new ConstrainedSketch(Frame3D.XY)
    .Line("bottom", new(1, -4), new(29, -5))
    .Arc("right", new(31, 1), new(29, -5), new(30, 6))
    .Line("top", new(30, 6), new(0, 4))
    .Arc("left", new(0, 0), new(0, 4), new(1, -4))
    .Coincident("c1", "bottom.end", "right.start").Tangent("t1", "bottom.end", "right.start")
    .Coincident("c2", "right.end", "top.start").Tangent("t2", "right.end", "top.start")
    .Coincident("c3", "top.end", "left.start").Tangent("t3", "top.end", "left.start")
    .Coincident("c4", "left.end", "bottom.start").Tangent("t4", "left.end", "bottom.start")
    .Horizontal("level", "bottom")
    .Equal("same", "left", "right")
    .Fix("origin", "left.center")
    .Radius("radius", "left", 5)
    .Distance("centres", "left.center", "right.center", 30);

Result<SketchSolution> solved = slot.Solve();
if (!solved.TryGetValue(out var solution)) { Console.WriteLine(solved.Error); return; }
var right = (SketchArc)solution.Entity("right");
Console.WriteLine($"1 right arc centre ({right.Center.X:F6}, {right.Center.Y:F6}), radius {right.Radius:F6}, sweep {right.SweepAngle:F6} (guide: 30, 0; 5; 180)");
Point2D topStart = solution.Position("top.start");
Console.WriteLine($"2 top.start ({topStart.X:F6}, {topStart.Y:F6}) (guide: 30, 5)");
Sketch face = FillOutline(solution.Edges().Select(e => (Shape)e.Edge)).Value;
Console.WriteLine($"3 face {face.Area:F3} (guide: 378.540, 30 x 10 + 25 pi)");
Console.WriteLine($"4 steps {solution.Iterations}, max residual {solution.MaximumResidual:G3}");
