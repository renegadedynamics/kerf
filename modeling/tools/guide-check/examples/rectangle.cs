#:package Kerf.Sketching@0.8.0
#:property PublishAot=false
// The guide's "Constrained sketches (Kerf.Sketching)": the fully constrained rectangle, a driven dimension, a changed value
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using Kerf.Sketching;
using static Kerf.Modeling.Operations;

// A 40 x 20 rectangle, drawn roughly, then constrained
var sketch = new ConstrainedSketch(Frame3D.XY)
    .Line("bottom", new(0, 0), new(38, 1))
    .Line("right", new(38, 1), new(39, 19))
    .Line("top", new(39, 19), new(1, 21))
    .Line("left", new(1, 21), new(0, 0))
    .Coincident("c1", "bottom.end", "right.start")
    .Coincident("c2", "right.end", "top.start")
    .Coincident("c3", "top.end", "left.start")
    .Coincident("c4", "left.end", "bottom.start")
    .Horizontal("h1", "bottom").Horizontal("h2", "top")
    .Vertical("v1", "left").Vertical("v2", "right")
    .Length("width", "bottom", 40)
    .Length("height", "left", 20)
    .Fix("origin", "bottom.start")
    .Distance("diagonal", "bottom.start", "top.start");   // no value: driven, measured after the solve

Result<SketchSolution> solved = sketch.Solve();
if (!solved.TryGetValue(out var solution)) { Console.WriteLine(solved.Error); return; }
Point2D corner = solution.Position("top.start");
Console.WriteLine($"1 top.start ({corner.X:F6}, {corner.Y:F6}) (guide: 40, 20)");
Console.WriteLine($"2 diagonal {solution.Measure("diagonal").Distance!.Value:F3}; driven values {string.Join(", ", solution.DrivenValues.Select(d => $"{d.Id} {d.Distance!.Value:F3}"))} (guide: 44.721)");
Console.WriteLine($"3 steps {solution.Iterations}, max residual {solution.MaximumResidual:G3}, {solution.Residuals.Length} residuals, {solution.Diagnostics.Length} issues");

Shape[] edges = [.. solution.Edges().Select(e => (Shape)e.Edge)];
Sketch face = FillOutline(edges).Value;
Console.WriteLine($"4 face {face.Area:F3} (guide: 800)");
Part plate = Extrude(face, 5).Value;
Console.WriteLine($"5 plate {plate.Volume:F3} (guide: 4000)");

// A new value: a new sketch, solved from where the last solve left it
SketchSolution wider = solution.Sketch.WithValue("width", 50).Solve().Value;
Point2D widerCorner = wider.Position("top.start");
Console.WriteLine($"6 wider top.start ({widerCorner.X:F6}, {widerCorner.Y:F6}), face {FillOutline(wider.Edges().Select(e => (Shape)e.Edge)).Value.Area:F3} (guide: 50, 20; 1000)");
Console.WriteLine($"7 the first sketch still has width {sketch.Constraint("width").Distance} (guide: 40)");
// The solution's geometry by id
var bottom = (SketchLine)solution.Entity("bottom");
Console.WriteLine($"8 bottom from ({bottom.Start.X:F3}, {bottom.Start.Y:F3}) to ({bottom.End.X:F3}, {bottom.End.Y:F3}), length {bottom.Length:F3} (guide: 0,0 to 40,0, 40)");
