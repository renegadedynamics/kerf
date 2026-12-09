#:package Kerf.Sketching@0.8.0
#:property PublishAot=false
// The guide's "Constrained sketches (Kerf.Sketching)": a rounded rectangle, four lines and four corner arcs
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using Kerf.Sketching;
using static Kerf.Modeling.Operations;

// Round the outline counter-clockwise: each corner arc from the end of one side to the start of the next
var rounded = new ConstrainedSketch(Frame3D.XY)
    .Line("bottom", new(5, 0), new(54, 1)).Arc("br", new(55, 6), new(54, 1), new(60, 6))
    .Line("right", new(60, 6), new(61, 34)).Arc("tr", new(55, 34), new(61, 34), new(55, 40))
    .Line("top", new(55, 40), new(6, 41)).Arc("tl", new(5, 35), new(6, 41), new(0, 35))
    .Line("left", new(0, 35), new(1, 5)).Arc("bl", new(6, 6), new(1, 5), new(5, 0));
// The joints: each end coincident with the next, and tangent there
string[] chain = ["bottom", "br", "right", "tr", "top", "tl", "left", "bl"];
for (int i = 0; i < chain.Length; i++)
{
    string from = $"{chain[i]}.end", to = $"{chain[(i + 1) % chain.Length]}.start";
    rounded = rounded.Coincident($"joint{i}", from, to).Tangent($"smooth{i}", from, to);
}
rounded = rounded
    .Horizontal("h1", "bottom").Horizontal("h2", "top")
    .Vertical("v1", "left").Vertical("v2", "right")
    .Equal("e1", "bl", "br").Equal("e2", "bl", "tr").Equal("e3", "bl", "tl")
    .Radius("corner", "bl", 5)
    .Fix("origin", "bl.center", new(5, 5))
    .HorizontalDistance("width", "left.start", "right.start", 60)
    .VerticalDistance("height", "bottom.start", "top.start", 40);

Result<SketchSolution> solved = rounded.Solve();
if (!solved.TryGetValue(out var solution)) { Console.WriteLine(solved.Error); return; }
var tr = (SketchArc)solution.Entity("tr");
Console.WriteLine($"1 tr centre ({tr.Center.X:F6}, {tr.Center.Y:F6}), radius {tr.Radius:F6}, sweep {tr.SweepAngle:F6} (guide: 55, 35; 5; 90)");
Sketch face = FillOutline(solution.Edges().Select(e => (Shape)e.Edge)).Value;
Console.WriteLine($"2 face {face.Area:F3} (guide: 2378.540, 2400 - (4 - pi) 25)");
Console.WriteLine($"3 compare build123d's RectangleRounded: {new RectangleRounded(60, 40, 5).Area:F3}");
SketchSolution rounder = solution.Sketch.WithValue("corner", 10).Solve().Value;
Console.WriteLine($"4 corner 10: face {FillOutline(rounder.Edges().Select(e => (Shape)e.Edge)).Value.Area:F3} (guide: 2314.159, 2400 - (4 - pi) 100)");
