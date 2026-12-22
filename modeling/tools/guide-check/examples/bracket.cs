#:package Kerf.Sketching@0.8.0
#:property PublishAot=false
// The guide's "Constrained sketches (Kerf.Sketching)": an L bracket, with driven dimensions
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using Kerf.Sketching;
using static Kerf.Modeling.Operations;

var bracket = new ConstrainedSketch(Frame3D.XY)
    .Line("base", new(0, 0), new(58, 1))
    .Line("toe", new(58, 1), new(59, 11))
    .Line("ledge", new(59, 11), new(11, 9))
    .Line("wall", new(11, 9), new(9, 39))
    .Line("cap", new(9, 39), new(1, 41))
    .Line("back", new(1, 41), new(0, 0))
    .Coincident("c1", "base.end", "toe.start")
    .Coincident("c2", "toe.end", "ledge.start")
    .Coincident("c3", "ledge.end", "wall.start")
    .Coincident("c4", "wall.end", "cap.start")
    .Coincident("c5", "cap.end", "back.start")
    .Coincident("c6", "back.end", "base.start")
    .Horizontal("h1", "base").Horizontal("h2", "ledge").Horizontal("h3", "cap")
    .Vertical("v1", "toe").Vertical("v2", "wall").Vertical("v3", "back")
    .Fix("origin", "base.start")
    .Length("width", "base", 60)
    .Length("height", "back", 40)
    .Length("thickness", "toe", 10)
    .Length("wallThickness", "cap", 10)
    .Length("inside", "wall")      // driven
    .Length("shelf", "ledge");     // driven

Result<SketchSolution> solved = bracket.Solve();
if (!solved.TryGetValue(out var solution)) { Console.WriteLine(solved.Error); return; }
Console.WriteLine($"1 driven: {string.Join(", ", solution.DrivenValues.Select(d => $"{d.Id} {d.Distance!.Value:F3}"))} (guide: inside 30, shelf 50)");
Sketch face = FillOutline(solution.Edges().Select(e => (Shape)e.Edge)).Value;
Console.WriteLine($"2 face {face.Area:F3} (guide: 900)");
Console.WriteLine($"3 extruded 8: {Extrude(face, 8).Value.Volume:F3} (guide: 7200)");
// A driven dimension made to drive, and the one it now fixes made driven
SketchSolution taller = solution.Sketch.AsDriven("height").WithValue("inside", 50).Solve().Value;
Console.WriteLine($"4 height now {taller.Measure("height").Distance!.Value:F3}, face {FillOutline(taller.Edges().Select(e => (Shape)e.Edge)).Value.Area:F3} (guide: 60, 1100)");
