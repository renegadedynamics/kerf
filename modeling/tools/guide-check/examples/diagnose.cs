#:package Kerf.Sketching@0.8.0
#:property PublishAot=false
// The guide's section 10, "What a solve tells you" and "Dragging": run on the 0.8.0 packages
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using Kerf.Sketching;
using static Kerf.Modeling.Operations;

var loose = new ConstrainedSketch(Frame3D.XY)
    .Line("bottom", new(0, 0), new(38, 1)).Line("right", new(38, 1), new(39, 19))
    .Line("top", new(39, 19), new(1, 21)).Line("left", new(1, 21), new(0, 0))
    .Coincident("c1", "bottom.end", "right.start").Coincident("c2", "right.end", "top.start")
    .Coincident("c3", "top.end", "left.start").Coincident("c4", "left.end", "bottom.start")
    .Horizontal("h1", "bottom").Horizontal("h2", "top").Vertical("v1", "left").Vertical("v2", "right")
    .Length("width", "bottom", 40).Fix("origin", "bottom.start");               // no height yet

SketchSolution s = loose.Solve().Value;
Console.WriteLine($"1 degrees of freedom {s.DegreesOfFreedom}, fully constrained {s.IsFullyConstrained}");
foreach (var f in s.FreeEntities) Console.WriteLine($"   free {f.Id}: {string.Join(", ", f.Coordinates)}");

var full = loose.Length("height", "left", 20);
SketchSolution done = full.Solve().Value;
Console.WriteLine($"2 with the height: degrees of freedom {done.DegreesOfFreedom}, fully constrained {done.IsFullyConstrained}");

var twice = full.Length("topLength", "top", 40);                                 // follows from the rest
var r = twice.Solve();
Console.WriteLine($"3 redundant: success {r.IsSuccess}; " + string.Join("; ", r.Diagnostics.Select(d => $"{d.Code}: {d.Message}")));

var dragged = loose.Solve(new SketchSolveOptions { Drags = [new SketchDrag("top.start", new Point2D(45, 25))] });
var t = dragged.Value.Position("top.start");
Console.WriteLine($"4 drag top.start towards (45, 25): at ({t.X:F3}, {t.Y:F3}), degrees of freedom {dragged.Value.DegreesOfFreedom}");
var quick = loose.Solve(new SketchSolveOptions { Drags = [new SketchDrag("top.start", new Point2D(45, 25))], Diagnose = false });
Console.WriteLine($"5 without diagnostics: degrees of freedom {quick.Value.DegreesOfFreedom}, same point {quick.Value.Position("top.start") == t}");
