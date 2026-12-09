#:package Kerf.Sketching@0.8.0
#:property PublishAot=false
// The guide's "Constrained sketches (Kerf.Sketching)": what a solve reports when a sketch can't be solved, and misuse
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using Kerf.Sketching;
using static Kerf.Modeling.Operations;

var rectangle = new ConstrainedSketch(Frame3D.XY)
    .Line("bottom", new(0, 0), new(38, 1)).Line("right", new(38, 1), new(39, 19))
    .Line("top", new(39, 19), new(1, 21)).Line("left", new(1, 21), new(0, 0))
    .Coincident("c1", "bottom.end", "right.start").Coincident("c2", "right.end", "top.start")
    .Coincident("c3", "top.end", "left.start").Coincident("c4", "left.end", "bottom.start")
    .Horizontal("h1", "bottom").Horizontal("h2", "top").Vertical("v1", "left").Vertical("v2", "right")
    .Length("width", "bottom", 40).Length("height", "left", 20).Fix("origin", "bottom.start");

// Conflicting: the top can't be 41 when the bottom is 40
Result<SketchSolution> conflict = rectangle.Length("topLength", "top", 41).Solve();
Console.WriteLine($"1 conflict: success {conflict.IsSuccess}, {conflict.Error!.Code}");
Console.WriteLine($"   {conflict.Error.Message}");
if (conflict.TryGetInvalid(out var reached))
{
    foreach (var issue in reached.Diagnostics) Console.WriteLine($"   issue {issue.Severity} {issue.Code}: ids {string.Join(", ", issue.Ids)}");
    Console.WriteLine($"   reached: max residual {reached.MaximumResidual:G3}, top.start ({reached.Position("top.start").X:F3}, {reached.Position("top.start").Y:F3})");
}

// Unsatisfied: every equation holds, but the point lies beyond the rail's ends
Result<SketchSolution> beyond = new ConstrainedSketch()
    .Line("rail", new(0, 0), new(40, 0)).Fix("held", "rail")
    .Point("p", new(50, 1)).On("onRail", "p", "rail", withinEnds: true)
    .Solve();
Console.WriteLine($"2 beyond: {beyond.Error!.Code}");
Console.WriteLine($"   {beyond.Error.Message}");

// Degenerate: a line made of no length
Result<SketchSolution> collapsed = new ConstrainedSketch()
    .Line("l", new(0, 0), new(5, 0)).Length("zero", "l", 0)
    .Solve();
Console.WriteLine($"3 collapsed: {collapsed.Error!.Code}");
Console.WriteLine($"   {collapsed.Error.Message}");

// Under-constrained: solves, the free parts staying as near the drawing as they can
SketchSolution loose = rectangle.Remove("origin").Remove("width").Solve().Value;
Point2D start = loose.Position("bottom.start"), end = loose.Position("bottom.end");
Console.WriteLine($"4 loose: success; bottom from ({start.X:F3}, {start.Y:F3}) to ({end.X:F3}, {end.Y:F3}), {loose.Diagnostics.Length} issues");

// Misuse throws
try { rectangle.Coincident("c9", "bottom.end", "nowhere.start"); }
catch (ArgumentException e) { Console.WriteLine($"5 misuse: {e.GetType().Name}: {e.Message}"); }
try { rectangle.Length("width", "top", 10); }
catch (ArgumentException e) { Console.WriteLine($"6 taken id: {e.GetType().Name}: {e.Message}"); }
