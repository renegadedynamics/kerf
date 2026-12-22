#:package Kerf.Sketching@0.9.0
#:property PublishAot=false
// The guide's "Constrained sketches (Kerf.Sketching)", "Ellipses and elliptical arcs": an elliptical slot, and a line
// from a point tangent to a turned ellipse
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using Kerf.Sketching;
using static Kerf.Modeling.Operations;

// Two half-ellipses, 6 across and 5 up, joined by lines tangent at the ends of their minor axes, the centres 20 apart.
// Elliptical arcs run counter-clockwise: the right one up its right side, the left one down its left
var slot = new ConstrainedSketch(Frame3D.XY)
    .EllipseArc("right", new(20.4, 0.3), new(26.2, 0.1), 4.8, new(20.2, -5.1), new(19.8, 5.2))
    .Line("top", new(19.8, 5.2), new(0.3, 4.8))
    .EllipseArc("left", new(0.2, -0.1), new(-5.7, 0.4), 5.3, new(0.3, 4.8), new(-0.2, -4.9))
    .Line("bottom", new(-0.2, -4.9), new(20.2, -5.1))
    .Coincident("c1", "bottom.end", "right.start").Tangent("t1", "bottom.end", "right.start")
    .Coincident("c2", "right.end", "top.start").Tangent("t2", "right.end", "top.start")
    .Coincident("c3", "top.end", "left.start").Tangent("t3", "top.end", "left.start")
    .Coincident("c4", "left.end", "bottom.start").Tangent("t4", "left.end", "bottom.start")
    .Horizontal("level", "bottom").Horizontal("hl", "left").Horizontal("hr", "right")
    .Fix("origin", "left.center", new(0, 0))
    .MajorRadius("al", "left", 6).MinorRadius("bl", "left", 5)
    .MajorRadius("ar", "right", 6).MinorRadius("br", "right", 5)
    .Distance("centres", "left.center", "right.center", 20);

Result<SketchSolution> solved = slot.Solve();
if (!solved.TryGetValue(out var solution)) { Console.WriteLine(solved.Error); return; }
var right = (SketchEllipseArc)solution.Entity("right");
Console.WriteLine($"1 right centre ({right.Center.X:F6}, {right.Center.Y:F6}), major end ({right.MajorAxisEnd.X:F6}, {right.MajorAxisEnd.Y:F6}), radii {right.MajorRadius:F6} {right.MinorRadius:F6} (guide: 20, 0; 26, 0; 6, 5)");
Point2D topStart = solution.Position("top.start");
Console.WriteLine($"2 top.start ({topStart.X:F6}, {topStart.Y:F6}) (guide: 20, 5), freedoms {solution.DegreesOfFreedom}, issues {solution.Diagnostics.Length}");
Sketch face = FillOutline(solution.Edges().Select(e => (Shape)e.Edge)).Value;
Console.WriteLine($"3 face {face.Area:F3} (guide: 294.248, 20 x 10 + 30 pi); extruded 3: {Extrude(face, 3).Value.Volume:F3} (guide: 882.743)");
Console.WriteLine($"4 steps {solution.Iterations}, max residual {solution.MaximumResidual:G3}");

// An ellipse (a = 10, b = 4) at (20, 0), its major axis at 30° to a fixed line, and a line from that line's start
// tangent to it, ending at a point on it
var tangent = new ConstrainedSketch(Frame3D.XY)
    .Line("ref", new(0, 0), new(10, 0)).Fix("fr", "ref")
    .Ellipse("e", new(20.5, 0.4), new(28, 5.5), 3).Fix("o", "e.center", new(20, 0))
    .Angle("ang", "ref", "e", Angle.FromDegrees(30)).MajorRadius("a", "e", 10).MinorRadius("b", "e", 4)
    .Line("l", new(0.2, 0.1), new(16, 9)).Coincident("c", "ref.start", "l.start").Tangent("t", "l", "e")
    .Point("p", new(27, 8)).On("on", "p", "e").Coincident("touch", "l.end", "p")
    .Angle("measured", "ref", "l");
SketchSolution touching = tangent.Solve().Value;
Point2D p = touching.Position("p");
Console.WriteLine($"5 touches at ({p.X:F6}, {p.Y:F6}) (guide: 23.485064, 5.744563), at {touching.Measure("measured").Angle!.Value.Degrees:F6}° (guide: 13.744945), freedoms {touching.DegreesOfFreedom}");
Edge ellipse = touching.Edge("e");
Console.WriteLine($"6 the ellipse's edge {ellipse.GeometryKind}, its face {FillOutline(ellipse).Value.Area:F3} (guide: 125.664, 40 pi); extruded 5: {Extrude(FillOutline(ellipse).Value, 5).Value.Volume:F3} (guide: 628.319)");
