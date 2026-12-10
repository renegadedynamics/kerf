#:package Kerf.Sketching@0.8.0
#:property PublishAot=false
// The guide's "Constrained sketches (Kerf.Sketching)": a hexagon from one radius and equal sides
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using Kerf.Sketching;
using static Kerf.Modeling.Operations;

// Six sides drawn roughly round a circle; the circle is only a guide for the corners
var hexagon = new ConstrainedSketch(Frame3D.XY)
    .Circle("pitch", new(0, 0), 19)
    .Line("s1", new(-9, -18), new(11, -17))
    .Line("s2", new(11, -17), new(21, 1))
    .Line("s3", new(21, 1), new(10, 18))
    .Line("s4", new(10, 18), new(-11, 17))
    .Line("s5", new(-11, 17), new(-20, -1))
    .Line("s6", new(-20, -1), new(-9, -18))
    .Coincident("c1", "s1.end", "s2.start").Coincident("c2", "s2.end", "s3.start")
    .Coincident("c3", "s3.end", "s4.start").Coincident("c4", "s4.end", "s5.start")
    .Coincident("c5", "s5.end", "s6.start").Coincident("c6", "s6.end", "s1.start")
    .On("o1", "s1.start", "pitch").On("o2", "s2.start", "pitch").On("o3", "s3.start", "pitch")
    .On("o4", "s4.start", "pitch").On("o5", "s5.start", "pitch").On("o6", "s6.start", "pitch")
    .Equal("e2", "s1", "s2").Equal("e3", "s1", "s3").Equal("e4", "s1", "s4")
    .Equal("e5", "s1", "s5").Equal("e6", "s1", "s6")
    .Fix("centre", "pitch.center")
    .Horizontal("flat", "s1")
    .Radius("size", "pitch", 20)
    .Distance("acrossFlats", "s1", "s4");   // driven

Result<SketchSolution> solved = hexagon.Solve();
if (!solved.TryGetValue(out var solution)) { Console.WriteLine(solved.Error); return; }
Console.WriteLine($"1 side {((SketchLine)solution.Entity("s1")).Length:F6}, across flats {solution.Measure("acrossFlats").Distance!.Value:F3} (guide: 20, 34.641)");
// The circle isn't part of the outline: leave it out of the face
Sketch face = FillOutline(solution.Edges().Where(e => e.Id != "pitch").Select(e => (Shape)e.Edge)).Value;
Console.WriteLine($"2 face {face.Area:F3} (guide: 1039.230, 600 sqrt 3)");
// Given every edge, FindRegions finds the hexagon and the six pieces of circle round it
Result<Sketch> regions = FindRegions(solution.Edges().Select(e => (Shape)e.Edge));
Console.WriteLine($"3 regions {regions.Value.Faces().Count}: largest {regions.Value.Faces()[0].Area:F3} (guide: 7, 1039.230)");
