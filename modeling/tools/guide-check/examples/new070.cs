#:package Kerf.Modeling@0.8.0
#:property PublishAot=false
// The guide's examples added in phase 16 (0.7.0), as written there, run on the 0.7.0-preview.1 packages.
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

// Section 3: FillOutline takes one loop, and every curve given must be in it
Curve frame = new Polyline([new Point3D(0, 0, 0), new Point3D(40, 0, 0), new Point3D(40, 20, 0), new Point3D(0, 20, 0)], close: true);
Sketch panel = FillOutline(frame).Value;
Console.WriteLine($"1 panel {panel.Area:F3} (guide: 800)");
Result<Sketch> divided = FillOutline([frame, new Line(new Point3D(25, 0, 0), new Point3D(25, 20, 0))]);
Console.WriteLine(divided.IsSuccess ? "2 divider ACCEPTED" : $"2 divider refused: {divided.Error!.Code}");

// Section 3: regions from any curves
Curve divider = new Line(new Point3D(25, 0, 0), new Point3D(25, 20, 0));
Curve tail = new Line(new Point3D(40, 10, 0), new Point3D(50, 10, 0));
Result<Sketch> regions = FindRegions([frame, divider, tail]);
Console.WriteLine($"3 regions {string.Join(", ", regions.Value.Faces().Select(f => f.Area.ToString("F3")))} (guide: 500, 300)");
foreach (var d in regions.Diagnostics) Console.WriteLine($"   {d.Code}: {d.Message}");
Result<Part> left = Extrude(regions.Value.Faces().OrderBy(Axis3D.XAxis).First(), 5);
Console.WriteLine($"4 left extruded {left.Value.Volume:F3} (guide: 2500)");
Result<Sketch> lens = FindRegions([new CenterArc(new Point3D(0, 0, 0), 10, Angle.Zero, Angle.FullTurn),
                                   new CenterArc(new Point3D(12, 0, 0), 10, Angle.Zero, Angle.FullTurn)]);
Console.WriteLine($"5 lens {string.Join(", ", lens.Value.Faces().Select(f => f.Area.ToString("F3")))} (guide: 224.700, 224.700, 89.459)");

// Section 4: selectors from a pick, one or a set
Part box = new Box(30, 30, 10);
IReadOnlyList<Selector> forOne = Selector.For(box, box.Edges()[0]);
var forTop = Selector.For(box, box.Edges().GroupBy(Axis3D.ZAxis).Last().AsShapes());
Console.WriteLine($"6 for one: {forOne.Count} selectors, first {forOne[0]}");
Console.WriteLine($"7 for top: {forTop[0]} (guide: Edges().GroupBy(Axis3D.ZAxis).Last())");
ShapeList<Shape> again = forTop[0].Apply(new Box(40, 30, 12)).Value;
Console.WriteLine($"8 applied to a bigger box: {again.Count} edges (expect 4)");

// Section 5: chamfer edges before filleting what they run into
Part block = new Box(30, 20, 10);
Part rounded = Fillet(block, block.Edges().GroupBy(Axis3D.ZAxis).Last(), 2).Value;
Result<Part> runsOn = Chamfer(rounded, rounded.Edges().ParallelTo(Axis3D.ZAxis), 1);
Console.WriteLine($"9 runs on: success {runsOn.IsSuccess}, {(runsOn.IsFailure ? runsOn.Error!.Code : "")}; tangent-end among diagnostics {runsOn.Diagnostics.Any(d => d.Code.ToString().Contains("tangent-end"))}");
Part first = Chamfer(block, block.Edges().ParallelTo(Axis3D.ZAxis), 1).Value;
Part then = Fillet(first, first.Edges().GroupBy(Axis3D.ZAxis).Last(), 2).Value;
Console.WriteLine($"10 chamfer then fillet builds: valid {then.IsValid}, volume {then.Volume:F4}");
