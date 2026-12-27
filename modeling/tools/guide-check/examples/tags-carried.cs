#:package Kerf.Modeling@0.13.0
#:property PublishAot=false
// The guide's "Tags through operations" (0.14.0): its five programs, with the figures it gives
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

Part block = new Box(20, 20, 10);
block = block.WithTag("lid", block.Faces().OrderBy(f => f.Center().Z).Last());
Part drilled = block - new Cylinder(3, 30);
Console.WriteLine($"1 {drilled.TaggedFace("lid").Value.Area:F3} (guide: 371.726)");
Sketch outline = new Rectangle(10, 6);
outline = outline.WithTag("front", outline.Edges().OrderBy(e => e.Center().Y).First());
Face front = Extrude(outline, 5).Value.TaggedFace("front").Value;
Console.WriteLine($"2 front at y {front.Center().Y:F3}, {front.Area:F3} (the side: -3, 50)");
Part cut = block - Placement.Translation(0, 0, 8) * new Box(50, 50, 10);
Console.WriteLine($"3 {cut.Warnings[0].Code}: {cut.Warnings[0].Message} (guide: The cut left nothing of the face tagged \"lid\".)");
Part beside = new Box(20, 20, 10);
beside = Placement.Translation(20, 0, 0) * beside.WithTag("right", beside.Faces().OrderBy(f => f.Center().Z).Last());
Part both = block + beside;
Console.WriteLine($"4 {both.TaggedFace("lid").Value.IsSame(both.TaggedFace("right").Value)} (guide: true)");
Part walled = block.WithTag("side", block.Faces().OrderBy(f => f.Center().X).Last());
Part shell = Offset(walled, -1, new ModelOffsetOptions { Openings = [walled.TaggedFace("lid").Value] }).Value;
Face side = (Placement.Rotation(z: Angle.FromDegrees(90)) * shell).TaggedFace("side").Value;
Console.WriteLine($"5 side at y {side.Center().Y:F3} (the outer wall, turned: 10)");
