#:package Kerf.Sketching@0.12.0
#:property PublishAot=false
// The guide's "Tags: marking what a feature needs" (0.12.0): a sketch's tags through ToCurve and FindRegions, tags given
// to a part, found by Tagged and by a selector, and the three refusals
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using Kerf.Sketching;
using static Kerf.Modeling.Operations;

// From a sketch: a point's tag goes to the vertex there, a curve's to its edge
ConstrainedSketch sketch = new ConstrainedSketch()
    .Line("bottom", new(0, 0), new(40, 0)).Line("right", new(40, 0), new(40, 20))
    .Line("top", new(40, 20), new(0, 20)).Line("left", new(0, 20), new(0, 0))
    .Coincident("c1", "bottom.end", "right.start").Coincident("c2", "right.end", "top.start")
    .Coincident("c3", "top.end", "left.start").Coincident("c4", "left.end", "bottom.start")
    .Tag("seam", "bottom.start").Tag("base", "bottom");
Curve curve = sketch.Solve().Value.ToCurve().Value;
Sketch profile = FindRegions(curve).Value;
Vertex seam = profile.TaggedVertex("seam").Value;
Console.WriteLine($"1 seam at ({seam.Point.X:F3}, {seam.Point.Y:F3}), base {profile.TaggedEdge("base").Value.Length:F3} long (guide: (0, 0), 40)");
Console.WriteLine($"2 placed, seam at z {profile.Moved(Placement.Translation(new Vector3D(0, 0, 5))).TaggedVertex("seam").Value.Point.Z:F3} (guide: 5)");

// Given to a part
Part box = new Box(30, 30, 10);
Part lidded = box.WithTag("lid", box.Faces().GroupBy(Axis3D.ZAxis).Last());
Console.WriteLine($"3 lid at z {lidded.TaggedFace("lid").Value.Center().Z:F3}, {lidded.Faces().Tagged("lid").Count} of the faces (guide: 5, 1)");
var selector = new Selector(ShapeKind.Edge, [new Selector.Tagged("rim")]);
Part rimmed = lidded.WithTag("rim", lidded.TaggedFace("lid").Value.Edges());
Console.WriteLine($"4 {selector} selects {selector.Apply(rimmed).Value.Count} (guide: Edges().Tagged(\"rim\") selects 4)");
Console.WriteLine($"5 {Selector.For(rimmed, rimmed.TaggedFace("lid").Value)[0]} (guide: Faces().Tagged(\"lid\"))");

// The refusals
Console.WriteLine($"6 {lidded.Tagged("floor").Error!.Code} (guide: modeling.tag-not-found)");
Part split = Split(lidded, Frame3D.YZ).Value;
Console.WriteLine($"7 {split.Tagged("lid").Error!.Code} (guide: modeling.tag-unknown)");
Console.WriteLine($"8 {rimmed.TaggedEdge("rim").Error!.Code} (guide: modeling.tag-ambiguous)");
