#:package Kerf.Sketching@0.8.0
#:property PublishAot=false
// The guide's "Constrained sketches (Kerf.Sketching)": a plate with a hole, through FindRegions, and a sketch on Frame3D.XZ
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using Kerf.Sketching;
using static Kerf.Modeling.Operations;

static ConstrainedSketch Plate(Frame3D frame) => new ConstrainedSketch(frame)
    .Line("bottom", new(0, 0), new(38, 1)).Line("right", new(38, 1), new(39, 19))
    .Line("top", new(39, 19), new(1, 21)).Line("left", new(1, 21), new(0, 0))
    .Coincident("c1", "bottom.end", "right.start").Coincident("c2", "right.end", "top.start")
    .Coincident("c3", "top.end", "left.start").Coincident("c4", "left.end", "bottom.start")
    .Horizontal("h1", "bottom").Horizontal("h2", "top").Vertical("v1", "left").Vertical("v2", "right")
    .Length("width", "bottom", 40).Length("height", "left", 20).Fix("origin", "bottom.start")
    .Circle("hole", new(21, 9), 4)
    .Diameter("bore", "hole", 10)
    .HorizontalDistance("holeX", "bottom.start", "hole.center", 20)
    .VerticalDistance("holeY", "bottom.start", "hole.center", 10);

SketchSolution solution = Plate(Frame3D.XY).Solve().Value;
Result<Sketch> regions = FindRegions(solution.Edges().Select(e => (Shape)e.Edge));
Console.WriteLine($"1 regions {string.Join(", ", regions.Value.Faces().Select(f => f.Area.ToString("F3")))} (guide: 721.460, 78.540)");
Part plate = Extrude(regions.Value.Faces()[0], 5).Value;
Console.WriteLine($"2 plate {plate.Volume:F3} (guide: 3607.301)");

// FillOutline takes one loop: the hole is a second, and is refused
Result<Sketch> one = FillOutline(solution.Edges().Select(e => (Shape)e.Edge));
Console.WriteLine(one.IsSuccess ? "3 FillOutline ACCEPTED the hole" : $"3 FillOutline refused: {one.Error!.Code} (guide: modeling.curves-left-out)");

// On another plane: the same numbers, in that plane's coordinates
SketchSolution upright = Plate(Frame3D.XZ).Solve().Value;
Point3D corner = upright.GlobalPoint("top.start");
Console.WriteLine($"4 on XZ, top.start at ({corner.X:F3}, {corner.Y:F3}, {corner.Z:F3}), local ({upright.Position("top.start").X:F3}, {upright.Position("top.start").Y:F3}) (guide: 40, 0, 20)");
Result<Sketch> uprightRegions = FindRegions(upright.Edges().Select(e => (Shape)e.Edge), Frame3D.XZ);
Console.WriteLine($"5 on XZ, regions {string.Join(", ", uprightRegions.Value.Faces().Select(f => f.Area.ToString("F3")))} (guide: 721.460, 78.540)");
