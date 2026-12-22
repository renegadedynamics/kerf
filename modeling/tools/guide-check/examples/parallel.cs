#:package Kerf.Modeling@0.8.0
#:property PublishAot=false
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;
int[] sizes = [40, 50, 60, 70];

// Each part built and written on a thread of its own
Parallel.ForEach(sizes, size =>
{
    Part plate = new Box(size, 30, 8) - new GridPlacements(size / 2.0, 15, 2, 2) * new Cylinder(3, 8);
    Part part = Fillet(plate, plate.Edges().GroupBy(Axis3D.ZAxis).Last(), 1.5).Value;
    Exporters3D.ExportStep(part, $"plate-{size}.step");
});

// Or as tasks: each part built on the thread pool, then written asynchronously
Result[] written = await Task.WhenAll(sizes.Select(async size =>
{
    Part part = await Task.Run(() => (Part)(new Box(size, 30, 8) - new Cylinder(3, 8)));
    return await Exporters3D.ExportStepAsync(part, $"block-{size}.step");
}));
Console.WriteLine($"tasks: {string.Join(", ", written.Select(r => r.IsSuccess))}");
foreach (int s in sizes) Console.WriteLine($"plate-{s}.step {new FileInfo($"plate-{s}.step").Length} block-{s}.step {new FileInfo($"block-{s}.step").Length}");
// same as one thread: rebuild sequentially and compare volumes and files
foreach (int size in sizes)
{
    Part plate = new Box(size, 30, 8) - new GridPlacements(size / 2.0, 15, 2, 2) * new Cylinder(3, 8);
    Part part = Fillet(plate, plate.Edges().GroupBy(Axis3D.ZAxis).Last(), 1.5).Value;
    Exporters3D.ExportStep(part, $"seq-plate-{size}.step");
    static string Strip(string p) => string.Join("\n", File.ReadAllLines(p).Where(l => !l.Contains("FILE_NAME") && !l.Contains("'20")));
    Console.WriteLine($"{size}: volume {part.Volume:F3}, parallel file same as sequential {Strip($"plate-{size}.step") == Strip($"seq-plate-{size}.step")}");
}
