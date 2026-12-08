#:package Kerf.Modeling@0.8.0
#:property PublishAot=false
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

Part plate = new Box(80, 60, 10);
plate -= new GridPlacements(60, 40, 2, 2) * new Cylinder(5, 10);
Console.WriteLine($"Volume {plate.Volume:F3}");          // 44858.407
Exporters3D.ExportStep(plate, "plate.step");
// check
Console.WriteLine($"faces {plate.Faces().Count} valid {plate.IsValid} step {new FileInfo("plate.step").Length} bytes");
