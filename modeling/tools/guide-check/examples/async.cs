#:package Kerf.Modeling@0.8.0
#:property PublishAot=false
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;
var token = CancellationToken.None;
Part part = new Box(30, 30, 10) - new Cylinder(5, 10);
Exporters3D.ExportStep(part, "part.step");
Result<ModelShape> read = await Importers.ImportStepAsync("part.step", cancellationToken: token);
Result written = await Exporters3D.ExportStepAsync(part, "part.step", cancellationToken: token);
var syncRead = Importers.ImportStep("part.step");
Console.WriteLine($"async read {read.IsSuccess} {read.Value.Volume:F3} sync {syncRead.Value.Volume:F3}; write {written}");
Exporters3D.ExportStep(part, "part-sync.step");
static string Strip(string p) => string.Join("\n", File.ReadAllLines(p).Where(l => !l.Contains("FILE_NAME") && !l.Contains("'20")));
Console.WriteLine($"async bytes == sync bytes (bar FILE_NAME line) {Strip("part.step") == Strip("part-sync.step")}");
try { var t = Importers.ImportStepAsync("no-such.step"); Console.WriteLine("no throw before task"); await t; } catch (FileNotFoundException) { Console.WriteLine("missing file: FileNotFoundException thrown synchronously"); }
try { await Exporters3D.ExportStepAsync(part, "part2.step", cancellationToken: new CancellationToken(true)); Console.WriteLine("cancel: completed"); } catch (OperationCanceledException) { Console.WriteLine("cancel: OperationCanceledException"); }
var dxfAsync = await new ExportDxf().WithShape(new Rectangle(10, 5)).WriteAsync("async.dxf", token); Console.WriteLine($"dxf async {dxfAsync}");
