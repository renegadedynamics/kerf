#:package Kerf.Modeling@0.8.0
#:property PublishAot=false
using Kerf;
using Kerf.Geometry;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;
Part block = new Box(40, 30, 30);
Part body = Fillet(block, block.Edges().ParallelTo(Axis3D.ZAxis), 1.7).Value;
var end = body.Edges().GroupBy(Axis3D.ZAxis).Last();
foreach (double d in new[] { 1.5, 1.59, 1.6, 1.62, 1.65, 1.68, 1.69, 1.699 })
{
    var r = Chamfer(body, end, d);
    Console.WriteLine($"{d}: {(r.IsSuccess ? $"ok {r.Value.Volume:F3} valid {r.Value.IsValid}" : r.Error.ToString())}");
}
return 0;
