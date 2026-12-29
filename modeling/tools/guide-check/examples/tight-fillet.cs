#:package Kerf.Modeling@0.14.0
#:property PublishAot=false
using Kerf;
using Kerf.Geometry;
using Kerf.Fillets;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

// Fillets past tight corners, as in the guide
Part block = new Box(40, 30, 30);
Part body = Fillet(block, block.Edges().ParallelTo(Axis3D.ZAxis), 1.7).Value;
var end = body.Edges().GroupBy(Axis3D.ZAxis).Last();
Result<Part> tooLarge = Fillet(body, end, 3);
Console.WriteLine($"too large: {tooLarge.IsSuccess} {tooLarge.Error}");
Result<Part> round = Fillet(body, end, 3, new ModelFilletOptions { TightCorners = TightCorners.Collapse });
Console.WriteLine($"round: {round.IsSuccess} {(round.IsSuccess ? round.Value.Volume : 0):F3} valid {(round.IsSuccess && round.Value.IsValid)}");
Console.WriteLine($"max fillet {body.FindMaximumFilletRadius(end).Value}");
return 0;
