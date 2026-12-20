#:package Kerf.Modeling@0.12.0
#:property PublishAot=false
// The guide's "Patches: a surface across a closed loop" (0.12.0): a box's open top patched and enclosed, a Coons patch of
// four curved sides, a cone's tip tangent to its side, and the refusals
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

Part box = new Box(20, 20, 10);
Face top = box.Faces().MaxBy(f => f.Center().Z);
var walls = box.Faces().Where(f => !f.IsSame(top)).Select(f => (IShape)f).ToList();
var rim = top.Edges().Select(e => (IShape)e);
Patch lid = new Patch(rim);
Part closed = Enclose([.. walls, lid]).Value;
Console.WriteLine($"1 lid {lid.Report.Construction}, area {lid.Area:F3}; enclosed volume {closed.Volume:F3} (guide: Plane, 4000)");

Edge[] sides = [new Spline(new Point3D(0, 0, 0), new Point3D(5, -1, 2), new Point3D(10, 0, 0)).Edges()[0],
                new Spline(new Point3D(10, 0, 0), new Point3D(11, 5, 2), new Point3D(10, 10, 0)).Edges()[0],
                new Spline(new Point3D(10, 10, 0), new Point3D(5, 11, 2), new Point3D(0, 10, 0)).Edges()[0],
                new Spline(new Point3D(0, 10, 0), new Point3D(-1, 5, 2), new Point3D(0, 0, 0)).Edges()[0]];
Patch roof = new Patch([.. sides]);
Console.WriteLine($"2 roof {roof.Report.Construction}, {roof.Report.Sides} sides, deviation under 1e-12 {roof.Report.Deviation.Value < 1e-12}, valid {roof.IsValid} (guide: Coons, 0)");

Part cone = new Cone(10, 5, 10);
Face side = cone.Faces().Single(f => f.ToSurface().Value.TryGetCone(out _));
Edge rim2 = side.Edges().Where(e => !e.IsSeam(side)).MaxBy(e => e.Center().Z);
Result<Patch> dome = Patch.Make([rim2], new PatchOptions { TangentTo = [side] });
Console.WriteLine($"3 dome {dome.Value.Report.Construction}, tangent within 0.01° {dome.Value.Report.TangentAngle!.Value.Degrees <= 0.01}, matched {dome.Value.Report.Edges[0].Match} (guide: Quadric)");

Part cylinder = new Cylinder(5, 10);
Face wall = cylinder.Faces().Single(f => f.ToSurface().Value.TryGetCylinder(out _));
Edge circle = wall.Edges().Where(e => !e.IsSeam(wall)).MaxBy(e => e.Center().Z);
Console.WriteLine($"4 {Patch.Make([circle], new PatchOptions { TangentTo = [wall] }).Error!.Code} (guide: modeling.patch-not-tangent)");
Console.WriteLine($"5 {Patch.Make([.. top.Edges().Select(e => (IShape)e)], new PatchOptions { TangentTo = [.. box.Faces().Where(f => Math.Abs(f.Center().Z) < 1e-9)] }).Error!.Code} (guide: modeling.patch-corner-overconstrained)");
Console.WriteLine($"6 {Patch.Make([.. top.Edges().Take(3).Select(e => (IShape)e)]).Error!.Code} (guide: modeling.patch-not-closed)");
Console.WriteLine($"7 {Enclose(walls).Error!.Code} (guide: modeling.enclose-open)");
Result<Patch> folded = Patch.Make([.. top.Edges().Select(e => (IShape)e)], new PatchOptions { TangentTo = [top] });
Console.WriteLine($"8 {folded.Error!.Code}, angle over 170° {folded.Error.TryGetValue("angle", out var turn) && turn > 170} (guide: modeling.patch-not-tangent, folded back)");
