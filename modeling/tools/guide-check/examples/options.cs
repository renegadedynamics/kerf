#:package Kerf.Modeling@0.8.0
#:property PublishAot=false
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;
Face face = new Rectangle(10, 10).Faces().First();
Part target = Placement.Translation(0, 0, 30) * new Box(40, 40, 5);
Sketch section = new Circle(1);
Edge path = new Line(new Point3D(0, 0, 0), new Point3D(0, 0, 20)).Edges().First();
Extrude(face, 10, new ModelExtrudeOptions { BothDirections = true, Taper = Angle.FromDegrees(5) });
Extrude(face, Until.Next, target);
Sweep([section], path, new ModelSweepOptions { Frame = ModelSweepFrame.Up(new Vector3D(1, 0, 0)), Corners = SweepCorners.Mitered });
Console.WriteLine($"both taper {Extrude(face, 10, new ModelExtrudeOptions { BothDirections = true, Taper = Angle.FromDegrees(5) }).Value.Volume:F3}");
var u = Extrude(face, Until.Next, target); Console.WriteLine($"until next {u.IsSuccess} {(u.IsSuccess ? u.Value.Volume : 0):F3} (expect 10*10*27.5=2750)");
var sw = Sweep([section], path, new ModelSweepOptions { Frame = ModelSweepFrame.Up(new Vector3D(1, 0, 0)), Corners = SweepCorners.Mitered }); Console.WriteLine($"sweep {sw.IsSuccess} {(sw.IsSuccess ? sw.Value.Shape.Volume : 0):F3} (pi*20={Math.PI*20:F3})");
