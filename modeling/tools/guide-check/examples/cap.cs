#:package Kerf.Modeling@0.8.0
#:property PublishAot=false
using Kerf;
using Kerf.Modeling;
using Kerf.Meshing;
Part part = new Box(30, 30, 10) - new Cylinder(5, 10);
var a = part.Shape.Mesh(new MeshOptions { LinearDeflection = 1e-6, MaxTriangles = 10000 });
Console.WriteLine($"cyl {a.IsSuccess} {(a.IsSuccess ? a.Value.TriangleCount : 0)} {a.Error}");
var b = new Sphere(10).Shape.Mesh(new MeshOptions { LinearDeflection = 1e-4, MaxTriangles = 10000 });
Console.WriteLine($"sphere {b.IsSuccess} {(b.IsSuccess ? b.Value.TriangleCount : 0)} {b.Error}");
