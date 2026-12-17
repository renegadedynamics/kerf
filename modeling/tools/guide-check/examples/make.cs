#:package Kerf.Modeling@0.8.0
#:property PublishAot=false
using Kerf;
using Kerf.Geometry;
using Kerf.Topology;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;
Point3D[] points = [new(0, 0, 0), new(1e-7, 0, 0), new(5, 5, 0)];
Result<Triangle> tri = Triangle.Make(sideA: 1, sideB: 1, sideC: 3);   // modeling.no-solution: No such triangle
Result<RadiusArc> arc = RadiusArc.Make(new Point3D(0, 0, 0), new Point3D(4, 0, 0), 1);   // modeling.no-solution
try { var s = new Spline(points); }
catch (ModelingException e) { Console.WriteLine(e.Error.Code); }   // modeling.spline-points-coincident
Console.WriteLine($"tri {tri.IsSuccess} {tri.Error}");
Console.WriteLine($"arc {arc.IsSuccess} {arc.Error}");
try { var t = new Triangle(sideA: 1, sideB: 1, sideC: 3); } catch (ModelingException e) { Console.WriteLine($"Triangle ctor: ModelingException {e.Error.Code}, is IOE {e is InvalidOperationException}, diags {e.Diagnostics.Length}"); }
try { var a = new RadiusArc(new Point3D(0, 0, 0), new Point3D(4, 0, 0), 1); } catch (ModelingException e) { Console.WriteLine($"RadiusArc ctor: {e.Error.Code}"); }
try { var s = new Spline(new Point3D(0,0,0)); Console.WriteLine("one-point spline made"); } catch (ArgumentException e) { Console.WriteLine($"one-point spline: {e.GetType().Name}"); } catch (ModelingException e) { Console.WriteLine($"one-point spline: ModelingException {e.Error.Code}"); }
try { var c = new Circle(-1); Console.WriteLine("negative circle made"); } catch (ArgumentException e) { Console.WriteLine($"negative circle: {e.GetType().Name}"); } catch (ModelingException e) { Console.WriteLine($"negative circle: ModelingException {e.Error.Code}"); }
try { var r = RectangleRounded.Make(10, 10, -1); Console.WriteLine($"RectangleRounded.Make(-1): {r.IsSuccess}"); } catch (ArgumentException e) { Console.WriteLine($"RectangleRounded.Make(-1): {e.GetType().Name}"); }
