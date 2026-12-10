// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

// Code outside Kerf's namespaces with both Kerf.Fillets and Kerf.Modeling in scope, as Swarf's (OPS-A, decision 66003): the
// kernel's fillet and chamfer members and Kerf.Modeling's shorthands have the same names and the same argument order, so a
// kernel shape must bind only to the kernel's (a Result) and an object only to the shorthand (the object). That this file
// compiles is half the test; the static types asserted are the other half.
using System.Reflection;
using System.Runtime.CompilerServices;
using Kerf;
using Kerf.Construction;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Modeling;
using Kerf.Topology;

namespace Consumer.FilletShorthands;

public class FilletShorthandBindingTests
{
    private static Type Static<T>(T value) => typeof(T);

    [Fact]
    public void A_kernel_shape_binds_to_the_kernels_members_and_an_object_to_the_shorthands()
    {
        Solid solid = Primitives.Box(10, 10, 10).Value.Shape;
        Edge[] edges = [solid.AllEdges()[0]];
        Face top = solid.AllFaces().First(f => f.AllEdges().Any(e => e.IsSame(edges[0])));

        // The kernel's: a result
        Assert.Equal(typeof(Result<ShapeWithHistory<Shape>>), Static(solid.Fillet(edges, 1)));
        Assert.Equal(typeof(Result<ShapeWithHistory<Shape>>), Static(solid.Chamfer(edges, 1)));
        Assert.Equal(typeof(Result<ShapeWithHistory<Face>>), Static(top.Fillet2D(top.AllVertices(), 1)));
        Assert.Equal(typeof(Result<ShapeWithHistory<Face>>), Static(top.Chamfer2D(top.AllVertices(), 1)));
        Assert.True(solid.Fillet(edges, 1).IsSuccess);

        // Kerf.Modeling's, on its objects: the object
        var box = new Box(10, 10, 10);
        var boxEdges = box.Edges().GroupBy(Axis3D.ZAxis).Last();
        Assert.Equal(typeof(Part), Static(box.Fillet(boxEdges, 1)));
        Assert.Equal(typeof(Part), Static(box.Chamfer(boxEdges, 1)));
        Assert.Equal(typeof(Part), Static(box.Chamfer(boxEdges, 1, 2)));
        Assert.Equal(typeof(Part), Static(box.Chamfer(boxEdges, 1, Angle.FromDegrees(30))));
        var rectangle = new Rectangle(10, 6);
        Assert.Equal(typeof(Sketch), Static(rectangle.Fillet2D(rectangle.Vertices(), 1)));
        Assert.Equal(typeof(Sketch), Static(rectangle.Chamfer2D(rectangle.Vertices(), 1)));
        var corner = new Polyline(new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 10, 0));
        Assert.Equal(typeof(Curve), Static(corner.Fillet2D(corner.Vertices(), 1)));
        Assert.Equal(typeof(Curve), Static(corner.Chamfer2D(corner.Vertices(), 1, 2)));

        // A kernel wire's corners, through its object
        Wire wire = corner.Wires()[0];
        Assert.Equal(typeof(Curve), Static(new Curve(wire).Fillet2D(corner.Vertices(), 1)));
    }

    [Fact]
    public void No_public_fillet_or_chamfer_extension_of_Kerf_Modeling_takes_a_kernel_shape()
    {
        string[] names = ["Fillet", "Chamfer", "Fillet2D", "Chamfer2D"];
        var found = new List<string>();
        foreach (var type in typeof(ModelShape).Assembly.GetExportedTypes().Where(t => t.IsAbstract && t.IsSealed))
        {
            foreach (var method in type.GetMethods(BindingFlags.Public | BindingFlags.Static | BindingFlags.DeclaredOnly)
                                       .Where(m => names.Contains(m.Name) && m.IsDefined(typeof(ExtensionAttribute))))
            {
                found.Add($"{type.Name}.{method.Name}");
                var receiver = method.GetParameters()[0].ParameterType;
                bool onObject = receiver.IsGenericParameter
                    ? receiver.GetGenericParameterConstraints().Any(c => typeof(ModelShape).IsAssignableFrom(c))
                    : receiver.IsClass && typeof(ModelShape).IsAssignableFrom(receiver);
                Assert.True(onObject, $"{type.Name}.{method.Name} takes a {receiver.Name}, not a Kerf.Modeling object");
            }
        }
        // The shorthands are there to be judged: the guard would pass on none
        Assert.Equal(8, found.Count);
    }
}
