// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Measurement.Distance;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.Results;

/// <summary>Faces proved apart by boxes of their pieces (decision 88208), against small balls set at places on them, off them and in their holes.</summary>
public class FacePiecesTests
{
    // Faces of every kind of surface, some with holes
    private static IEnumerable<Shape> Faces(Random random)
    {
        double From(double least, double most) => least + (most - least) * random.NextDouble();
        var turned = Placement.Rotation(new Axis3D(new Point3D(From(-9, 9), 3, 1), new Direction3D(From(-1, 1), From(-1, 1), 1)), Angle.FromRadians(From(0, 6)));
        var up = new Frame3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1));
        var oval = new Ellipse3D(up, From(6, 9), From(2, 5));
        Point3D[] wavy = [.. Enumerable.Range(0, 7).Select(i => new Point3D(3 * i, From(-3, 3), From(-1, 1)))];
        var curve = new BSplineCurve3D(wavy, [0, 1, 3, 4, 6], [4, 1, 1, 1, 4], 3);
        Shape tube = new ApiMakePrism(new MakeFace(new MakeWire(new MakeEdge(oval).Edge()).Wire()).Face(), new Vector3D(1, 2, From(9, 20))).Shape();
        Shape bore = new ApiMakeCylinder(new Frame3D(new Point3D(From(-1, 1), 0, -30), new Direction3D(0, From(-0.2, 0.2), 1)), From(1, 1.9), 90).Shape();
        Shape cone = new ApiMakeCone(new Frame3D(new Point3D(0, 0, From(-3, 3)), new Direction3D(0, 0, 1)), 9, From(3, 6), 8).Shape();
        Shape wall = new ApiMakePrism(new MakeEdge(curve).Edge(), new Vector3D(0, From(-3, 3), 8)).Shape();
        Shape ring = new ApiMakeRevol(new MakeFace(new MakeWire(new MakeEdge(new Circle3D(new Frame3D(new Point3D(9, 0, 0), new Direction3D(0, 1, 0)), From(1, 5))).Edge()).Wire()).Face(),
                                      new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1)), From(1, 6)).Shape();
        Shape ball = new MakeFace(new Sphere3D(new CoordinateSystem(up), 7), 0, From(2, 6), -1.2, From(0, 1.5)).Face();
        Shape bored = BooleanOperations.Cut([tube], [bore]).Value.Shape, sunk = BooleanOperations.Cut([cone], [bore]).Value.Shape;
        foreach (Shape shape in new[] { bored, sunk, wall, ring, ball, new NurbsConvert(sunk).Shape(), new NurbsConvert(ring).Shape(), new NurbsConvert(ball).Shape(), new NurbsConvert(bored).Shape() })
        {
            for (var faces = new Explorer(shape.MovedAsPlacement(turned), ShapeKind.Face); faces.More(); faces.Next())
            {
                yield return faces.Current();
            }
        }
    }

    private static bool Clear(FacePieces face, Point3D at, double radius)
    {
        long work = 0;
        Shape ball = new MakeFace(new Sphere3D(new CoordinateSystem(at, new Direction3D(0, 0, 1)), radius), 0, 2 * Math.PI, -Math.PI / 2, Math.PI / 2).Face();
        return face.IsClearOf(FacePieces.Of((Face)ball)!, ref work);
    }

    [Fact]
    public void A_face_is_never_said_to_be_clear_of_what_it_goes_through_and_is_of_what_it_doesnt()
    {
        var random = new Random(8808);
        (int on, int off, int hole, int told, int asked) = (0, 0, 0, 0, 0);
        var kinds = new HashSet<SurfaceKind>();
        for (int round = 0; round < 4; round++)
        {
            foreach (Shape shape in Faces(random))
            {
                var face = (Face)shape;
                var surface = new FaceSurfaceAdaptor(face);
                FacePieces? pieces = FacePieces.Of(face);
                Assert.True(pieces is not null, $"{round} {surface.GetType()} {surface.IsUPeriodic} {surface.IsVPeriodic} {surface.FirstUParameter()} {surface.LastUParameter()} {surface.FirstVParameter()} {surface.LastVParameter()}");
                kinds.Add(surface.GetType());
                var within = new FClass2d(face, 1e-9);
                for (int i = 0; i < 40; i++)
                {
                    double u = surface.FirstUParameter() + random.NextDouble() * (surface.LastUParameter() - surface.FirstUParameter());
                    double v = surface.FirstVParameter() + random.NextDouble() * (surface.LastVParameter() - surface.FirstVParameter());
                    surface.D1(u, v, out Point3D at, out Vector3D du, out Vector3D dv);
                    Vector3D normal = du.Cross(dv);
                    if (!(normal.Magnitude > 1e-6))
                    {
                        continue;
                    }
                    bool holds = within.Perform(new Point2D(u, v)) == Containment.In;
                    if (holds)
                    {
                        // One small ball over the place, one half across the surface there
                        on++;
                        Assert.False(Clear(pieces, at, 0.01), $"{round} {surface.GetType()} {u} {v}");
                        Assert.False(Clear(pieces, at + 0.009 / normal.Magnitude * normal, 0.01), $"{round} {surface.GetType()} {u} {v}");
                    }
                    Point3D beside = holds ? at + 0.4 / normal.Magnitude * normal : at;
                    if (new DistanceShapeShape(new MakeVertex(beside).Vertex(), face).Value() > 0.05)
                    {
                        (off, hole) = holds ? (off + 1, hole) : (off, hole + 1);
                        asked++;
                        told += Clear(pieces, beside, 0.01) ? 1 : 0;
                    }
                }
            }
        }
        Assert.True(on > 1500 && off > 1000 && hole > 300, $"{on} {off} {hole}");
        // One not told only costs the search that follows: 0.93 are, all of those off analytic and extruded faces, fewer in holes with curved edges
        Assert.True(told > 0.9 * asked, $"{told} of {asked}");
        Assert.Superset(new HashSet<SurfaceKind> { SurfaceKind.Plane, SurfaceKind.Cylinder, SurfaceKind.Cone, SurfaceKind.Sphere, SurfaceKind.Torus, SurfaceKind.SurfaceOfExtrusion, SurfaceKind.BSplineSurface }, kinds);
    }
}
