// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Fillets;
using Kerf.Engine.Measurement.Distance;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepFilletAPI;

/// <summary>The distances a corner's patch is measured with (decision 95903) are those of <see cref="DistanceShapeShape"/>, found with less work.</summary>
public class FaceDistancesTests
{
    // A plate with nine holes, a cylinder with a bar through it, a cone, a sphere, and the walls of a twisted ruled loft
    private static Shape Body(string kind)
    {
        switch (kind)
        {
            case "plate":
                Shape plate = Solid.Box(new Point3D(-9, -9, -1), new Point3D(9, 9, 1)).Value.Shape;
                for (int i = 0; i < 9; i++)
                {
                    plate = plate.Cut(Solid.Cylinder(1.5, 6, Upright(5 * (i % 3) - 5, 5 * (i / 3) - 5, -3)).Value.Shape).Value.Shape;
                }
                return plate;
            case "crossed":
                return Solid.Cylinder(5, 16, Upright(0, 0, -8)).Value.Shape.Fuse(Solid.Box(new Point3D(-8, -2, -2), new Point3D(8, 2, 2)).Value.Shape).Value.Shape;
            case "cone":
                return Solid.Cone(6, 3, 8, Upright(0, 0, -4)).Value.Shape;
            case "sphere":
                return Solid.Sphere(5).Value.Shape;
            default:
                var loft = new ThruSections(true, true);
                loft.AddWire(Outline(-4, 0));
                loft.AddWire(Outline(4, 0.4));
                return loft.InternalShape();
        }
    }

    private static Frame3D Upright(double x, double y, double z) => new(new Point3D(x, y, z), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0));

    private static Wire Outline(double z, double turn)
    {
        var outline = new MakePolygon();
        foreach (var (x, y) in new[] { (-6.0, -4.0), (6, -4), (6, 4), (-6, 4) })
        {
            outline.Add(new Point3D(x * Math.Cos(turn) - y * Math.Sin(turn), x * Math.Sin(turn) + y * Math.Cos(turn), z));
        }
        outline.Close();
        return outline.Wire();
    }

    [Theory]
    [InlineData("plate")]
    [InlineData("crossed")]
    [InlineData("cone")]
    [InlineData("sphere")]
    [InlineData("loft")]
    public void Each_distance_is_the_one_the_faces_own_search_gives(string kind)
    {
        var random = new Random(7);
        double Any(double most) => most * (2 * random.NextDouble() - 1);
        int inside = 0;
        foreach (Face face in Body(kind).AllFaces())
        {
            var distances = new FaceDistances();
            for (int walk = 0; walk < 4; walk++)
            {
                Point3D p = new(Any(9), Any(9), Any(6));
                for (int step = 0; step < 8; step++, p += new Vector3D(Any(0.4), Any(0.4), Any(0.4)))
                {
                    var whole = new DistanceShapeShape(new MakeVertex(p).InternalVertex(), face);
                    (double value, Point3D foot) = distances.From(p, face)!.Value;
                    Assert.Equal(whole.Value(), value, 1e-9);
                    Assert.Equal(value, p.DistanceTo(foot), 2e-7); // the search keeps every foot within 1e-7 of the least
                    // A foot followed is the nearest there, so never nearer than the face is; where it is as near it is the same
                    (double followed, Point3D there) = distances.From(p, face, followed: true)!.Value;
                    Assert.InRange(followed, value - 1e-9, double.PositiveInfinity);
                    Assert.Equal(followed, p.DistanceTo(there), 2e-7);
                    // and it is said to stand where it is, and not where the face is nearer somewhere else
                    Assert.Equal(followed - value < 1e-6, distances.Stands(p, face, 1e-6));
                    inside += Math.Abs(followed - value) < 1e-9 ? 1 : 0;
                }
            }
        }
        Assert.True(inside > 0);
    }
    // Over one hole and then over the next: the foot followed stays on the first one's edge, and doesn't stand
    [Fact]
    public void A_foot_followed_away_from_the_nearest_does_not_stand()
    {
        Face top = Body("plate").AllFaces().Single(static f => f.AllEdges().All(static e => new EdgeCurveAdaptor(e) is var curve && curve.Value(curve.FirstParameter()).Z > 0.9));
        var distances = new FaceDistances();
        Point3D first = new(-4.9, -5, 1.5), next = new(0.1, -5, 1.5);
        Assert.True(distances.From(first, top) is not null && distances.Stands(first, top, 1e-6));
        Assert.Equal(double.Hypot(3.6, 0.5), distances.From(next, top, followed: true)!.Value.Value, 1e-9);
        Assert.False(distances.Stands(next, top, 1e-6));
        Assert.Equal(double.Hypot(1.4, 0.5), distances.From(next, top)!.Value.Value, 1e-9);
    }
}
