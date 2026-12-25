namespace Kerf.Modeling.Tests.Operations;

using Kerf.Geometry;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

/// <summary>
/// A cylinder cut by slanted planes and hollowed with one of them open (GitHub issue 215): with sharp corners it came out valid,
/// shut at the opening and without the wall of another plane. Which build of the solid did so turned on the order of the cuts and
/// on where the cylinder's seam is, so the builds here are ones that did.
/// </summary>
public class SlantedCylinderShellTests
{
    private static readonly Alignment Upwards = new(Align.Center, Align.Center, Align.Minimum);

    private static readonly (Vector3D Out, double At)[] Planes =
        [(new Vector3D(1, 3, 3).Normalized(), 13), (new Vector3D(0, 1, -1).Normalized(), 10), (new Vector3D(-3, 2, 4).Normalized(), 9)];

    // The cylinder of the radius given about z, cut by the planes, all but the first of them moved in
    private static Part Cut(Part start, double inwards)
    {
        for (int i = Planes.Length - 1; i >= 0; i--)
        {
            (Vector3D n, double at) = Planes[i];
            Point3D on = Point3D.Origin + n * (at - (i == 0 ? 0 : inwards));
            start = (Part)(start - new Frame3D(on, new Direction3D(n.X, n.Y, n.Z)) * new Box(900, 900, 900, align: Upwards));
        }
        return start;
    }

    [Theory]
    [InlineData(0.5, false)]
    [InlineData(1.2, false)]
    [InlineData(0.5, true)]
    [InlineData(1.2, true)]
    public void It_is_right_or_an_error(double wall, bool block)
    {
        Part solid = block ? (Part)(Cut(new Box(400, 400, 400), 0) & new Cylinder(11, 300)) : Cut(new Cylinder(11, 300), 0);
        Face open = solid.Faces().Single(f => f.GeometryKind == GeometryKind.Plane && f.NormalAt().Dot(Planes[0].Out) > 1 - 1e-9);
        double expected = solid.Volume - Cut(new Cylinder(11 - wall, 300), wall).Volume;
        foreach (JoinKind join in new[] { JoinKind.Arc, JoinKind.Intersection })
        {
            Result<Part> made = Offset(solid, -wall, new ModelOffsetOptions { Openings = [open], Join = join });
            Assert.True(made.IsFailure || Math.Abs(made.Value.Volume - expected) < 1e-4 * expected, $"{join}: {(made.IsSuccess ? made.Value.Volume : 0)} for {expected}");
        }
    }
}
