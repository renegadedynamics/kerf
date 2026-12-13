// A split by a plane through a torus's axis within a few tolerances of its seam (kernel decision 90301, placeholder): from the
// review of the loft's ends (round 11, F1). The kernel's split, unchecked as the layer runs it, gave a whole torus 5e-8 rad from
// its seam as one sliver of 3e-17 of it, and a half torus 2e-7 rad from it whole, each a success whichever side was kept. A
// split's pieces are now proved the solid divided, whatever is kept, or it fails. Each half here is π²Rr² exactly (the plane
// passes through the axis), half that of the half torus.
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class SplitNearSeamTests
{
    // The plane through the z axis, phi from the xz plane where the torus's seam lies; its top is towards -x sin phi + y cos phi
    private static Frame3D Plane(double phi) =>
        Frame3D.At(new Point3D(0, 0, 0), new Vector3D(Math.Cos(phi), Math.Sin(phi), 0), new Vector3D(-Math.Sin(phi), Math.Cos(phi), 0));

    private static Part Body(bool half) =>
        half ? (Part)Split(new Torus(6, 4), Frame3D.XY, Keep.Bottom).Value : new Torus(6, 4);

    [Theory]
    [InlineData(false, 5e-8, Keep.Top)]
    [InlineData(false, 5e-8, Keep.Bottom)]
    [InlineData(false, 5e-8, Keep.Both)]
    [InlineData(false, 5e-8, Keep.All)]
    [InlineData(true, 2e-7, Keep.Top)]
    [InlineData(true, 2e-7, Keep.Bottom)]
    [InlineData(true, 2e-7, Keep.Both)]
    [InlineData(true, 2e-7, Keep.All)]
    [InlineData(true, -3e-7, Keep.Top)]
    public void A_plane_a_few_tolerances_from_a_tori_seam_splits_it_right_or_fails(bool half, double phi, Keep keep)
    {
        double whole = 2 * Math.PI * Math.PI * 6 * 16 * (half ? 0.5 : 1);
        var plane = Plane(phi);
        var split = Split(Body(half), plane, keep);
        if (!split.IsSuccess)
        {
            Assert.Equal(DiagnosticCode.InvalidResult, split.Error!.Code);
            return;
        }
        // Right: the half on the side asked for, or both
        var solids = split.Value.Solids();
        Assert.Equal(keep is Keep.Both or Keep.All ? 2 : 1, solids.Count);
        foreach (var solid in solids)
        {
            Assert.Equal(whole / 2, solid.Volume, whole * 1e-6);
            double side = plane.ToLocalCoordinates(solid.Center(CenterOf.Mass)!.Value).Z;
            if (keep == Keep.Top)
                Assert.True(side > 0);
            if (keep == Keep.Bottom)
                Assert.True(side < 0);
        }
    }

    [Theory]
    [InlineData(false, 1e-3)]
    [InlineData(true, 1e-3)]
    [InlineData(false, 0)]
    [InlineData(true, 0)]
    public void Further_from_the_seam_or_on_it_the_halves_are_right(bool half, double phi)
    {
        double whole = 2 * Math.PI * Math.PI * 6 * 16 * (half ? 0.5 : 1);
        var plane = Plane(phi);
        foreach (var keep in new[] { Keep.Top, Keep.Bottom })
        {
            var split = Split(Body(half), plane, keep);
            Assert.True(split.IsSuccess, split.Error?.Message);
            Assert.Equal(whole / 2, split.Value.Volume, whole * 1e-9);
            double side = plane.ToLocalCoordinates(split.Value.Center(CenterOf.Mass)!.Value).Z;
            Assert.True(keep == Keep.Top ? side > 0 : side < 0);
        }
    }

    // A ring revolved from a closed periodic spline profile in the xz plane, x in about [3, 7], a full turn about z
    private static Part SplineRing()
    {
        var points = Enumerable.Range(0, 8).Select(i => { double t = 2 * Math.PI * i / 8; return new Point3D(5 + 2 * Math.Cos(t) + 0.3 * Math.Cos(2 * t), 0, 2.5 * Math.Sin(t)); }).ToList();
        var wire = Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([new Spline(points, periodic: true).Edges().First()]).Value;
        var face = Kerf.Construction.ShapeFactory.FromPlane(new Plane3D(new Point3D(0, 0, 0), new Direction3D(0, 1, 0)), wire).Value;
        return Revolve(face, new Axis3D(new Point3D(0, 0, 0), new Direction3D(0, 0, 1))).Value;
    }

    public static TheoryData<string, Keep> Offsets()
    {
        var data = new TheoryData<string, Keep>();
        foreach (var part in new[] { "box", "sphere", "cylinder", "torus", "spline ring" })
            foreach (var keep in new[] { Keep.Both, Keep.Top, Keep.Bottom })
                data.Add(part, keep);
        return data;
    }

    // An outward offset's solid is reversed, its shell reversed in it, so its volume is positive; its pieces lie forward in the
    // split. The check measured the history's images, which carry the reversed solid's orientation, as inside out, and refused
    // every split of an outward offset (decision 90304, placeholder, from the split near a seam's review, round 1, M1)
    [Theory]
    [MemberData(nameof(Offsets))]
    public void A_split_of_an_outward_offset_is_right(string name, Keep keep)
    {
        IShape part = name switch
        {
            "box" => new Box(20, 10, 5),
            "sphere" => new Sphere(5),
            "cylinder" => new Cylinder(5, 10),
            "torus" => new Torus(6, 2),
            _ => SplineRing(),
        };
        var offset = (Part)Offset(part, 1).Value;
        double whole = offset.Volume;
        Assert.True(whole > 0);
        var plane = Frame3D.At(new Point3D(0.3, 0.2, 0.1), new Vector3D(1, 0, 0), new Vector3D(0.1, 1, 0.2));
        var both = Split(offset, plane, Keep.Both);
        Assert.True(both.IsSuccess, both.Error?.Message);
        var halves = both.Value.Solids();
        Assert.Equal(2, halves.Count);
        Assert.All(halves, h => Assert.True(h.Volume > 0));
        Assert.Equal(whole, halves.Sum(h => h.Volume), whole * 1e-9);
        if (keep == Keep.Both)
            return;
        var kept = Split(offset, plane, keep);
        Assert.True(kept.IsSuccess, kept.Error?.Message);
        var solid = Assert.Single(kept.Value.Solids());
        double side = plane.ToLocalCoordinates(solid.Center(CenterOf.Mass)!.Value).Z;
        Assert.True(keep == Keep.Top ? side > 0 : side < 0);
        Assert.Contains(halves, h => Math.Abs(h.Volume - solid.Volume) <= whole * 1e-9);
    }
}
