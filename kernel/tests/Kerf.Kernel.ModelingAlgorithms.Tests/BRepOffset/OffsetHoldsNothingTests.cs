// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepOffset;

/// <summary>
/// What an offset of trj4_s1-pe-203's housing by -2.8 made: two discs laid on each other, valid and of volume 0, which every
/// check on an offset's result passed (decision 89310). No small part whose offset comes to that was found, so the discs are
/// made here (not a valid solid, but the check is asked for no more than the volume) and given to it as what a disc 2 thick leaves,
/// moved inwards by 1. Mitred, that offset was the same two discs beside a thick one, whose volume hid them.
/// </summary>
public class OffsetHoldsNothingTests
{
    private static Shape Disc(double radius, double z0, double z1) =>
        Solid.Cylinder(radius, z1 - z0).Value.Shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(0, 0, z0))));

    private static Shape TwoDiscs()
    {
        var disc = Disc(20, 0, 1).AllFaces().Where(f => new FaceSurfaceAdaptor(f).GetType() == SurfaceKind.Plane).MaxBy(f => f.AllVertices().Min(v => v.Point.Z));
        return Solid.FromShells([Shell.Create([disc, (Face)((Shape)disc).Reversed()])], checkResult: false).Value;
    }

    [Theory]
    [InlineData(JoinKind.Arc)]
    [InlineData(JoinKind.Intersection)]
    public void Two_discs_laid_on_each_other_are_refused(JoinKind join)
    {
        Shape made = TwoDiscs();
        Assert.Equal(0, made.IntegrateVolume().Value, 9);
        Diagnostic? said = OffsetVolumes.Check(Disc(21, 0, 2), -1, join, made, "The offset");
        Assert.NotNull(said);
        Assert.Contains("it holds nothing", said.Message);
    }

    // A disc 2 thick and, above it, one 10 thick
    private static Shape ThinAndThick() => Compound.Create([Disc(21, 0, 2), Disc(10, 12, 22)]);

    [Theory]
    [InlineData(JoinKind.Arc)]
    [InlineData(JoinKind.Intersection)]
    public void Two_discs_laid_on_each_other_beside_a_solid_are_refused(JoinKind join)
    {
        foreach (Shape made in new Shape[] { Compound.Create([TwoDiscs(), Disc(9, 13, 21)]), Compound.Create([Disc(9, 13, 21), TwoDiscs()]) })
        {
            Diagnostic? said = OffsetVolumes.Check(ThinAndThick(), -1, join, made, "The offset");
            Assert.NotNull(said);
            Assert.Contains("one of its 2 solids holds nothing", said.Message);
        }
    }

    [Theory]
    [InlineData(JoinKind.Arc)]
    [InlineData(JoinKind.Intersection)]
    public void A_very_thin_disc_beside_a_solid_is_passed(JoinKind join) =>
        Assert.Null(OffsetVolumes.Check(ThinAndThick(), -1 + 2e-7, join, Compound.Create([Disc(20 + 2e-7, 1 - 2e-7, 1 + 2e-7), Disc(9 + 2e-7, 13 - 2e-7, 21 + 2e-7)]), "The offset"));

    // A disc 4e-7 thick is what an offset by a little less leaves: right, and passed
    [Theory]
    [InlineData(JoinKind.Arc)]
    [InlineData(JoinKind.Intersection)]
    public void A_very_thin_disc_is_passed(JoinKind join) =>
        Assert.Null(OffsetVolumes.Check(Disc(21, 0, 2), -1 + 2e-7, join, Disc(20 + 2e-7, 1 - 2e-7, 1 + 2e-7), "The offset"));
}
