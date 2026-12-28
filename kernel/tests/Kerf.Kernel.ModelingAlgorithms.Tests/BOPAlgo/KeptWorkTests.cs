// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Classification;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Kernel.ModelingData.Tests;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// What one attempt at a Boolean keeps for the next: the crossings of its pairs of faces (decision 89213) and what each face
/// contributes to the check's volumes (decision 89214). What is read back must be, to the bit, what is made afresh.
/// </summary>
public class KeptWorkTests
{
    private static Shape Spline(Shape shape) => TestShapes.Frozen(new Kerf.Engine.Construction.Api.NurbsConvert(shape).Shape());

    private static Shape Moved(Shape shape, double x, double y, double z) =>
        shape.Moved(new Placement(new Transform3D().WithTranslation(new Vector3D(x, y, z))));

    private static string Text(Shape shape)
    {
        using var text = new StringWriter();
        BrepTools.Write(shape, text);
        return text.ToString();
    }

    private static (Shape Torus, Shape Box) Splines() => (Spline(Primitives.Torus(6, 1.5).Value.Shape), Moved(Spline(Primitives.Box(8, 8, 8).Value.Shape), 1, 1, -4));

    [Fact]
    public void A_boolean_made_again_reads_its_crossings_and_gives_the_same_shape()
    {
        (Shape torus, Shape box) = Splines();
        string alone = Text(torus.Cut(box).Value.Shape), united = Text(torus.Fuse(box).Value.Shape);
        using (KeptCrossings.Keep())
        {
            int kept = KeptCrossings.s_kept;
            Assert.Equal(alone, Text(torus.Cut(box).Value.Shape));
            Assert.True(KeptCrossings.s_kept > kept, "no crossing was kept");

            // Twice more, so what was read back was a copy: the first reader's changes to its curves didn't reach what is kept
            for (int i = 0; i < 2; i++)
            {
                int read = KeptCrossings.s_read;
                Assert.Equal(alone, Text(torus.Cut(box).Value.Shape));
                Assert.True(KeptCrossings.s_read > read, "no crossing was read back");
            }

            // Another operation on the same faces walks the same pairs; the same faces elsewhere are other pairs
            Assert.Equal(united, Text(torus.Fuse(box).Value.Shape));
        }
    }

    [Fact]
    public void The_same_faces_placed_elsewhere_are_not_read_back()
    {
        (Shape torus, Shape box) = Splines();
        Shape further = Moved(box, 0.25, -0.5, 0.125);
        string alone = Text(torus.Cut(further).Value.Shape);
        using (KeptCrossings.Keep())
        {
            Text(torus.Cut(box).Value.Shape);
            Assert.Equal(alone, Text(torus.Cut(further).Value.Shape));
        }
    }

    [Fact]
    public void A_check_made_again_reads_what_each_face_contributes_and_sums_the_same_bits()
    {
        (Shape torus, Shape box) = Splines();
        Shape cut = torus.Cut(box).Value.Shape;
        BoundingBox around = cut.Bounds().Value;
        Point3D low = around.Minimum, high = around.Maximum;
        (double, double, double) alone = BooleanVolumes.VolumesAbout(cut, low, high);
        using BooleanChecks.Scope scope = BooleanChecks.Use();
        CheckWork work = BooleanChecks.ForACheck()!;
        Assert.Equal(alone, BooleanVolumes.VolumesAbout(cut, low, high, work));
        Assert.All(cut.AllFaces(), face => Assert.NotNull(work.Contribution(face, low, high)));
        Assert.Equal(alone, BooleanVolumes.VolumesAbout(cut, low, high, work));

        // The same faces the other way round contribute the opposite, and about other points something else
        Shape reversed = cut.Reversed();
        Assert.Equal(BooleanVolumes.VolumesAbout(reversed, low, high), BooleanVolumes.VolumesAbout(reversed, low, high, work));
        var other = new Point3D(low.X, low.Y, low.Z - 1);
        Assert.All(cut.AllFaces(), face => Assert.Null(work.Contribution(face, other, high)));
        Assert.Equal(BooleanVolumes.VolumesAbout(cut, other, high), BooleanVolumes.VolumesAbout(cut, other, high, work));
        Assert.All(cut.AllFaces(), face => Assert.Null(work.Contribution(face, low, high)));
    }
}
