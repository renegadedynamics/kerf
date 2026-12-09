// A split by a curved face or shell (K-15's G1 and G2; decision 50003, placeholder; offline/k15-check.md, whose probe found
// them). G1: Keep.Inside and Keep.Outside, which aren't sides of a split, returned every piece silently, where a plane refuses
// them. G2: Keep.All, which needs no sides, refused where the kernel's pieces were right and only their sorting into top and
// bottom had failed: a closed splitter, or one touching the solid tangentially (Swarf's Up to a face).
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class SplitByCurvedFaceTests
{
    private static double Ball(double r) => 4.0 / 3.0 * Math.PI * r * r * r;

    // A face that crosses a box of 20 right through: a cylinder's arc, its center at (0, -20) in XZ and radius 25
    private static Face Arc() =>
        (Face)global::Kerf.Construction.Sweeps.Extrude(new ThreePointArc(new Point3D(-20, -12, -5), new Point3D(0, -12, 5), new Point3D(20, -12, -5)).Edge, new Vector3D(0, 24, 0)).Value.Shape;

    [Theory]
    [InlineData(Keep.Inside)]
    [InlineData(Keep.Outside)]
    public void Inside_and_outside_are_refused_by_a_face_as_by_a_plane(Keep keep)
    {
        var box = new Box(20, 20, 20);
        var byFace = Assert.Throws<ArgumentException>(() => Split(box, Arc(), keep));
        Assert.Contains($"{keep} is invalid", byFace.Message, StringComparison.Ordinal);
        var byShell = Assert.Throws<ArgumentException>(() => Split(box, (Shell)global::Kerf.Healing.HealingOperations.Sew(((IEnumerable<Face>)[Arc()]).Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape, keep));
        Assert.Contains($"{keep} is invalid", byShell.Message, StringComparison.Ordinal);
        Assert.Throws<ArgumentException>(() => Split(box, Frame3D.XY, keep));

        // The sides it has are still kept: top and bottom sum to the box, and All is both
        double top = Split(box, Arc(), Keep.Top).Value.Volume, bottom = Split(box, Arc(), Keep.Bottom).Value.Volume;
        Assert.Equal(8000, top + bottom, 6);
        Assert.True(top > 1000 && bottom > 1000);
        Assert.Equal(8000, Split(box, Arc(), Keep.All).Value.Volume, 6);
        Assert.Equal(2, Split(box, Arc(), Keep.All).Value.Solids().Count);
    }

    [Fact]
    public void All_returns_the_pieces_of_a_sphere_inside_a_box()
    {
        // k15 2c: the sphere's face divides the box, but its half-space puts both pieces on one side
        var box = new Box(20, 20, 20);
        var sphere = new Sphere(4).Faces()[0];
        var all = Split(box, sphere, Keep.All).Value;
        var volumes = all.Solids().Select(s => s.Volume).Order().ToArray();
        Assert.Equal(2, volumes.Length);
        Assert.Equal(Ball(4), volumes[0], 6);
        Assert.Equal(8000 - Ball(4), volumes[1], 6);
        Assert.True(all.IsValid);

        // The sides can't be told, and that's what Top, Bottom and Both say
        foreach (var keep in new[] { Keep.Top, Keep.Bottom, Keep.Both })
        {
            var split = Split(box, sphere, keep);
            Assert.Equal(ModelingDiagnostics.NotSplit, split.Error!.Code);
            Assert.Contains("into 2 pieces, but which side of it each lies on can't be told", split.Error.Message, StringComparison.Ordinal);
            Assert.Contains("Keep.All returns the pieces", split.Error.Message, StringComparison.Ordinal);
        }
    }

    [Fact]
    public void All_returns_the_pieces_of_a_sphere_inscribed_in_a_cylinder()
    {
        // k15 5a: a sphere of radius 10 in a cylinder of radius 10 and height 20, tangent along its equator: the ball and two caps
        var cylinder = new Cylinder(10, 20);
        var all = Split(cylinder, new Sphere(10).Faces()[0], Keep.All).Value;
        var volumes = all.Solids().Select(s => s.Volume).Order().ToArray();
        Assert.Equal(3, volumes.Length);
        double cap = (2000 * Math.PI - Ball(10)) / 2;
        Assert.Equal(cap, volumes[0], 6);
        Assert.Equal(cap, volumes[1], 6);
        Assert.Equal(Ball(10), volumes[2], 6);
        Assert.Equal(2000 * Math.PI, volumes.Sum(), 6);
        var both = Split(cylinder, new Sphere(10).Faces()[0], Keep.Both);
        Assert.Equal(ModelingDiagnostics.NotSplit, both.Error!.Code);
        Assert.Contains("into 3 pieces, but which side of it each lies on can't be told", both.Error.Message, StringComparison.Ordinal);
    }

    [Fact]
    public void Swarfs_up_to_a_face_on_a_tangent_sphere_gets_its_pieces()
    {
        // A prism of radius 10 from z = -30 to 30 split by a sphere's face of radius 10, as Swarf's Up to a face asks
        // (FeatureDepth: Keep.All, modeling.not-split read as "not in the way"): the ball and the two ends
        var prism = new Cylinder(10, 60);
        var all = Split(prism, new Sphere(10).Faces()[0], Keep.All);
        Assert.True(all.IsSuccess, all.Error?.Message);
        var volumes = all.Value.Solids().Select(s => s.Volume).Order().ToArray();
        Assert.Equal(3, volumes.Length);
        double end = (6000 * Math.PI - Ball(10)) / 2;
        Assert.Equal(Ball(10), volumes[0], 6);
        Assert.Equal(end, volumes[1], 6);
        Assert.Equal(end, volumes[2], 6);

        // A sphere that misses it is still "not in the way"
        var missed = Split(prism, Placement.Translation(40, 0, 0) * new Sphere(10).Faces()[0], Keep.All);
        Assert.Equal(ModelingDiagnostics.NotSplit, missed.Error!.Code);
    }

    [Fact]
    public void All_keeps_the_sorted_order_where_the_sides_are_told()
    {
        // As before: the pieces on top, then those beneath
        var box = new Box(20, 20, 20);
        var all = Split(box, Arc(), Keep.All).Value.Solids();
        Assert.Equal(Split(box, Arc(), Keep.Top).Value.Volume, all[0].Volume, 9);
        Assert.Equal(Split(box, Arc(), Keep.Bottom).Value.Volume, all[1].Volume, 9);
    }
}
