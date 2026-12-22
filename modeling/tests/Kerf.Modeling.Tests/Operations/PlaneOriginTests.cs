using Kerf.Geometry;
using Kerf.Topology;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>A plane has no edges: where its origin lies in it changes neither a section nor a projection.</summary>
public class PlaneOriginTests
{
    // GitHub issue 103: 5.9565 at 20 and nothing at 65, with no warning
    [Theory]
    [InlineData(0, 0)]
    [InlineData(0, 10)]
    [InlineData(0, 20)]
    [InlineData(0, 65)]
    [InlineData(65, 0)]
    [InlineData(-300, 400)]
    [InlineData(1e4, -1e4)]
    [InlineData(1e6, 1e6)]
    public void A_section_is_whole_wherever_in_the_plane_its_origin_lies(double x, double z)
    {
        var plane = Frame3D.At(new Point3D(x, 0, z), new Vector3D(1, 0, 0), new Vector3D(0, 1, 0));
        var section = Section((Shape)new Cylinder(2, 10).Shape, plane);
        Assert.Equal(40, section.Value.Area, 6);
        Assert.True(section.Value.IsValid);
        // Beside the cylinder, not through it
        var beside = Frame3D.At(new Point3D(x, 65, z), new Vector3D(1, 0, 0), new Vector3D(0, 1, 0));
        Assert.Equal(0, Section((Shape)new Cylinder(2, 10).Shape, beside).Value.Area);
    }

    [Theory]
    [InlineData(1)]
    [InlineData(1e-2)]
    [InlineData(1e3)]
    public void A_section_by_a_tilted_plane_is_whole_at_every_size_and_place(double scale)
    {
        // A box cut through its middle by a plane at 45 degrees about y: 10 by 10 sqrt 2
        var middle = new Point3D(700 * scale, -300 * scale, 50 * scale);
        Shape box = Placement.Translation(middle.X, middle.Y, middle.Z) * new Box(10 * scale, 10 * scale, 10 * scale);
        var normal = new Vector3D(1, 0, 1);
        foreach (double along in new[] { 0.0, 30, -400 })
        {
            var origin = middle + new Vector3D(1, 0, -1) * (along * scale) + new Vector3D(0, 1, 0) * (2 * along * scale);
            var section = Section(box, Frame3D.At(origin, zDirection: normal)).Value;
            Assert.Equal(100 * Math.Sqrt(2), section.Area / (scale * scale), 5);
        }
    }

    [Fact]
    public void Sections_at_heights_from_a_far_origin_are_whole()
    {
        var far = Frame3D.At(new Point3D(500, 500, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1));
        Assert.Equal(4 * Math.PI, Section((Shape)new Cylinder(2, 10).Shape, far, height: 3).Value.Area, 6);
        Assert.Equal(0, Section((Shape)new Cylinder(2, 10).Shape, far, height: 30).Value.Area);
    }

    [Theory]
    [InlineData(0)]
    [InlineData(12)]
    [InlineData(20)]
    [InlineData(500)]
    [InlineData(-1e5)]
    public void A_projection_is_whole_wherever_in_the_plane_its_origin_lies(double x)
    {
        Shape above = Placement.Translation(0, 0, 7) * new Rectangle(10, 6);
        Shape below = Placement.Translation(0, 0, -7) * new Rectangle(10, 6);
        var plane = Frame3D.At(new Point3D(x, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 0, 1));
        foreach (var face in new[] { above, below })
        {
            var projected = Project([face], plane);
            Assert.True(projected.IsSuccess, projected.IsFailure ? projected.Error!.ToString() : "");
            Assert.Equal(60, projected.Value.Faces().Sum(f => f.Area), 6);
        }
    }

    // The square lies about the face, so their centres meet where the face is in the plane: nothing to normalize
    [Fact]
    public void A_boxs_top_projects_onto_its_own_plane_wherever_its_origin_lies()
    {
        var top = new Box(10, 6, 4).Faces().Single(f => f.Center().Z > 1.9);
        foreach (double x in new[] { 0.0, 3, 40, -1000 })
        {
            var projected = Project([(Shape)top], Frame3D.At(new Point3D(x, -x, 2), zDirection: new Vector3D(0, 0, 1)));
            Assert.True(projected.IsSuccess, $"origin {x}: {projected.Error}");
            Assert.Equal(60, projected.Value.Faces().Sum(f => f.Area), 6);
        }
    }

    // The way to project is told from the side of the plane the face is on, whatever the plane's height or lean
    [Theory]
    [InlineData(0, 0, 1)]
    [InlineData(0, 0, -1)]
    [InlineData(1, 0, 0)]
    [InlineData(1, 2, 3)]
    [InlineData(-3, 1, -1)]
    public void A_face_projects_from_either_side_of_any_plane(double nx, double ny, double nz)
    {
        foreach (double height in new[] { 0.0, 10, -10, 1000 })
            foreach (double side in new[] { 5.0, -5, 0 })
            {
                var plane = Frame3D.At(new Point3D(0, 0, 0) + new Vector3D(nx, ny, nz).Normalized() * height, zDirection: new Vector3D(nx, ny, nz));
                Shape face = plane.Offset(side) * new Rectangle(10, 6);
                var projected = Project([face], plane);
                Assert.True(projected.IsSuccess, $"height {height}, side {side}: {projected.Error}");
                Assert.Equal(60, projected.Value.Faces().Sum(f => f.Area), 6);
            }
    }
}
