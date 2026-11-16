using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;
using OffsetOperations = Kerf.Offsets.OffsetOperations;

/// <summary>
/// Thickening a curved face towards a centre it curves about by its radius or more is refused, saying the most that fits; an
/// offset or wall that keeps a face moved past its centre fails (decisions 32601 to 32604; Swarf's request 11). Each case at, under and past
/// its limit; what builds under the limit builds as it did.
/// </summary>
public class ThickenLimitTests
{
    private static void Refused<T>(Result<T> result, string saying)
    {
        Assert.False(result.IsSuccess);
        Assert.Contains(result.Diagnostics, d => d.Code == OffsetOperations.TooLarge);
        Assert.Contains(saying, result.Error!.Message, StringComparison.Ordinal);
    }

    private static List<Face> FacesOf(Shape shape, GeomType type) => [.. shape.Faces().Where(f => f.GeomType == type)];

    [Fact]
    public void Swarfs_example_is_refused()
    {
        Part cylinder = new Cylinder(5, 10);
        var round = cylinder.Faces().Where(f => f.GeomType == GeomType.Cylinder).ToList();
        var r = Thicken(round, -6);
        Refused(r, "The thickness of 6 is too large for the cylindrical face of radius 5: the most that fits is less than 5, where it closes up on its axis.");
        Assert.Equal(ModelingDiagnostics.ThickenFailed, r.Error!.Code);
    }

    [Fact]
    public void A_cylinder_inwards()
    {
        var round = FacesOf(new Cylinder(5, 10), GeomType.Cylinder);
        Assert.Equal(Math.PI * (25 - 16) * 10, Thicken(round, -1).Value.Volume, 6);
        Assert.Equal(Math.PI * (25 - 1) * 10, Thicken(round, -4).Value.Volume, 6);
        Assert.Equal(Math.PI * (25 - 1e-6) * 10, Thicken(round, -4.999).Value.Volume, 5);
        Assert.Equal(Math.PI * 25 * 10, Thicken(round, -(5 - 1e-6)).Value.Volume, 5);
        foreach (var past in new[] { 5, 5 + 1e-9, 5.001, 6, 9, 10, 11 })
            Refused(Thicken(round, -past), "the most that fits is less than 5,");
        // Outwards, and both ways within the radius
        Assert.Equal(Math.PI * (121 - 25) * 10, Thicken(round, 6).Value.Volume, 6);
        Assert.Equal(Math.PI * (36 - 16) * 10, Thicken(round, 1, new ThickenOptions { Both = true }).Value.Volume, 6);
        Refused(Thicken(round, 5, new ThickenOptions { Both = true }), "the most that fits is less than 5,");
    }

    [Fact]
    public void A_holes_wall_outwards_from_the_solid()
    {
        Part holed = new Box(20, 20, 10) - new Cylinder(3, 10);
        var wall = FacesOf(holed, GeomType.Cylinder);
        // The wall's normal points into the hole, towards its axis
        Assert.Equal(Math.PI * (9 - 4) * 10, Thicken(wall, 1).Value.Volume, 6);
        Assert.Equal(Math.PI * (9 - 0.01) * 10, Thicken(wall, 2.9).Value.Volume, 6);
        foreach (var past in new[] { 3, 4, 7 })
            Refused(Thicken(wall, past), "for the cylindrical face of radius 3: the most that fits is less than 3,");
        Assert.Equal(Math.PI * (16 - 9) * 10, Thicken(wall, -1).Value.Volume, 6);
    }

    [Fact]
    public void A_cone_to_its_narrow_end()
    {
        var side = FacesOf(new Cone(5, 2, 10), GeomType.Cone);
        // Its normal meets the axis 2 / cos(α) from the narrow end's rim; at that its rim closes to a point, which builds
        double limit = 2 / Math.Cos(Math.Atan(0.3));
        foreach (var under in new[] { 1, 1.9, 2, limit - 1e-6, limit })
            Assert.True(Thicken(side, -under).IsSuccess);
        foreach (var past in new[] { limit + 1e-6, 2.5, 4, 6 })
            Refused(Thicken(side, -past), "for the conical face: the most that fits is 2.08806130178, where its narrow end closes to a point on its axis.");
        Assert.True(Thicken(side, 6).IsSuccess);
    }

    [Fact]
    public void A_pointed_cone_inwards_at_all()
    {
        var side = FacesOf(new Cone(5, 0, 10), GeomType.Cone);
        Refused(Thicken(side, -0.1), "The conical face comes to a point on its axis, so it can't be thickened towards its axis at all.");
    }

    [Fact]
    public void A_sphere_inwards()
    {
        var face = new Sphere(5).Faces().ToList();
        Assert.Equal(4.0 / 3 * Math.PI * (125 - 27), Thicken(face, -2).Value.Volume, 5);
        Assert.Equal(4.0 / 3 * Math.PI * (125 - 0.001), Thicken(face, -4.9).Value.Volume, 5);
        foreach (var past in new[] { 5, 6, 9, 11 })
            Refused(Thicken(face, -past), "for the spherical face of radius 5: the most that fits is less than 5, where it closes up at its centre.");
    }

    [Fact]
    public void A_torus_inwards_to_its_tube_and_outwards_to_its_axis()
    {
        var face = new Torus(10, 2).Faces().ToList();
        // Pappus: the tube's area times the way round its centre line
        Assert.Equal(2 * Math.PI * Math.PI * 10 * (4 - 0.01), Thicken(face, -1.9).Value.Volume, 4);
        foreach (var past in new[] { 2, 3, 5 })
            Refused(Thicken(face, -past), "whose tube has a radius of 2: the most that fits is less than 2, where it closes up on the centre line of its tube.");
        // Outwards its inside reaches the axis at 8, a horn torus, which builds
        Assert.Equal(2 * Math.PI * Math.PI * 10 * (64 - 4), Thicken(face, 6).Value.Volume, 4);
        Assert.Equal(2 * Math.PI * Math.PI * 10 * (100 - 4), Thicken(face, 8).Value.Volume, 4);
        foreach (var past in new[] { 8.001, 9, 12 })
            Refused(Thicken(face, past), "for the toroidal face: the most that fits is 8, where its inside reaches the torus's axis.");
        // A quarter of one, inwards
        var quarter = FacesOf(new Torus(10, 2, majorAngle: 90), GeomType.Torus);
        Assert.True(Thicken(quarter, -1.9).IsSuccess);
        Refused(Thicken(quarter, -2.5), "the most that fits is less than 2,");
    }

    [Fact]
    public void A_half_cylinder_inwards()
    {
        var round = FacesOf(new Cylinder(5, 10, arcSize: 180), GeomType.Cylinder);
        Assert.Equal(Math.PI * (25 - 1) * 10 / 2, Thicken(round, -4).Value.Volume, 6);
        Refused(Thicken(round, -5.5), "the most that fits is less than 5,");
    }

    [Fact]
    public void A_freeform_face_by_its_sampled_curvature()
    {
        // A spline through points of a circle of radius 5, extruded: its curvature is read at points of the face
        var arc = Edge.MakeSpline([.. Enumerable.Range(0, 7).Select(i => new Point3D(5 * Math.Cos(i * Math.PI / 6), 5 * Math.Sin(i * Math.PI / 6), 0))]);
        Face face = Face.Extrude(arc, new Vector3D(0, 0, 10));
        Assert.Equal(GeomType.Extrusion, face.GeomType);
        var centre = face.Center();
        double inwards = face.NormalAt(centre).Dot(new Vector3D(-centre.X, -centre.Y, 0)) > 0 ? 1 : -1;
        Assert.True(Thicken(face, 4 * inwards).IsSuccess);
        var r = Thicken(face, 6 * inwards);
        Refused(r, "The thickness of 6 is too large for the face: the most that can fit is ");
        Assert.Contains("as it bends with that radius at (", r.Error!.Message, StringComparison.Ordinal);
        Assert.True(Thicken(face, -6 * inwards).IsSuccess);
    }

    [Fact]
    public void A_hollow_cylinder_whose_wall_passes_its_axis()
    {
        Part cylinder = new Cylinder(5, 10);
        var top = cylinder.Faces().OrderBy(Axis.Z).Last();
        var options = new OffsetOptions { Openings = [top] };
        Assert.Equal(Math.PI * (25 - 0.01) * 10 + Math.PI * 0.01 * 4.9, Offset(cylinder, -4.9, options).Value.Volume, 3);
        foreach (var past in new[] { 6, 9 })
            Refused(Offset(cylinder, -past, options), "the cylindrical face of radius 5 was moved");
    }

    [Fact]
    public void Offsets_that_rightly_lose_a_face_still_build()
    {
        // A rounded box offset inwards past its edges' radius loses their faces, and its corners come out sharp
        Part box = new Box(20, 20, 10);
        Part rounded = Fillet(box, box.Edges(), 1).Value;
        Assert.Equal(18 * 18 * 8, Offset(rounded, -1, new OffsetOptions { Kind = Kind.Intersection }).Value.Volume, 6);
        foreach (var t in new[] { 1.5, 2, 3 })
            Assert.Equal((20 - 2 * t) * (20 - 2 * t) * (10 - 2 * t), Offset(rounded, -t).Value.Volume, 6);
        // An L's inside corner, rounded, offset outwards past its radius
        Part l = new Box(20, 10, 10, align: Align.Min) + new Box(10, 20, 10, align: Align.Min);
        var inner = l.Edges().Where(e => Math.Abs(e.Center().X - 10) < 1e-6 && Math.Abs(e.Center().Y - 10) < 1e-6).ToList();
        Assert.True(Offset(Fillet(l, inner, 1).Value, 2).IsSuccess);
    }
}
