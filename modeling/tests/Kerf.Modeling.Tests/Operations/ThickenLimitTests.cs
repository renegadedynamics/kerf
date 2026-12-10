using Kerf.Offsets;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;
using OffsetOperations = Kerf.Offsets.OffsetOperations;

/// <summary>
/// Thickening a curved face towards a centre it curves about by its radius or more is refused, saying the most that fits; an
/// offset or wall that keeps a face moved past its centre fails (decisions 2578 to 2581; Swarf's request 11). Each case at, under and past
/// its limit; what builds under the limit builds as it did.
/// </summary>
public class ThickenLimitTests
{
    private static void Refused<T>(Result<T> result, string saying)
    {
        Assert.False(result.IsSuccess);
        Assert.Contains(result.Diagnostics, d => d.Code == OffsetDiagnostics.TooLarge);
        Assert.Contains(saying, result.Error!.Message, StringComparison.Ordinal);
    }

    private static List<Face> FacesOf(Shape shape, GeometryKind type) => [.. shape.Faces().Where(f => f.GeometryKind == type)];

    [Fact]
    public void Swarfs_example_is_refused()
    {
        Part cylinder = new Cylinder(5, 10);
        var round = cylinder.Faces().Where(f => f.GeometryKind == GeometryKind.Cylinder).ToList();
        var r = Thicken(round, -6);
        Refused(r, "The thickness of 6 is too large for the cylindrical face of radius 5: the most that fits is less than 5, where it closes up on its axis.");
        Assert.Equal(ModelingDiagnostics.ThickenFailed, r.Error!.Code);
    }

    [Fact]
    public void A_cylinder_inwards()
    {
        var round = FacesOf(new Cylinder(5, 10), GeometryKind.Cylinder);
        Assert.Equal(Math.PI * (25 - 16) * 10, Thicken(round, -1).Value.Volume, 6);
        Assert.Equal(Math.PI * (25 - 1) * 10, Thicken(round, -4).Value.Volume, 6);
        Assert.Equal(Math.PI * (25 - 1e-6) * 10, Thicken(round, -4.999).Value.Volume, 5);
        Assert.Equal(Math.PI * 25 * 10, Thicken(round, -(5 - 1e-6)).Value.Volume, 5);
        foreach (var past in new[] { 5, 5 + 1e-9, 5.001, 6, 9, 10, 11 })
            Refused(Thicken(round, -past), "the most that fits is less than 5,");
        // Outwards, and both ways within the radius
        Assert.Equal(Math.PI * (121 - 25) * 10, Thicken(round, 6).Value.Volume, 6);
        Assert.Equal(Math.PI * (36 - 16) * 10, Thicken(round, 1, new ModelThickenOptions { BothDirections = true }).Value.Volume, 6);
        Refused(Thicken(round, 5, new ModelThickenOptions { BothDirections = true }), "the most that fits is less than 5,");
    }

    [Fact]
    public void A_holes_wall_outwards_from_the_solid()
    {
        Part holed = new Box(20, 20, 10) - new Cylinder(3, 10);
        var wall = FacesOf(holed, GeometryKind.Cylinder);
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
        var side = FacesOf(new Cone(5, 2, 10), GeometryKind.Cone);
        // Its normal meets the axis 2 / cos(α) from the narrow end's rim; at that its rim closes to a point, which builds
        double limit = 2 / Math.Cos(Math.Atan(0.3));
        foreach (var under in new[] { 1, 1.9, 2, limit - 1e-6, limit })
            Assert.True(Thicken(side, -under).IsSuccess);
        foreach (var past in new[] { limit + 1e-6, 2.5, 4, 6 })
            Refused(Thicken(side, -past), "for the conical face: the most that fits is 2.08806130178, where its narrow end closes to a point on its axis.");
        Assert.True(Thicken(side, 6).IsSuccess);
    }

    [Fact]
    public void A_pointed_cone_inwards_up_to_its_wide_end()
    {
        // Refused outright by decision 2582; built in halves as outwards (decision 2818), this centred cone (so moved: decision
        // 2817) among them, up to where its rim's normal meets the axis, 5 / cos(α) from it
        var side = FacesOf(new Cone(5, 0, 10), GeometryKind.Cone);
        double limit = 5 / Math.Cos(Math.Atan(0.5));
        foreach (var under in new[] { 0.1, 2, 5, limit - 1e-6 })
            Assert.Equal(SharpTip(5, 10, -under), Thicken(side, -under).Value.Volume, 6);
        foreach (var past in new[] { limit + 1e-3, 6, 10 })
            Refused(Thicken(side, -past), "for the conical face: the most that fits is 5.59016994375, where its wide end closes to a point on its axis.");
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
        var quarter = FacesOf(new Torus(10, 2, majorAngle: Angle.FromDegrees(90)), GeometryKind.Torus);
        Assert.True(Thicken(quarter, -1.9).IsSuccess);
        Refused(Thicken(quarter, -2.5), "the most that fits is less than 2,");
    }

    [Fact]
    public void A_half_cylinder_inwards()
    {
        var round = FacesOf(new Cylinder(5, 10, sweepAngle: Angle.FromDegrees(180)), GeometryKind.Cylinder);
        Assert.Equal(Math.PI * (25 - 1) * 10 / 2, Thicken(round, -4).Value.Volume, 6);
        Refused(Thicken(round, -5.5), "the most that fits is less than 5,");
    }

    [Fact]
    public void A_freeform_face_by_its_sampled_curvature()
    {
        // A spline through points of a circle of radius 5, extruded: its curvature is read at points of the face
        var arc = new Spline([.. Enumerable.Range(0, 7).Select(i => new Point3D(5 * Math.Cos(i * Math.PI / 6), 5 * Math.Sin(i * Math.PI / 6), 0))]).Edge;
        Face face = (Face)global::Kerf.Construction.Sweeps.Extrude(arc, new Vector3D(0, 0, 10)).Value.Shape;
        Assert.Equal(GeometryKind.Extrusion, face.GeometryKind);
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
        var top = cylinder.Faces().OrderBy(Axis3D.ZAxis).Last();
        var options = new ModelOffsetOptions { Openings = [top] };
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
        Assert.Equal(18 * 18 * 8, Offset(rounded, -1, new ModelOffsetOptions { Join = JoinKind.Intersection }).Value.Volume, 6);
        foreach (var t in new[] { 1.5, 2, 3 })
            Assert.Equal((20 - 2 * t) * (20 - 2 * t) * (10 - 2 * t), Offset(rounded, -t).Value.Volume, 6);
        // An L's inside corner, rounded, offset outwards past its radius
        Part l = new Box(20, 10, 10, align: Align.Minimum) + new Box(10, 20, 10, align: Align.Minimum);
        var inner = l.Edges().Where(e => Math.Abs(e.Center().X - 10) < 1e-6 && Math.Abs(e.Center().Y - 10) < 1e-6).ToList();
        Assert.True(Offset(Fillet(l, inner, 1).Value, 2).IsSuccess);
    }

    // A pointed cone's side thickened outwards by t with sharp joins: the offset cone carried on to its own tip, t / sin(α)
    // beyond the apex, α its half-angle; the section (apex, rim, offset rim, offset tip) turned a whole turn (Pappus)
    private static double SharpTip(double radius, double height, double t)
    {
        double a = Math.Atan(radius / height), s = Math.Sin(a), c = Math.Cos(a);
        (double R, double Z)[] p = [(0, height), (radius, 0), (radius + t * c, t * s), (0, height + t / s)];
        double moment = 0;
        for (int i = 0; i < p.Length; i++)
            moment += (p[i].R * p[(i + 1) % 4].Z - p[(i + 1) % 4].R * p[i].Z) * (p[i].R + p[(i + 1) % 4].R) / 6;
        return 2 * Math.PI * Math.Abs(moment);
    }

    [Fact]
    public void A_pointed_cones_side_outwards_across_its_tip()
    {
        // Swarf's request 68 (decision 2709): a success reaching the whole space, with a volume of 3.7e102; now the thick cone
        // with its sharp tip, the cone built in two halves where OCCT can't close it whole
        var side = global::Kerf.Construction.Primitives.Cone(10, 0, 20).Value.Shape.Faces().Single(f => f.GeometryKind == GeometryKind.Cone);
        var thick = Thicken(side, 2).Value;
        Assert.Equal(SharpTip(10, 20, 2), thick.Volume, 6);
        Assert.Equal(1671.27663, thick.Volume, 4);
        Assert.Equal(20 + 2 / Math.Sin(Math.Atan(0.5)), thick.Bounds().Value.Maximum.Z, 1e-5);
        Assert.Equal(SharpTip(10, 20, 0.1), Thicken([side], 0.1).Value.Volume, 6);
        // Inwards too, built in halves (decision 2818): the cone carried down its axis
        Assert.Equal(SharpTip(10, 20, -2), Thicken(side, -2).Value.Volume, 6);
        Assert.Equal(1168.6218053, Thicken(side, -2).Value.Volume, 6);
        // Its tip down; and one made by turning a line that meets the axis, whose normal faces the axis, so outwards is negative
        Assert.Equal(SharpTip(10, 20, 2), Thicken(global::Kerf.Construction.Primitives.Cone(0, 10, 20).Value.Shape.Faces().Single(f => f.GeometryKind == GeometryKind.Cone), 2).Value.Volume, 6);
        var turned = (Face)global::Kerf.Construction.Sweeps.Revolve(global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 10), new Point3D(6, 0, 0)).Value, Axis3D.ZAxis, Angle.FromDegrees(360), copyProfile: true).Value.Shape;
        Assert.Equal(GeometryKind.Cone, turned.GeometryKind);
        Assert.Equal(SharpTip(6, 10, 2), Thicken(turned, -2).Value.Volume, 6);
        // The cone's shell, its faces thickened one by one and joined
        var shell = Thicken((Shell)global::Kerf.Healing.HealingOperations.Sew(global::Kerf.Construction.Primitives.Cone(10, 0, 20).Value.Shape.Faces().Select(face => (Shape)face), new global::Kerf.Healing.SewOptions { Tolerance = 1e-6 }).Value.Shape, 2);
        Assert.True(shell.IsSuccess, shell.Error?.Message);
        Assert.True(shell.Value.Volume < 1e4);
    }

    [Fact]
    public void Half_a_pointed_cones_side_outwards_builds_its_sharp_tip()
    {
        // The offset cone carried on to its own tip, 2 / sin(α) above the apex: the section (apex, rim, offset rim, offset tip)
        // turned half a turn (Pappus)
        double s = Math.Sin(Math.Atan(0.5)), c = Math.Cos(Math.Atan(0.5));
        (double R, double Z)[] p = [(0, 20), (10, 0), (10 + 2 * c, 2 * s), (0, 20 + 2 / s)];
        double moment = 0;
        for (int i = 0; i < p.Length; i++)
            moment += (p[i].R * p[(i + 1) % 4].Z - p[(i + 1) % 4].R * p[i].Z) * (p[i].R + p[(i + 1) % 4].R) / 6;
        var half = global::Kerf.Construction.Primitives.Cone(10, 0, 20, sweepAngle: Angle.FromDegrees(180)).Value.Shape.Faces().Single(f => f.GeometryKind == GeometryKind.Cone);
        var thick = Thicken(half, 2).Value;
        Assert.Equal(Math.PI * Math.Abs(moment), thick.Volume, 6);
        Assert.Equal(20 + 2 / s, thick.Bounds().Value.Maximum.Z, 1e-5);
    }

    [Fact]
    public void A_hemispheres_pole_and_a_turned_face_meeting_its_axis()
    {
        // A sphere's pole is a degenerate edge as a cone's apex is, and its offset is a sphere's: it builds both ways
        var dome = global::Kerf.Construction.Primitives.Sphere(5, new global::Kerf.Construction.SphereOptions { MinLatitude = Angle.FromDegrees(0), MaxLatitude = Angle.FromDegrees(90), SweepAngle = Angle.FromDegrees(360) }).Value.Shape.Faces().Where(f => f.GeometryKind == GeometryKind.Sphere).ToList();
        Assert.Equal(2.0 / 3 * Math.PI * (343 - 125), Thicken(dome, 2).Value.Volume, 6);
        Assert.Equal(2.0 / 3 * Math.PI * (125 - 27), Thicken(dome, -2).Value.Volume, 6);
        // A spline turned about an axis it meets: OCCT can't build its offset there, and says so
        var bowl = (Face)global::Kerf.Construction.Sweeps.Revolve(new Spline([new Point3D(0, 0, 0), new Point3D(3, 0, 2), new Point3D(5, 0, 6), new Point3D(6, 0, 10)]).Edge, Axis3D.ZAxis, Angle.FromDegrees(360), copyProfile: true).Value.Shape;
        // Away from the axis it is built and found not valid; towards it, not built
        foreach (var t in new[] { 2, 0.5 })
            Assert.Equal(DiagnosticCode.InvalidResult, Thicken(bowl, t).Error!.Code);
        foreach (var t in new[] { -2, -0.5 })
            Assert.Equal(ModelingDiagnostics.ThickenFailed, Thicken(bowl, t).Error!.Code);
    }

    [Fact]
    public void A_rounded_tapers_corner_outwards_builds_its_sharp_tip()
    {
        // A round of a taper opening out at 10°: a quarter of a cone from the cap's corner, its apex's edge degenerate. Thickened
        // outwards its offset is carried on to its own tip, 1 / sin(10°) below the corner (the section turned a quarter turn)
        var tapered = Extrude([global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-20 * 0.5, 20 * 0.5), new Interval(-20 * 0.5, 20 * 0.5)), checkResult: true).Value], 10, new ModelExtrudeOptions { Taper = Angle.FromDegrees(-10), TaperCorners = TaperCorners.Rounded }).Value;
        var round = tapered.Faces().First(f => f.GeometryKind == GeometryKind.Cone && f.Edges().Count == 3);
        double a = Math.PI / 18, s = Math.Sin(a), c = Math.Cos(a), rim = 10 * Math.Tan(a);
        (double R, double Z)[] p = [(0, 0), (0, -1 / s), (rim + c, 10 - s), (rim, 10)];
        double moment = 0;
        for (int i = 0; i < p.Length; i++)
            moment += (p[i].R * p[(i + 1) % 4].Z - p[(i + 1) % 4].R * p[i].Z) * (p[i].R + p[(i + 1) % 4].R) / 6;
        Assert.Equal(Math.PI / 2 * Math.Abs(moment), Thicken(round, 1).Value.Volume, 6);
        // Inwards, built in halves split through its middle (kernel decision 2818, which refused it as half a cone was): the
        // cone carried up its axis 1 / sin(10°), the quarter of its section turned
        (double R, double Z)[] q = [(0, 0), (rim, 10), (rim - c, 10 + s), (0, 1 / s)];
        double inwards = 0;
        for (int i = 0; i < q.Length; i++)
            inwards += (q[i].R * q[(i + 1) % 4].Z - q[(i + 1) % 4].R * q[i].Z) * (q[i].R + q[(i + 1) % 4].R) / 6;
        Assert.Equal(Math.PI / 2 * Math.Abs(inwards), Thicken(round, -1).Value.Volume, 6);
    }

    [Fact]
    public void Kerf_Modelings_failure_at_a_cones_apex_is_the_kernels_alone()
    {
        // The kernel's thickening across a cone's apex with its split into halves turned off: the layer's failure is its error,
        // with no advice added, carrying what was made
        var side = global::Kerf.Construction.Primitives.Cone(10, 0, 20).Value.Shape.Faces().Single(f => f.GeometryKind == GeometryKind.Cone);
        side.AsShape().TryAs(out Kerf.Topology.Face face);
        var whole = OffsetOperations.Thickened(face, 2, new Kerf.Offsets.OffsetOptions { Tolerance = 1e-5, IntersectAllFaces = true, Join = Kerf.Geometry.JoinKind.Intersection },
                                               null, default, splitAtApexes: false);
        var failure = SolidExtensions.ThickenFailure(whole);
        Assert.Equal(OffsetDiagnostics.ConeApex, failure.Error.Code);
        Assert.Equal(whole.Error!.Message, failure.Error.Message);
        Assert.True(failure.TryGetInvalid(out _));
    }
}
