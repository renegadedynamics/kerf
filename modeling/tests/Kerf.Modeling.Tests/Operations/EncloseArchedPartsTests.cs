using Kerf.Construction;
using Kerf.Modeling;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Operations;

/// <summary>
/// Patches with arc sides next to each other, sewn into real parts: 0.13.1 enclosed both of these, and ab4ad50cb refused them with modeling.sew-inconsistent.
/// The boxes are in SewingPaceTests. The volumes are under the exact Coons patch of the four sides, integrated without Kerf.
/// </summary>
public class EncloseArchedPartsTests
{
    // A housing 40 x 60 x 19 whose walls next to the origin are arched 2 and 3, hollowed from below 1.5 from its walls and its top corners
    [Fact(Skip = "Open: modeling.sew-inconsistent where a patch's arc sides meet; lane patch-seam")]
    public void An_arched_housing_encloses_with_its_patched_lid()
    {
        const double w = 40, d = 60, h = 19, t = 1.5;
        Point3D[] corner = [new(0, 0, h), new(w, 0, h), new(w, d, h), new(0, d, h)];
        double[] rise = [2, 3, 0, 0];
        List<IShape> faces = [], lid = [];
        for (int i = 0; i < 4; i++)
        {
            Point3D a = corner[i], b = corner[(i + 1) % 4], up = new((a.X + b.X) / 2, (a.Y + b.Y) / 2, h + rise[i]);
            ModelShape top = rise[i] == 0 ? new Line(a, b) : new ThreePointArc(a, up, b);
            Face wall = FillOutline((Edge[])[top.Edges()[0], .. new Polyline(b, new Point3D(b.X, b.Y, 0), new Point3D(a.X, a.Y, 0), a).Edges()]).Value.Faces()[0];
            faces.Add(wall);
            lid.Add(wall.Edges().MaxBy(e => e.PositionAt(0.5).Z)!);
        }
        // The hollow's five faces and the ring left of the floor, from the plain housing
        Part plain = new Box(w, d, h, align: Align.Minimum) - Placement.Translation(t, t, 0) * new Box(w - 2 * t, d - 2 * t, h - t, align: Align.Minimum);
        faces.AddRange(plain.Faces().Where(f => f.Center() is var m && m.X > 1e-3 && m.X < w - 1e-3 && m.Y > 1e-3 && m.Y < d - 1e-3 && m.Z < h - 1e-3).Cast<IShape>());
        Holds(faces, lid, 12696.4935);
    }

    // A sixty-degree sector of a ring 7 thick and 28 high, its outside of radius 34 bowed out by 1.4: the outside taken off and patched
    [Fact(Skip = "Open: modeling.sew-inconsistent where a patch's arc sides meet; lane patch-seam")]
    public void A_bowed_rings_sector_encloses_with_its_outside_patched()
    {
        const double R = 34, h = 28, bow = 1.4, t = 7;
        var profile = FillOutline((Edge[])[new ThreePointArc(new Point3D(R, 0, 0), new Point3D(R + bow, h / 2, 0), new Point3D(R, h, 0)).Edges()[0],
                                           .. new Polyline(new Point3D(R, h, 0), new Point3D(R - t, h, 0), new Point3D(R - t, 0, 0), new Point3D(R, 0, 0)).Edges()]).Value;
        Part sector = Revolve(Frame3D.XZ * profile, Axis3D.ZAxis, Angle.FromDegrees(60)).Value;
        Face outside = sector.Faces().Single(f => f.GeometryKind is not (GeometryKind.Plane or GeometryKind.Cylinder));
        Holds([.. sector.Faces().Where(f => !f.IsSame(outside))], [.. outside.Edges()], 7122.8555);
    }

    private static void Holds(IReadOnlyList<IShape> faces, IReadOnlyList<IShape> loop, double volume)
    {
        Result<Patch> patch = Patch.Make(loop);
        Assert.True(patch.IsSuccess, patch.Error?.Message);
        var made = Enclose([.. faces, patch.Value]);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.IsValid);
        Assert.Equal(volume, made.Value.Volume, 5e-3);
    }
}
