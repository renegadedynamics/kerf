using Kerf.Construction;
using Kerf.Exchange;
using Kerf.Offsets;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public partial class QuietWarningTests
{
    [Fact]
    public void A_surface_loft_between_two_points_notes_that_it_is_closed()
    {
        Wire Ring(double z) => (Wire)(Placement.Translation(0, 0, z) * new Circle(10).Faces()[0].OuterWire().Value);
        Shape Tip(double z) => ShapeFactory.VertexAt(P(0, 0, z));
        Says(ModelingDiagnostics.LoftSurfaceClosed, SurfaceLoft([Tip(0), (Shape)Ring(10), Tip(20)]));
        Quiet(SurfaceLoft([Tip(0), (Shape)Ring(10)]));
        Quiet(SurfaceLoft([(Shape)Ring(0), (Shape)Ring(10)]));
    }

    [Fact]
    public void Thicken_says_a_NormalOverride_that_names_no_side()
    {
        ModelThickenOptions Up(double x, double y, double z) => new() { NormalOverride = new Vector3D(x, y, z) };
        IShape tube = new Cylinder(10, 20).Faces().First(f => f.GeometryKind == GeometryKind.Cylinder), flat = new Rectangle(10, 10);
        IShape dome = new Sphere(10).Faces()[0];
        Says(ModelingDiagnostics.ThickenSideUnclear, Thicken(tube, 2, Up(1, 0, 0)));
        Says(ModelingDiagnostics.ThickenSideUnclear, Thicken(flat, 2, Up(1, 0, 0)));
        Says(ModelingDiagnostics.ThickenSideUnclear, Thicken(dome, 2, Up(0, 0, 1)));
        Quiet(Thicken(tube, 2));
        Quiet(Thicken(flat, 2, Up(0, 0, 1)));
        Quiet(Thicken(flat, 2, Up(0, 0, -1)));
        Quiet(Thicken(flat, 2, Up(1, 0, 0.01)));
        var cap = Face.FromSurface(new SphericalSurface(new CoordinateSystem(Frame3D.XY), 10), (new Interval(0, 2 * Math.PI), new Interval(0.2, 1.2))).Value;
        Quiet(Thicken((IShape)cap, 2, Up(0, 0, 1)));
    }
}
