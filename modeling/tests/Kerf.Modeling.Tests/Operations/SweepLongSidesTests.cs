// Lane FHM (kernel decision 84701): the check of a sweep's result took gigabytes, or all the memory there was, where a long
// flat side lay beside a small rounded corner. Judged by hand: every point of a section, at the signed offset t from the path in
// the path's plane, runs along the path's parallel at t, so the volume is the parallels' lengths added up over the section.
using Kerf.Construction;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class SweepLongSidesTests
{
    private static Point3D P(double x, double y, double z = 0) => new(x, y, z);

    private static Angle Deg(double degrees) => Angle.FromDegrees(degrees);

    // Kernel decision 84703: a loft whose search stopped at a limit isn't said to fold
    [Fact]
    public void An_unfinished_search_is_told_from_a_fold()
    {
        Diagnostic fold = Diagnostic.Error(ConstructionDiagnostics.LoftFolds, "x");
        Assert.False(SolidExtensions.SearchUnfinished(fold));
        Assert.True(SolidExtensions.SearchUnfinished(fold.WithValue("steps", 2).WithValue("work-limit", 1)));
        Assert.True(SolidExtensions.SearchUnfinished(fold.WithValue("pairs", 2).WithValue("pairs-limit", 1)));
    }

    private static Sketch Gutter(double outer, double inner) => FillOutline([
        new CenterArc(P(0, 0), outer, Deg(180), Deg(180)), new Line(P(outer, 0), P(inner, 0)),
        new CenterArc(P(0, 0), inner, Deg(0), Deg(-180)), new Line(P(-inner, 0), P(-outer, 0))]).Value;

    // The section's x to the left of the path seen from up, turned about the path
    private static Result<Swept<Part>> Along(Sketch section, Point3D[] path, bool close, Vector3D up, double turn)
    {
        var way = new Polyline(path, close: close);
        Vector3D along = (path[1] - path[0]) / (path[1] - path[0]).Magnitude;
        var start = Placement.FromFrame(Frame3D.At(way.PositionAt(0), up.Cross(along), along));
        return Sweep(start * Placement.Rotation(Deg(0), Deg(0), Deg(turn)) * section, way, new ModelSweepOptions { Corners = SweepCorners.Round });
    }

    // Legs 50 times the section's size took 0.4 GB, which these larger ones would take by the hundredfold: asked first, so that
    // without the mend the tests fail here and the larger ones aren't run
    private static void ASmallOneIsCheap()
    {
        long before = GC.GetAllocatedBytesForCurrentThread();
        var down = Placement.Rotation(Deg(40), Deg(35), Deg(30));
        Point3D D(double x, double y) => (down * Placement.Translation(x, y, 0)).Origin;
        _ = Along(Gutter(0.3, 0.21), [D(0, 0), D(15, 0), D(22.5, 15 * Math.Sqrt(3) / 2)], false, D3(down), 10);
        Assert.InRange(GC.GetAllocatedBytesForCurrentThread() - before, 1, 250_000_000);

        static Vector3D D3(Placement down) => (down * Placement.Translation(0, 0, 1)).Origin - down.Origin;
    }

    // Cases 292 of seed 2512 and 79 of seed 99 of lane SWC's random sweeps, gutters round closed paths of six corners: out of
    // memory under 4 GB, the second when others ran beside it. Set down by the generator's own placements: at the same points
    // written out, the first is refused before this check on a branch without that lane's mends, by its last digits
    [Theory]
    [InlineData("2512/292")]
    [InlineData("99/79")]
    public void A_gutter_round_a_closed_path_is_made_and_checked_in_little_memory(string name)
    {
        ASmallOneIsCheap();
        var (path, down, outer, inner, turn, volume) = name == "2512/292"
            ? (new Point3D[]
              {
                  P(-13.076402008423955, -4.251856933919425), P(-7.3360438214483406, -9.341374105319556), P(5.159940458395935, -5.495779144689374),
                  P(6.740614936673786, 0.4206704871453171), P(7.157813612406894, 13.03248029092022), P(-4.030413405929369, 5.356398139196621),
              }, Placement.Translation(36.59418850978567, -168.8390705589387, -18.169953216877754)
                 * Placement.Rotation(Deg(223.85900314145672), Deg(42.190291025764445), Deg(177.73124319395575)),
              0.7959129307400032, 0.5801356021891486, 95.57456529493192, 29.118052)
            : (new Point3D[]
              {
                  P(2.5560345427254862, -7.399878186183286), P(-6.939637774597585, -11.115714412108305), P(-13.211519330535385, -2.184364770455647),
                  P(-4.267471072211308, 12.01846402136114), P(9.455167115667122, 7.926922725471117), P(11.453064342554361, 2.478868839567871),
              }, Placement.Translation(-133.32352039093317, -61.13832567871471, -15.515260312480518)
                 * Placement.Rotation(Deg(0), Deg(230.45515475350206), Deg(11.962755477038563)),
              1.3686338209401048, 1.0163916977358747, 283.8057314249713, 87.135080);
        Vector3D along = path[1] - path[0];
        along *= 1 / along.Magnitude;
        var start = Placement.FromFrame(Frame3D.At(path[0], new Direction3D(-along.Y, along.X, 0), new Direction3D(along.X, along.Y, 0)));
        var swept = Sweep(down * start * Placement.Rotation(Deg(0), Deg(0), Deg(turn)) * Gutter(outer, inner),
                          (Wire)(down * new Polyline(path, close: true)).Wires()[0], new ModelSweepOptions { Corners = SweepCorners.Round });
        Assert.True(swept.IsSuccess, swept.Error?.Message);
        Assert.True(swept.Value.Shape.IsValid);
        Assert.Equal(volume, swept.Value.Shape.Volume, 2e-6 * volume);
    }
}
