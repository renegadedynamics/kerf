namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;
using static Kerf.Modeling.Operations;

/// <summary>
/// OCCT #1630 through the modelling layer, where the corrected Frenet frame failed and the layer fell back on Frenet: the
/// minimal-twist frame sweeps it in the frame asked, and a frame is never changed behind the caller's back (kernel decision
/// 86003).
/// </summary>
public class SweepFramesTests
{
    private static Face Disc() => global::Kerf.Construction.ShapeFactory.FromWire(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value]).Value).Value;

    private static Edge Path() =>
        new Bezier([new Point3D(0, 0, 0), new Point3D(0, 0, 15), new Point3D(15, 15, 15), new Point3D(15, 15, 0)]).Edge;

    [Fact]
    public void The_minimal_twist_frame_sweeps_it_without_a_word()
    {
        var swept = Sweep(Disc(), Path());
        Assert.True(swept.IsSuccess, swept.ToString());
        Assert.Empty(swept.Diagnostics);
        var part = (Part)swept.Value.Shape;
        Assert.True(part.IsValid);
        // The disc's area times the path's length (Pappus): no corner, and the disc square to the path all along
        Assert.Equal(Math.PI * Path().Length, part.Volume, 1e-4 * Math.PI * Path().Length);
        Assert.Equal(ModelSweepFrame.MinimalTwist, swept.Value.Report.Frame);
        Assert.True(swept.Value.Report.LargestTwist.Degrees < 0.01, swept.Value.Report.ToString());
    }

    [Fact]
    public void Holes_turn_with_the_outside()
    {
        // A tube: the wall is the difference of two pipes in one frame, so it is the same thickness all along
        using var warnings = WarningLog.Open();
        var section = global::Kerf.Construction.ShapeFactory.FromWires(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 1)).Value]).Value, [global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([global::Kerf.Construction.ShapeFactory.Circle(new Circle3D(Frame3D.XY, 0.5)).Value]).Value], planarOnly: true, fix: true).Value;
        var tube = Sweep(section, Path(), new ModelSweepOptions { Clean = false }).Value.Shape.Solids()[0];
        var solid = Sweep(Disc(), Path(), new ModelSweepOptions { Clean = false }).Value.Shape.Solids()[0];
        Assert.True(tube.IsValid);
        Assert.Equal(solid.Volume * 0.75, tube.Volume, 2);
    }

    [Fact]
    public void An_up_direction_along_the_path_is_refused()
    {
        // The path sets off along z, so z can't say how the section turns there
        var swept = Sweep(Disc(), Path(), new ModelSweepOptions { Frame = ModelSweepFrame.Up(new Vector3D(0, 0, 1)), Clean = false });
        Assert.Equal(ModelingDiagnostics.SweepUpAlongPath, swept.Error!.Code);
    }

    [Fact]
    public void A_path_in_the_section_s_plane_fails_too()
    {
        var along = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)).Value;
        var e = Sweep(Disc(), along, new ModelSweepOptions { Clean = false });
        Assert.True(e.IsFailure);
        Assert.Contains("in the section's plane", e.Error!.Message);
    }

    [Fact]
    public void A_frame_is_a_direction_or_a_rail()
    {
        var straight = global::Kerf.Construction.ShapeFactory.Line(new Point3D(0, 0, 0), new Point3D(0, 0, 10)).Value;
        var beside = global::Kerf.Construction.ShapeFactory.Line(new Point3D(5, 0, 0), new Point3D(5, 0, 10)).Value;
        ModelSweepOptions[] modes =
        [
            new() { Frame = ModelSweepFrame.Up(new Vector3D(1, 0, 0)), Clean = false },
            new() { Frame = ModelSweepFrame.Up((Vector3D)new Direction3D(0, 1, 0)), Clean = false },
            new() { Frame = ModelSweepFrame.Rail(beside), Clean = false },
            new() { Frame = ModelSweepFrame.Rail(global::Kerf.Construction.ShapeFactory.FromEdgesInAnyOrder([beside]).Value), Clean = false },
        ];
        foreach (var mode in modes)
            Assert.Equal(Math.PI * 10, Sweep(Disc(), straight, mode).Value.Shape.Solids()[0].Volume, 5);
        foreach (var mode in modes)
            Assert.Equal(Math.PI * 10, Sweep([Disc(), Placement.Translation(0, 0, 10) * Disc()], straight, mode with { Multisection = true }).Value.Shape.Solids()[0].Volume, 5);
    }

    [Fact]
    public void An_up_direction_needs_a_length() =>
        KerfAssert.Throws<ArgumentException>(() => ModelSweepFrame.Up(new Vector3D(0, 0, 0)));

    [Fact]
    public void A_solid_of_no_volume_fails()
    {
        // The direction in the profile's plane; sections in one plane (decision 1927)
        var extrude = Assert.ThrowsAny<Exception>(() => (Solid)global::Kerf.Construction.Sweeps.Extrude(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value, new Vector3D(1, 0, 0)).Value.Shape);
        Assert.Contains("encloses no volume", extrude.Message);
        var loft = Assert.ThrowsAny<Exception>(() => (Solid)global::Kerf.Construction.Sweeps.Loft([.. ((IEnumerable<Wire>)[global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 10 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / 2.0, 10 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 10 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(10 / -2.0, 10 / 2.0, 0))], closed: true).Value, global::Kerf.Construction.ShapeFactory.Polygon([Frame3D.XY.FromLocalCoordinates(new Point3D(6 / 2.0, 6 / 2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(6 / 2.0, 6 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(6 / -2.0, 6 / -2.0, 0)), Frame3D.XY.FromLocalCoordinates(new Point3D(6 / -2.0, 6 / 2.0, 0))], closed: true).Value]).Select(shape => ((IShape)shape).AsShape())]).Value.Shape);
        Assert.Contains("encloses no volume", loft.Message);
        Assert.Equal(10 * 10 * 3, ((Solid)global::Kerf.Construction.Sweeps.Extrude(global::Kerf.Construction.ShapeFactory.FromSurface(new PlaneSurface(new Plane3D(new CoordinateSystem(Frame3D.XY))), (new Interval(-10 * 0.5, 10 * 0.5), new Interval(-10 * 0.5, 10 * 0.5)), checkResult: true).Value, new Vector3D(0, 0, 3)).Value.Shape).Volume, 1e-9);
    }
}
