// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Offsets;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>A hollow with edges lying off the faces they bound, hidden by the edges' own tolerances, came out valid and wrong (decision 189901).</summary>
public class OffsetSeamsTests
{
    // Two bosses of radius 10 and height 20, their centres 15 apart, on a block 100 x 100 x 50, made as Kerf.Modeling makes it
    private static readonly Lazy<Shape> Part = new(() =>
    {
        Shape Boss(double y) => Solid.Cylinder(10, 20, new Frame3D(new Point3D(20, y, 50), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0))).Value.Shape;
        Shape part = Solid.Box(new Point3D(-50, -50, 0), new Point3D(50, 50, 50)).Value.Shape;
        foreach (double y in new[] { -7.5, 7.5 })
        {
            part = part.Fuse(Boss(y)).Value.Shape.Simplify(new SimplifyOptions { CheckResult = false }).Value.Shape;
        }
        return part.AllSolids().Single();
    });

    private static Face Bottom => Part.Value.AllFaces().Single(static f => f.BoundsOrThrow(optimal: true).Maximum.Z < 1e-6);

    // The bosses' room parts in two, one about each axis (decision 2893): 171.7 across, 20 high. The engine's solid isn't valid, and a repair makes it
    // so by cutting four edges short of the faces they bound, by up to 11.9, and giving them that tolerance
    [Fact]
    public void A_repaired_hollow_whose_edges_lie_off_its_faces_is_refused()
    {
        double turn = Math.Asin(0.75), room = 2 * (5.1 * 5.1 * (turn + Math.PI / 2) + 5.1 * 5.1 / Math.Tan(turn)), circles = 200 * Math.PI - (200 * Math.Acos(0.75) - 15 * Math.Sqrt(43.75));
        double right = 500000 + 20 * circles - 90.2 * 90.2 * 45.1 - 20 * room;
        Assert.Equal(141290.21626635693, right, 1e-6);
        var options = new OffsetOptions { Tolerance = 1.577973387228061e-5, IntersectAllFaces = true, Join = JoinKind.Intersection };
        Result<ShapeWithHistory<Shape>> made = Part.Value.ThickSolid([Bottom], -4.9, options);
        if (made.IsSuccess)
        {
            Assert.Equal(right, made.Value.Shape.IntegrateVolumeOrThrow(), 1e-3);
            return;
        }
        Assert.True(made.TryGetInvalid(out ShapeWithHistory<Shape>? invalid));
        Shape repaired = invalid.Shape.Fix(new FixOptions { CheckResult = false }).Value.Shape;
        if (Math.Abs(repaired.IntegrateVolumeOrThrow() - right) > 1e-3 && repaired.Validate().IsValid)
        {
            Diagnostic? wrong = OffsetVolumes.CheckFaces(Part.Value, -4.9, JoinKind.Intersection, repaired, [Bottom], "The hollow solid");
            Assert.Equal(DiagnosticCode.InvalidResult, wrong?.Code);
            Assert.Contains("from a face it bounds", wrong!.Message, StringComparison.Ordinal);
        }
    }

    // A cylinder of radius 10 whose top edge is drawn with a radius out by the gap, and given the tolerance, all to a scale
    private static Shape Cylinder(double gap, double tolerance, double scale = 1)
    {
        Shape cylinder = new Copy(new ApiMakeCylinder(10 * scale, 40 * scale).Shape()).InternalShape();
        var builder = new BrepBuilder();
        foreach (Edge edge in cylinder.AllEdges().Where(e => e.BoundsOrThrow(optimal: true).Minimum.Z > 39 * scale))
        {
            var top = new Circle3D(new Frame3D(new Point3D(0, 0, 40 * scale), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), (10 + gap) * scale);
            builder.UpdateEdge(edge, new CircleCurve3D(top), tolerance * scale);
        }
        return cylinder;
    }

    // The tolerance says where to look, and only what is measured there refuses. The input's own looseness is no fault of the offset's
    [Theory]
    [InlineData(2, 2.5, 1e-7, true)]
    [InlineData(0, 2.5, 1e-7, false)]
    [InlineData(0.5, 0.9, 1e-7, false)]
    [InlineData(2, 2.5, 2.5, false)]
    public void Only_an_edge_really_off_its_face_is_refused(double gap, double tolerance, double inputs, bool refused)
    {
        foreach (double scale in new[] { 0.01, 1, 100 })
        {
            Diagnostic? found = OffsetSeams.Parted(Cylinder(0, inputs, scale), Cylinder(gap, tolerance, scale), -scale, "The offset's result");
            Assert.Equal(refused, found is not null);
            if (refused)
            {
                Assert.True(found!.TryGetValue("gap", out double measured));
                Assert.Equal(gap * scale, measured, 1e-3 * scale);
            }
        }
    }

    // The public check asks this and no more, as a closed hollow's room may be as small as it likes; Check asks it too
    [Fact]
    public void The_public_check_of_the_edges_asks_nothing_else()
    {
        Shape input = Cylinder(0, 1e-7), off = Cylinder(2, 2.5), same = Cylinder(0, 2.5);
        Diagnostic? wrong = OffsetVolumes.CheckEdges(input, -1, off, "The hollow solid");
        Assert.Equal(DiagnosticCode.InvalidResult, wrong?.Code);
        Assert.Equal(wrong!.Message, OffsetVolumes.Check(input, -1, JoinKind.Arc, off, "The hollow solid", isWall: true)?.Message);
        Assert.Null(OffsetVolumes.CheckEdges(input, -1, same, "The hollow solid"));
        Assert.NotNull(OffsetVolumes.Check(input, -1, JoinKind.Arc, same, "The hollow solid", isWall: true));
        using var source = new CancellationTokenSource();
        source.Cancel();
        Assert.Throws<OperationCanceledException>(() => OffsetVolumes.CheckEdges(input, -1, same, "The hollow solid", source.Token));
    }

    // Measuring a loose edge hears a cancel, given or in force; a result with none is not measured, and passes
    [Fact]
    public void Measuring_a_loose_edge_can_be_canceled()
    {
        using var source = new CancellationTokenSource();
        source.Cancel();
        Assert.Throws<OperationCanceledException>(() => OffsetSeams.Parted(Cylinder(0, 1e-7), Cylinder(0, 2.5), -1, "The offset's result", source.Token));
        Assert.Null(OffsetSeams.Parted(Cylinder(0, 1e-7), Cylinder(0, 1e-7), -1, "The offset's result", source.Token));
    }

    // A circle written as a B-spline runs at another speed than the same circle drawn straight on the cylinder, so the points the two are followed at aren't
    // the same, and lie off the chords between each other's by up to 1.2e-3 on a radius of 10. That is no gap, however thin the wall
    [Theory]
    [InlineData(0.01)]
    [InlineData(0.001)]
    public void A_curve_of_another_parameter_on_the_same_line_is_no_gap(double wall)
    {
        Shape cylinder = Cylinder(0, 1e-7);
        foreach (Edge edge in cylinder.AllEdges().Where(e => e.BoundsOrThrow(optimal: true).Minimum.Z > 39))
        {
            var top = new CircleCurve3D(new Circle3D(new Frame3D(new Point3D(0, 0, 40), new Direction3D(0, 0, 1), new Direction3D(1, 0, 0)), 10));
            new BrepBuilder().UpdateEdge(edge, top.ToBSpline().Value, 0.1);
        }
        Assert.Null(OffsetSeams.Parted(Cylinder(0, 1e-7), cylinder, -wall, "The offset's result"));
    }
}
