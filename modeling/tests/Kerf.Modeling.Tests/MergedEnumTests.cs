// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

// Unit R1 merged Kerf.Modeling's enums and records into the kernel's (rename spec B.5). Where their defaults or numbers
// differed, the survivors have explicit values and the modelling layer says its defaults; these pin that each old
// member keeps its meaning, and that what the modelling layer didn't take is refused.
using Kerf.Construction;
using Kerf.Exchange;
using Kerf.Geometry;
using Kerf.Meshing;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class MergedEnumTests
{
    [Fact]
    public void The_survivors_have_explicit_values()
    {
        // Transition: default(Transition) was Right; default(TransitionMode) is Transformed
        Assert.Equal([0, 1, 2], new[] { TransitionMode.Transformed, TransitionMode.RightCorner, TransitionMode.RoundCorner }.Select(v => (int)v));
        // ContinuityLevel's C1 was 1, C2 2: the kernel's C1 is 2, C2 4
        Assert.Equal([0, 1, 2, 3, 4, 5, 6], new[] { Continuity.C0, Continuity.G1, Continuity.C1, Continuity.G2, Continuity.C2, Continuity.C3, Continuity.CN }.Select(v => (int)v));
        // Unit's default was Micrometer; LengthUnit's is Millimeter
        Assert.Equal(LengthUnit.Millimeter, default(LengthUnit));
        Assert.Equal([0, 1], new[] { CurveFrameMode.Frenet, CurveFrameMode.CorrectedFrenet }.Select(v => (int)v));
    }

    [Fact]
    public void The_modelling_layer_says_its_defaults()
    {
        // A sweep transforms its section at a corner unless told otherwise, as before the merge
        Assert.Equal(TransitionMode.Transformed, ModelSweepOptions.Default.Transition);
        // Exports without options keep the modelling layer's own settings, not the kernel's
        Assert.Equal((0.01, 0.1, "Kerf.Modeling"), (ExportTolerances.Stl.LinearDeflection, ExportTolerances.Stl.AngularDeflection?.Radians, ExportTolerances.Stl.Producer));
        Assert.False(ExportTolerances.Gltf.Binary);
        Assert.Equal(LengthUnit.Millimeter, ExportTolerances.Step.Unit);
        // A mesh tolerance from a shape is the kernel's options, as MeshTolerances was
        MeshOptions tolerances = MeshOptions.For(new Box(10, 10, 10).Shape);
        Assert.Equal(0.2, tolerances.AngularDeflection?.Radians);
        Assert.False(tolerances.IsRelative);
    }

    [Fact]
    public void Each_continuity_the_modelling_layer_took_keeps_its_meaning_and_the_others_are_refused()
    {
        var c0 = new CenterArc(new Point3D(0, 0, 0), 2, Angle.FromDegrees(0), Angle.FromDegrees(90));
        var c1 = new Spline(new Point3D(-3, 3, 0), new Point3D(-4, 5, 0), new Point3D(-2, 7, 0));
        // C0, C1 and C2 make the blends they made as ContinuityLevel (lengths from CurveDifferentialTests)
        Assert.Equal(3.16227766017, new BlendCurve(c0, c1, Continuity.C0).Length, 9);
        Assert.Equal(3.190101400443163, new BlendCurve(c0, c1, Continuity.C1).Length, 9);
        foreach (Continuity other in new[] { Continuity.G1, Continuity.G2, Continuity.C3, Continuity.CN })
        {
            Assert.Throws<ArgumentOutOfRangeException>(() => new BlendCurve(c0, c1, other));
            Assert.Throws<ArgumentOutOfRangeException>(() => new Box(1, 2, 3).Edges().First().ConnectedEdges(new Box(1, 2, 3).Shape, other));
        }
    }

    [Fact]
    public void A_modelling_export_refuses_a_unit_for_its_shapes_and_takes_the_files_unit()
    {
        // Before 0.11 the modelling layer's Unit was the file's; the kernel's Unit is the shapes', and those are millimetres
        var box = new Box(10, 20, 30);
        Assert.Throws<ArgumentException>(() => Exporters3D.ExportStep(box, new MemoryStream(), new StepWriteOptions { Unit = LengthUnit.Inch }));
        var inches = new MemoryStream();
        Assert.True(Exporters3D.ExportStep(box, inches, new StepWriteOptions { FileUnit = LengthUnit.Inch }).IsSuccess);
        Assert.Contains("'INCH'", System.Text.Encoding.Latin1.GetString(inches.ToArray()));
    }
}
