// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.ShapeUpgrade;

/// <summary>What a unification may not do, forged: the check compares the faces surface by surface (decision 86904).</summary>
public class UnifiedAreasTests
{
    private static bool IsFlat(Shape face) =>
        Tool.Surface(ShapeCasts.Face(face)) is PlaneSurface plane && Math.Abs(new Vector3D(plane.CoordinateSystem.ZDirection).Z) > 0.9;

    // A plate's hole whose rims are lost from its two sides: summed over both planes the two areas cancelled. With a side through
    // the origin and centred on it, where a face lost adds nothing to the volume by the divergence theorem or adds it twice
    [Theory]
    [InlineData(0.0, true, true)]
    [InlineData(-2.5, true, true)]
    [InlineData(0.0, true, false)]
    [InlineData(-5.0, false, true)]
    public void AHolesRimsLostAreFound(double bottom, bool atBottom, bool atTop)
    {
        Shape box = Solid.Box(20, 20, 5, new Frame3D(new Point3D(0, 0, bottom), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
        Shape hole = Solid.Cylinder(3, 9, new Frame3D(new Point3D(10, 10, bottom - 2), Direction3D.UnitZ, Direction3D.UnitX)).Value.Shape;
        Shape plate = BooleanOperations.Cut([box], [hole], new BooleanOptions { Simplify = false }).Value.Shape;
        bool IsLost(Face face) => IsFlat(face) && (face.AsShape().AllVertices()[0].Point.Z < bottom + 1 ? atBottom : atTop);

        var builder = new BrepBuilder();
        var shell = new Shell();
        builder.MakeShell(ref shell);
        foreach (Face face in plate.AllFaces().Where(f => !IsLost(f)).Concat(box.AllFaces().Where(IsLost)))
        {
            builder.Add(shell, face);
        }
        shell.Closed(true);
        var solid = new Solid();
        builder.MakeSolid(ref solid);
        builder.Add(solid, shell);

        Assert.False(Unified.Kept(plate, solid, () => 1e-7));
        Assert.True(Unified.Kept(plate, plate, () => 1e-7));
    }
}
