// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Engine.Healing.Checks;
using Kerf.Features;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.Construction;

/// <summary>
/// Lane KMU (decision 99506, placeholder), without corpus data: a cylinder cut at its seam keeps the seam once, along the
/// flat face. Drafting that face moves the edge off the seam, and the edge kept the modifier's placeholder as a second
/// curve on the cylinder, so the draft was refused.
/// </summary>
public class DraftSeamPieceTests
{
    private const double Radius = 5, Height = 12, Neutral = 1;

    private static Shape Half(bool beyond)
    {
        Shape cylinder = Primitives.Cylinder(Radius, Height).Value.Shape;
        Shape box = Primitives.Box(30, 30, 40).Value.Shape
            .Transformed(Transform3D.Translation(new Vector3D(-15, beyond ? -30 : 0, -10)), copyGeometry: true).Value.Shape;
        return BooleanOperations.Cut([cylinder], [box]).Value.Shape;
    }

    // The half cylinder with its flat face leaning by the angle about z = Neutral: each section at z is the half disc
    // less (or more) a strip as wide as the lean there, d√(r² − d²) + r² asin(d/r); Simpson's rule, 2000 steps
    private static double Leaning(double angle)
    {
        const int Steps = 2000;
        double Section(double z)
        {
            double d = Math.Tan(angle) * (z - Neutral);
            return Math.PI * Radius * Radius / 2 - (d * Math.Sqrt(Radius * Radius - d * d) + Radius * Radius * Math.Asin(d / Radius));
        }

        double sum = Section(0) + Section(Height);
        for (int i = 1; i < Steps; i++)
        {
            sum += (i % 2 == 0 ? 2 : 4) * Section(Height * i / Steps);
        }

        return sum * Height / Steps / 3;
    }

    [Theory]
    [InlineData(false, 0.05)]
    [InlineData(false, -0.08)]
    [InlineData(true, 0.05)]
    public void A_flat_face_along_a_cylinders_seam_drafts(bool beyond, double angle)
    {
        Shape half = Half(beyond);
        Face flat = Assert.Single(half.AllFaces(), f => f.Bounds().Value.Size.Y < 1e-3);
        var neutral = new Plane3D(new Point3D(0, 0, Neutral), Direction3D.UnitZ);

        var drafted = half.Draft([flat], Direction3D.UnitZ, Angle.FromRadians(angle), neutral);

        Assert.True(drafted.IsSuccess, drafted.Error?.ToString());
        Shape made = drafted.Value.Shape;
        Assert.True(new Analyzer(made).IsValid());
        Assert.Equal(4, made.AllFaces().Length);
        Assert.Equal(Leaning(angle), made.IntegrateVolume().Value, 1e-4);
        foreach (Edge edge in made.AllEdges())
        {
            Face[] faces = [.. made.AllFaces().Where(f => f.SubShapes<Edge>().Any(e => e.IsSame(edge.AsShape())))];
            Assert.NotEqual(FigureBasis.AtLeast, EdgeFigures.Of(edge, faces).Value.Distance.Basis);
        }
    }
}
