// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Classification;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Geometry.Bounds;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.BRepClass3d;

/// <summary>
/// Decision 97201: a B-spline face whose pcurves reach past its surface's range further than its patches can be carried on
/// (decision 96302: their rounding would grow past 2^16) has no patches, so every line that may reach its box is unproved
/// (decision 96301). Where its box holds the point (or is the whole space), every line from the point may reach it: the
/// classifier says UNKNOWN after the first such line, not after hundreds (trj7_b1-ec-214's solid: 415 lines, half a second
/// to 15 seconds a point). Both sides of <see cref="SolidExplorer.UnprovedEveryLine"/>: a sheet x = 10u, y = 10v (exact,
/// by its poles at the knots' Greville points) whose last u span is 1e-6 wide, its face reaching past it.
/// </summary>
public class ClassifierEveryLineTests
{
    private const double LastSpan = 1e-6;

    // A cubic sheet on [0, 1]^2: x = 10u and y = 10v exactly, z a bump in v alone, its last u span LastSpan wide
    private static BSplineSurface Sheet()
    {
        double[] uFlat = [0, 0, 0, 0, 0.5, 1 - LastSpan, 1, 1, 1, 1];
        double[] vGreville = [0, 1.0 / 3, 2.0 / 3, 1];
        const int nu = 6, nv = 4;
        var poles = new Point3D[nu * nv];
        for (int i = 0; i < nu; i++)
        {
            double greville = (uFlat[i + 1] + uFlat[i + 2] + uFlat[i + 3]) / 3;
            for (int j = 0; j < nv; j++)
            {
                poles[(i * nv) + j] = new Point3D(10 * greville, 10 * vGreville[j], j is 1 or 2 ? 1 : 0);
            }
        }

        return new BSplineSurface(new Grid<Point3D>(poles, nu, nv), [0, 0.5, 1 - LastSpan, 1], [0, 1], [4, 1, 1, 4], [4, 4], 3, 3);
    }

    // A face on the surface whose pcurves are the rectangle [u0, u1] x [v0, v1] (lines)
    private static Face Rect(Surface s, double u0, double u1, double v0, double v1)
    {
        var w = new MakeWire();
        (Point2D a, Point2D b)[] sides = [(new(u0, v0), new(u1, v0)), (new(u1, v0), new(u1, v1)), (new(u1, v1), new(u0, v1)), (new(u0, v1), new(u0, v0))];
        foreach (var (a, b) in sides)
        {
            var d = new Vector2D(a, b);
            w.Add(new MakeEdge(new LineCurve2D(a, new Direction2D(d.X, d.Y)), s, 0.0, d.Magnitude).InternalEdge());
        }

        Face f = new MakeFace(s, w.InternalWire()).InternalFace();
        Kerf.Engine.Construction.Library.BrepLibrary.BuildCurves3d(f);
        return f;
    }

    [Fact]
    public void A_face_past_range_without_patches_leaves_every_line_from_inside_its_box_unproved()
    {
        BSplineSurface sheet = Sheet();
        // Inside its range the sheet is x = 10u, y = 10v; 5,000 widths of its last span past it, the span's cubic carried on is
        // that only to its rounding grown by (1 + 2r)^3 = 1e12 (8.5e-5 off here): what decision 96302's limit refuses
        Assert.Equal(new Point3D(5, 5, 0.75), sheet.Value(0.5, 0.5), new PointComparer(1e-12));
        Point3D past = sheet.Value(1.005, 0.5);
        Assert.True(new Vector3D(new Point3D(10.05, 5, 0.75), past).Magnitude < Math.Pow(1 + (2 * 5000), 3) * 1e-15 * 10, $"{past}");

        // Carried 1e-2 past a span 1e-6 wide: (1 + 2e4)^3 = 8e12 past 2^16, no patches
        Face face = Rect(sheet, 0, 1.01, 0, 1);
        Assert.True(SplinePatches.ReachesPast(face));
        Assert.Null(SplinePatches.Of(face));
        var box = new Box();
        Kerf.Engine.Measurement.Bounds.Add(face, ref box, false);
        Assert.False(box.IsWhole);

        var explorer = new SolidExplorer(face);
        // Inside its box, the strip past the range included: every line may reach it
        Assert.True(explorer.UnprovedEveryLine(face, new Point3D(5, 5, 0.3)));
        Assert.True(explorer.UnprovedEveryLine(face, new Point3D(10.05, 5, 0.3)));
        // Outside its box: a line may miss it, and is tried
        Assert.False(explorer.UnprovedEveryLine(face, new Point3D(50, 5, 0.3)));
        Assert.False(explorer.UnprovedEveryLine(face, new Point3D(5, 5, 20)));
    }

    [Fact]
    public void A_face_past_range_with_carried_on_patches_leaves_lines_to_their_proof()
    {
        // Carried 10 widths of its 1e-6 span (21^3 = 9,261, within 2^16): patches, so the proof decides each line
        Face face = Rect(Sheet(), 0, 1 + (10 * LastSpan), 0, 1);
        Assert.True(SplinePatches.ReachesPast(face));
        Assert.NotNull(SplinePatches.Of(face));
        var explorer = new SolidExplorer(face);
        Assert.False(explorer.UnprovedEveryLine(face, new Point3D(5, 5, 0.3)));

        // Inside the surface's range: nothing past it to carry on
        Face inside = Rect(Sheet(), 0, 0.9, 0, 1);
        Assert.False(SplinePatches.ReachesPast(inside));
        Assert.False(new SolidExplorer(inside).UnprovedEveryLine(inside, new Point3D(5, 5, 0.3)));
    }

    private sealed class PointComparer(double tolerance) : IEqualityComparer<Point3D>
    {
        public bool Equals(Point3D a, Point3D b) => a.DistanceTo(b) <= tolerance;

        public int GetHashCode(Point3D p) => 0;
    }
}
