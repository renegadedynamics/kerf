// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// The offset surface where its basis has a line of zero speed (decision 57002; decision 8's ruling; decision 2977,
/// occt-issues.md): its normal there is read from higher derivatives (<c>OffsetSurfaceUtils</c> through
/// <c>CSLib.Normal</c>), whose sign didn't follow the side. An offset of an extrusion of an offset hyperbola that meets its
/// vertex's centre of curvature (the vertex's radius of curvature is b²/a = 0.5, the curve offset 0.5 towards it) is a
/// smooth sheet at x = 14.7 on both sides of u = 0, but at 0 &lt; u &lt; 2.2e-5 it was evaluated at 14.3, on the other
/// side of its basis, 0.4 off the surface, with no word; its side is now taken by continuity with its neighbours
/// (decision 57002 where dS/du is under 1e-9, decision 60101 the rest of the band).
/// </summary>
public class OffsetSurfaceSingularNormalTests
{
    // The sweep's "offset extrusion of offset hyperbola, offset negated": x = 12 + 2 cosh t, z = sinh t, offset -0.5 in its
    // plane, extruded along (0, 0.3, 1), the extrusion offset -0.2
    private static OffsetSurface Surface()
    {
        var hyperbola = new HyperbolaCurve3D(new Frame3D(new Point3D(12, 0, 0), new Direction3D(0, -1, 0), new Direction3D(1, 0, 0)), 2, 1);
        var section = new OffsetCurve3D(hyperbola, -0.5, new Direction3D(0, 1, 0));
        return new OffsetSurface(new ExtrusionSurface(section, new Direction3D(0, 0.3, 1)), -0.2);
    }

    [Fact]
    public void Is_smooth_on_both_sides_of_the_line_of_zero_speed()
    {
        OffsetSurface s = Surface();
        foreach (double u in new[] { -1e-4, -1e-6, -1e-7, -1e-10, 0.0, 1e-10, 1e-8, 1e-7, 1e-6, 1e-5, 1e-4 })
        {
            Assert.Equal(14.7, s.Value(u, 0).X, 1e-6);
        }
    }

    [Fact]
    public void Is_on_its_own_sheet_across_the_whole_band_whose_normal_is_singular()
    {
        // Decision 60101: the basis's normal is read from higher derivatives wherever |dS/du ^ dS/dv| < 1e-9 (the sheet's
        // speed 7.5 u² times the sine of the 17° between the section and the extrusion, so out to |u| ≈ 2.2e-5), but
        // decision 57002 took the side only where dS/du itself was under 1e-9 (|u| < 1.15e-5): between them the offset
        // was still evaluated at 14.3, 0.4 off its surface, and the box sweep found it. Every point of the band and past
        // it, both ways, is on the sheet at 14.7 (it bends away from it by about 11 u², so within 1e-3 out to |u| = 7e-3;
        // the other sheet is 0.4 off), by each of the evaluations, D0 to D3
        OffsetSurface s = Surface();
        foreach (double magnitude in new[] { 1e-9, 1e-8, 1e-7, 1e-6, 1e-5, 1e-4, 1e-3 })
        {
            foreach (double m in new[] { 1.0, 1.1, 1.2, 1.5, 2.0, 2.2, 2.5, 3.0, 5.0, 7.0 })
            {
                foreach (int sign in new[] { -1, 1 })
                {
                    double u = sign * m * magnitude;
                    foreach (double v in new[] { -1.0, 0.0, 0.7 })
                    {
                        Point3D p = s.Evaluate(u, v);
                        Assert.True(Math.Abs(p.X - 14.7) < 1e-3, $"at u = {u}, v = {v}: x = {p.X}");
                        for (int order = 1; order <= 3; order++)
                        {
                            Point3D q = s.Derivatives(u, v, order).Point;
                            Assert.True(q.DistanceTo(p) < 1e-12, $"at u = {u}, v = {v}: order {order}'s point {q}, D0's {p}");
                        }
                    }
                }
            }
        }
    }

    [Fact]
    public void Its_folded_twin_keeps_each_sides_own_normal_across_the_band()
    {
        // Decision 60101 (decision 57002's review 1, L1, left then): the same section extruded along z, in its own plane,
        // is the plane y = 0 folded onto itself at u = 0 (the section's tangent turns back through z there), so its
        // normal is ±y, each side's by continuity: offset -0.2 to y = 0.2 for u > 0 and -0.2 for u < 0. Where the two
        // first derivatives are nearly parallel but neither is under 1e-9 (1.2e-5 ≲ |u| ≲ 1e-3), the offset was on the
        // other side for u > 0 (y = -0.2 from about 1.3e-5 to 4e-4)
        var hyperbola = new HyperbolaCurve3D(new Frame3D(new Point3D(12, 0, 0), new Direction3D(0, -1, 0), new Direction3D(1, 0, 0)), 2, 1);
        var s = new OffsetSurface(new ExtrusionSurface(new OffsetCurve3D(hyperbola, -0.5, new Direction3D(0, 1, 0)), new Direction3D(0, 0, 1)), -0.2);
        foreach (double magnitude in new[] { 1e-8, 1e-7, 1e-6, 1e-5, 1e-4, 1e-3, 1e-2 })
        {
            foreach (double m in new[] { 1.0, 1.5, 2.0, 3.0, 5.0 })
            {
                foreach (int sign in new[] { -1, 1 })
                {
                    double u = sign * m * magnitude;
                    Point3D p = s.Evaluate(u, 0);
                    Assert.True(Math.Abs(p.Y - 0.2 * sign) < 1e-9, $"at u = {u}: y = {p.Y}");
                    Assert.True(Math.Abs(p.X - 14.5) < 1e-4, $"at u = {u}: x = {p.X}");
                }
            }
        }
    }

    [Theory]
    [InlineData(1.3e-5)]
    [InlineData(2e-5)]
    [InlineData(3e-5)]
    [InlineData(1e-4)]
    public void Its_folded_twin_trimmed_just_past_the_fold_keeps_each_sides_own_normal(double end)
    {
        // Decision 60101 (its review 1): the folded twin's basis trimmed to u in [-end, 1], so the search for a regular
        // neighbour below a point of the band runs out of range, and the one neighbour above lies across the fold. Taking
        // its side put the point on the u > 0 side's sheet (y = 0.2 instead of -0.2, 0.4 off, with no word): at
        // -end <= u <= -1.3e-5 once decision 60101 searched there, and within about 1e-5 of the fold under decision
        // 57002's own one-sided search (from -1.15e-5 to the fold). The point's own N, where not zero, now keeps its side.
        // Within about 1e-9 of the fold the basis's first derivative rounds to zero, so N is exactly zero and nothing at
        // the point tells its side: there the lone neighbour's is taken (the offset of a fold jumps between its sheets at
        // the fold itself), and those points aren't asked for here
        var hyperbola = new HyperbolaCurve3D(new Frame3D(new Point3D(12, 0, 0), new Direction3D(0, -1, 0), new Direction3D(1, 0, 0)), 2, 1);
        var extrusion = new ExtrusionSurface(new OffsetCurve3D(hyperbola, -0.5, new Direction3D(0, 1, 0)), new Direction3D(0, 0, 1));
        var s = new OffsetSurface(new TrimmedSurface(extrusion, -end, 1, -3, 3), -0.2);
        var us = new List<double> { -end };
        foreach (double magnitude in new[] { 1e-8, 1e-7, 1e-6, 1e-5, 1e-4, 1e-3, 1e-2 })
        {
            foreach (double m in new[] { 1.0, 1.15, 1.3, 1.5, 2.0, 3.0, 5.0, 7.0 })
            {
                us.Add(m * magnitude);
                if (m * magnitude < end)
                {
                    us.Add(-m * magnitude);
                }
            }
        }
        foreach (double u in us)
        {
            Point3D p = s.Evaluate(u, 0);
            Assert.True(Math.Abs(p.Y - 0.2 * Math.Sign(u)) < 1e-9, $"trimmed from {-end}, at u = {u}: y = {p.Y}");
        }
    }

    [Fact]
    public void Is_evaluated_on_its_own_sheet_just_past_it()
    {
        // Before decision 57002: 14.3 at u = 1e-7, 0.4 from u = -1e-7
        Point3D near = Surface().Value(1e-7, 0), across = Surface().Value(-1e-7, 0);
        Assert.Equal(14.7, near.X, 1e-6);
        Assert.True(near.DistanceTo(across) < 1e-5, $"The offset at u = 1e-7 is {near.DistanceTo(across)} from u = -1e-7");
    }

    [Fact]
    public void Its_derivatives_turn_with_its_normal()
    {
        // The first derivative across u where the normal is read from higher derivatives points as the points run: its
        // y has the sign of the points' (before, the derivatives were those of the normal CSLib's reference derivative
        // gave, the opposite one on both sides)
        OffsetSurface s = Surface();
        foreach (double u in new[] { -1e-6, 1e-7, 1e-6 })
        {
            double h = 1e-8;
            double fd = (s.Value(u + h, 0).Y - s.Value(u - h, 0).Y) / (2 * h);
            Vector3D d1u = s.Derivative(u, 0, 1, 0);
            Assert.True(d1u.Y * fd > 0, $"at u = {u}: D1U.Y {d1u.Y}, the points' {fd}");
        }
    }
}
