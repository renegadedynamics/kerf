// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Healing;
using Kerf.Measurement;
using Kerf.Topology;
using Xunit;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary><see cref="RationalCoons"/>: the exact Coons patch of sides that are arcs (issue 137, decision 84301).</summary>
public class RationalCoonsTests
{
    // The farthest a side's points are from the edge it generated (projected onto that edge's curve)
    private static double Farthest(Edge side, Edge made)
    {
        Assert.True(side.TryGetCurve(out Curve3D? c, out Interval r));
        Assert.True(made.TryGetCurve(out Curve3D? m, out Interval mr));
        double farthest = 0;
        for (int i = 0; i <= 40; i++)
        {
            Point3D p = c!.Evaluate(r.At(i / 40.0));
            double nearest = Math.Min(p.DistanceTo(m!.Evaluate(mr.Minimum)), p.DistanceTo(m.Evaluate(mr.Maximum)));
            foreach (CurvePoint foot in m.Project(p))
                if (mr.Contains(foot.Parameter, 1e-9))
                    nearest = Math.Min(nearest, foot.Distance);
            farthest = Math.Max(farthest, nearest);
        }
        return farthest;
    }

    // A bowl of revolution (20 across, 17 deep) from 80 degrees down to `hole`, open over `slit` degrees: two wide arcs and
    // two ellipse-like arcs down its sides
    private static Edge[] SlitBowl(double slit, double hole)
    {
        static Point3D At(double down, double round)
        {
            double d = down * Math.PI / 180, r = round * Math.PI / 180;
            return new(20 * Math.Sin(d) * Math.Cos(r), 20 * Math.Sin(d) * Math.Sin(r), -17 * Math.Cos(d));
        }
        static Edge Through(Point3D a, Point3D b, Point3D c) => ShapeFactory.FromCurve(GeometryOperations.ArcThrough(a, b, c).Value).Value;
        Edge Rim(double down) => Through(At(down, slit / 2), At(down, 180), At(down, 360 - slit / 2));
        Edge Side(double round) => Through(At(80, round), At((80 + hole) / 2, round), At(hole, round));
        return [Rim(80), Side(slit / 2), Rim(hole), Side(-slit / 2)];
    }

    // The farthest the patch's surface is from the Coons formula applied to its own four sides
    private static double OffFormula(Face patch)
    {
        FaceSurface surface = patch.ToSurface().Value;
        var (us, vs) = surface.Bounds;
        Vector3D S(double u, double v) => surface.Evaluate(us.At(u), vs.At(v)) - Point3D.Origin;
        double farthest = 0;
        for (int i = 1; i < 12; i++)
            for (int j = 1; j < 12; j++)
            {
                double u = i / 12.0, v = j / 12.0;
                Vector3D coons = S(u, 0) * (1 - v) + S(u, 1) * v + S(0, v) * (1 - u) + S(1, v) * u
                    - S(0, 0) * ((1 - u) * (1 - v)) - S(1, 0) * (u * (1 - v)) - S(1, 1) * (u * v) - S(0, 1) * ((1 - u) * v);
                farthest = Math.Max(farthest, (coons - S(u, v)).Magnitude);
            }
        return farthest;
    }

    private static Face Exactly(Edge[] sides)
    {
        RationalCoons.Enabled.Value = true;
        try
        {
            return Surfaces.Coons(sides).Value.Shape;
        }
        finally
        {
            RationalCoons.Enabled.Value = false;
        }
    }

    [Theory]
    [InlineData(20, 30)]
    [InlineData(150, 45)]
    [InlineData(250, 60)]
    public void Arcs_give_the_Coons_formula_of_their_curves(double slit, double hole)
    {
        Edge[] sides = SlitBowl(slit, hole);
        Face patch = Exactly(sides);
        Assert.InRange(OffFormula(patch), 0, 1e-11);
        Assert.True(patch.Validate().IsValid);
        Assert.All(sides, side => Assert.InRange(patch.AllEdges().Min(made => Farthest(side, made)), 0, 1e-11));
    }

    // Issue 137: the patch jumped (296 to 524 mm² here) where the wide arcs pass 150 and 300 degrees, their conversion taking
    // another span, so that the surface blended other weights
    [Theory]
    [InlineData(210, 30)]
    [InlineData(210, 60)]
    [InlineData(60, 30)]
    [InlineData(60, 60)]
    public void The_patch_of_a_slit_bowl_goes_on_smoothly_as_its_arcs_pass_150_and_300_degrees(double slit, double hole)
    {
        double Area(double s) => Exactly(SlitBowl(s, hole)).IntegrateArea().Value;
        double before = Area(slit - 0.001), after = Area(slit + 0.001);
        Assert.InRange(Math.Abs(after - before), 0, 1e-4 * before);
    }

    // Until the change of shape is agreed the exact patch is made only where asked for: as given, nothing changes
    [Fact]
    public void The_filling_of_arcs_is_OCCTs_unless_the_exact_patch_is_asked_for()
    {
        Assert.False(RationalCoons.Enabled.Value);
        Assert.InRange(OffFormula(Surfaces.Coons(SlitBowl(60, 60)).Value.Shape), 0.01, 10);
    }

    // Sides opposite each other both lines: the ruled patch, which the filling makes exactly
    [Fact]
    public void Lines_opposite_each_other_leave_the_filling_as_it_is()
    {
        Point3D a = new(0, 0, 0), b = new(20, 0, 0), c = new(20, 20, 0), d = new(0, 20, 0);
        Edge Rise(Point3D p, Point3D q, double z) => ShapeFactory.FromCurve(GeometryOperations.ArcThrough(p, new((p.X + q.X) / 2, (p.Y + q.Y) / 2, z), q).Value).Value;
        Edge[] sides = [Rise(a, b, 5), ShapeFactory.Line(b, c).Value, Rise(c, d, 2), ShapeFactory.Line(d, a).Value];
        Assert.Equal(Surfaces.Coons(sides).Value.Shape.IntegrateArea().Value, Exactly(sides).IntegrateArea().Value);
    }
}
