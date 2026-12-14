// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// The finding's repro (three of its four facts failed on integration aa9183011, before decision 90220; all pass
/// now): the derivatives of a degree-20 rational Bezier face whose weights run 1 .. 10^4 .. 1 (the G2 proof
/// lane's "rational-w4" face). Along v the face is S = (x(u), 5 v, v^2), so S_v = (0, 5, 2v), S_vv = (0, 0, 2) and
/// S_uv = 0 exactly; x(u) and its derivatives at u = 0.9579970708742915 are from exact rational arithmetic on the same
/// poles and weights. D0 (de Boor) was right to the last bits; D1, D2, D3 and DN went through OCCT's BSplCLib::Bohm,
/// which expands the span in powers of (u - span start), and lost about 1e-5 of S_u and 1e-3 (absolute) of S_uv near
/// u = 1; the adaptor's cache expanded about the span's middle and lost the point itself at 1e-6. Since decisions
/// 90220 and 90221 (the stable path and the Bernstein cache) they are right.
/// </summary>
public class RationalBezierDerivativesTests
{
    private const double U = 0.9579970708742915, V = 0.5, Tol = 1e-9;
    private const double Xu = 27.982173796506356, Xuu = 79.700467377500885;

    private static (Point3D[] Poles, double[] Weights) Face(int degree = 20, double w = 4)
    {
        var poles = new Point3D[(degree + 1) * 3];
        var weights = new double[(degree + 1) * 3];
        for (int i = 0; i <= degree; i++)
        {
            double s = 2.0 * i / degree - 1;
            double x = s < 0 ? 3.7 * (1 + s) : 3.7 + 6.3 * s;
            poles[i * 3] = new Point3D(x, 0, 0);
            poles[i * 3 + 1] = new Point3D(x, 2.5, 0);
            poles[i * 3 + 2] = new Point3D(x, 5, 1);
            for (int j = 0; j < 3; j++)
                weights[i * 3 + j] = Math.Pow(10, w * (1 - Math.Abs(s)));
        }
        return (poles, weights);
    }

    private static BezierSurface Surface()
    {
        var (poles, weights) = Face();
        return new BezierSurface(new Grid<Point3D>(poles, 21, 3), new Grid<double>(weights, 21, 3));
    }

    private static void Near(Vector3D expected, Vector3D actual, string what)
    {
        double err = (actual - expected).Magnitude / Math.Max(1.0, expected.Magnitude);
        Assert.True(err < Tol, $"{what}: {actual} against exact {expected}, relative error {err:E2}");
    }

    private static void Near(Point3D expected, Point3D actual, string what)
        => Near(new Vector3D(expected.X, expected.Y, expected.Z), new Vector3D(actual.X, actual.Y, actual.Z), what);

    [Fact]
    public void Point_from_the_evaluator_is_exact()
        => Near(new Point3D(8.75, 2.5, 0.25), Surface().Evaluate(U, V), "D0");

    [Fact]
    public void Second_derivatives_of_a_steeply_weighted_degree_20_face_are_exact()
    {
        var d = Surface().Derivatives(U, V, 2);
        Near(new Point3D(8.75, 2.5, 0.25), d.Point, "D2 point");
        Near(new Vector3D(Xu, 0, 0), d.DerivativeU, "S_u");
        Near(new Vector3D(0, 5, 1), d.DerivativeV, "S_v");
        Near(new Vector3D(Xuu, 0, 0), d.DerivativeUU, "S_uu");
        Near(new Vector3D(0, 0, 2), d.DerivativeVV, "S_vv");
        Near(Vector3D.Zero, d.DerivativeUV, "S_uv");
    }

    [Fact]
    public void Derivatives_of_the_same_rational_curve_are_exact()
    {
        var (poles, weights) = Face();
        var row = Enumerable.Range(0, 21).Select(i => poles[i * 3]).ToArray();
        var w = Enumerable.Range(0, 21).Select(i => weights[i * 3]).ToArray();
        var d = new BezierCurve3D(row, w).Derivatives(U, 2);
        Near(new Point3D(8.75, 0, 0), d.Point, "curve D2 point");
        Near(new Vector3D(Xu, 0, 0), d.FirstDerivative, "C'");
        Near(new Vector3D(Xuu, 0, 0), d.SecondDerivative, "C''");
    }

    [Fact]
    public void The_adaptors_cached_evaluation_is_exact()
    {
        var a = new SurfaceAdaptor(Surface());
        Near(new Point3D(8.75, 2.5, 0.25), a.EvalD0(U, V), "adaptor D0");
        var d = a.EvalD2(U, V);
        Near(new Vector3D(Xu, 0, 0), d.D1U, "adaptor S_u");
        Near(new Vector3D(0, 0, 2), d.D2V, "adaptor S_vv");
        Near(Vector3D.Zero, d.D2UV, "adaptor S_uv");
    }
}
