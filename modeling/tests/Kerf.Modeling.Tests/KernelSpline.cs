namespace Kerf.Modeling.Tests;

using Kerf.Geometry;
using Kerf.Modeling;

/// <summary>
/// The kernel's closed interpolation through points, as OCCT's, whose bend breaks at the first point. It is what
/// <see cref="Spline"/> made for closed curves before decision 84507, and what build123d's closed spline is. Tests whose
/// subject is something else (lofts, sweeps, Booleans) keep their recorded figures on it.
/// </summary>
internal static class KernelSpline
{
    public static Curve Closed(params IEnumerable<Point3D> points) =>
        new(global::Kerf.Construction.ShapeFactory.FromCurve(BSplineCurve3D.Interpolate([.. points], new InterpolationOptions { Periodic = true, Tolerance = 1e-6 }).Value).Value);
}
