// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Numerics;
using Kerf.Engine;
using Kerf.Engine.Construction.Surfaces;
using Kerf.Engine.Geometry.Splines;
using Kerf.Geometry;

namespace Kerf.Construction;

/// <summary>
/// Kerf: the bilinearly blended Coons patch of four sides of which one or more are rational (arcs), exactly:
/// S(u, v) = (1 - v) C1(u) + v C3(u) + (1 - u) C4(v) + u C2(v) less the bilinear patch of the corners (decision 84301).
/// </summary>
/// <remarks>
/// OCCT's Stretch filling blends the sides' poles and, apart from them, their weights. For sides of equal weights that is a
/// Coons patch; for arcs it isn't: the surface follows the arcs' poles, which stand far outside a wide arc, and so jumps
/// where the arc's conversion takes another span (at 150° and at 300°).
/// </remarks>
internal static class RationalCoons
{
    private const double KnotTolerance = 1e-9;

    /// <summary>Whether the exact patch is made: off, so OCCT's filling is used as before, until its change of shape is agreed
    /// (decision 84301). Set for the calling thread's flow by the tests.</summary>
    internal static readonly AsyncLocal<bool> Enabled = new();

    /// <summary>The surface, or null where OCCT's filling is the one to use: not enabled, no side is rational, or two sides opposite each
    /// other are lines, so that the patch is the ruled surface of the other two, which the filling makes exactly.</summary>
    public static BSplineSurface? Make(BSplineCurve3D[] sides, Curve3D[] given)
    {
        if (!Enabled.Value || !sides.Any(s => s.IsRational) || (Straight(sides[0]) && Straight(sides[2])) || (Straight(sides[1]) && Straight(sides[3])))
        {
            return null;
        }
        var curves = new BSplineCurve3D[4];
        for (int i = 0; i < 4; i++)
        {
            // An arc in one span whatever its angle, its parameter close to the angle: its form never changes suddenly
            curves[i] = Arc(given[i]) ?? sides[i];
        }
        if (!BSplineCurves.Arrange(curves[0], curves[1], curves[2], curves[3], out var c1, out var c2, out var c3, out var c4, 1e-7))
        {
            return null;
        }
        Point3D origin = c1.StartPoint;
        var alongU = Direction.Of(c1, c3, origin);
        var alongV = Direction.Of(c4, c2, origin);
        if (alongU.Degree > BSplineSurface.MaxDegree || alongV.Degree > BSplineSurface.MaxDegree)
        {
            return null;
        }

        // With W the product of the two directions' weights, S W = [(1 - v) N1 + v N3](u) Wv(v) + Wu(u) [(1 - u) N4 + u N2](v)
        // - Wu Wv times the corners' bilinear patch, each N a side's numerator over its direction's weight: sums of products
        // of a function of u and one of v, so of their poles
        double[][] fu = alongU.Poles(), fv = alongV.Poles();
        int nu = alongU.Count, nv = alongV.Count;
        Vector3D b = c1.EndPoint - origin, c = c3.EndPoint - origin, d = c3.StartPoint - origin;
        var poles = new NCollection_Array2<Point3D>(1, nu, 1, nv);
        var weights = new NCollection_Array2<double>(1, nu, 1, nv);
        for (int i = 0; i < nu; i++)
        {
            for (int j = 0; j < nv; j++)
            {
                // [0] the weight, [1] it times the parameter, [2..4] the first side's numerator, [5..7] the second's
                double wu = fu[0][i], uwu = fu[1][i], wv = fv[0][j], vwv = fv[1][j];
                double w = wu * wv;
                double b0 = uwu * (wv - vwv), c0 = uwu * vwv, d0 = (wu - uwu) * vwv;
                double At(int k, double corner1, double corner2, double corner3) =>
                    fu[2 + k][i] * (wv - vwv) + fu[5 + k][i] * vwv + (wu - uwu) * fv[2 + k][j] + uwu * fv[5 + k][j]
                    - b0 * corner1 - c0 * corner2 - d0 * corner3;
                weights[i + 1, j + 1] = w;
                poles[i + 1, j + 1] = new Point3D(origin.X + At(0, b.X, c.X, d.X) / w, origin.Y + At(1, b.Y, c.Y, d.Y) / w, origin.Z + At(2, b.Z, c.Z, d.Z) / w);
                if (!(w > 0))
                {
                    return null;
                }
            }
        }
        return new BSplineSurface(poles, weights, alongU.Knots(), alongV.Knots(), alongU.Multiplicities(), alongV.Multiplicities(), alongU.Degree, alongV.Degree);
    }

    private static bool Straight(BSplineCurve3D curve) => curve.ControlPointCount == 2;

    /// <summary>
    /// An arc of a circle or an ellipse as one rational Bézier span of degree 4, whatever its angle up to a whole turn; null
    /// for any other curve. Its parameter is the tangent of a quarter of the angle from the arc's middle, so close to the
    /// angle (the speed at the ends 1.12 times the middle's at 150°, twice at 360°).
    /// </summary>
    private static BSplineCurve3D? Arc(Curve3D given)
    {
        double first = given.FirstParameter, last = given.LastParameter;
        Curve3D curve = given;
        while (curve is TrimmedCurve3D trimmed)
        {
            curve = trimmed.BasisCurve;
        }
        (Frame3D frame, double major, double minor) = curve switch
        {
            CircleCurve3D circle => (circle.Frame, circle.Radius, circle.Radius),
            EllipseCurve3D ellipse => (ellipse.Frame, ellipse.MajorRadius, ellipse.MinorRadius),
            _ => default,
        };
        double end = Math.Tan((last - first) / 8);
        if (!(major > 0) || !(end > 0) || !(end <= 1))
        {
            return null;
        }
        // With z running from 1 - i end to 1 + i end, z^4 / |z|^4 runs round the unit circle by the arc's angle about its
        // middle: the Bézier coefficients of z^4, each a product of the two ends, turned to the arc's middle, over those of
        // the square of |z|²
        var z0 = new Complex(1, -end);
        var z1 = new Complex(1, end);
        double q0 = 1 + end * end, q1 = 1 - end * end;
        double[] weights = [q0 * q0, q0 * q1, (q0 * q0 + 2 * q1 * q1) / 3, q0 * q1, q0 * q0];
        Complex middle = Complex.FromPolarCoordinates(1, 0.5 * (first + last));
        var poles = new NCollection_Array1<Point3D>(1, 5);
        var homogeneous = new NCollection_Array1<double>(1, 5);
        for (int k = 0; k < 5; k++)
        {
            Complex at = middle;
            for (int j = 0; j < 4; j++)
            {
                at *= j < k ? z1 : z0;
            }
            if (!(weights[k] > 0))
            {
                return null;
            }
            homogeneous[k + 1] = weights[k];
            poles[k + 1] = frame.Origin + new Vector3D(frame.XDirection) * (major * at.Real / weights[k]) + new Vector3D(frame.YDirection) * (minor * at.Imaginary / weights[k]);
        }
        // The ends exactly where the curve has them, as the sides must meet
        (poles[1], poles[5]) = (given.Evaluate(first), given.Evaluate(last));
        var knots = new NCollection_Array1<double>(1, 2);
        (knots[1], knots[2]) = (0, 1);
        var multiplicities = new NCollection_Array1<int>(1, 2);
        multiplicities[1] = multiplicities[2] = 5;
        return new BSplineCurve3D(poles, homogeneous, knots, multiplicities, 4);
    }

    // The functions of one parameter, over [0, 1], and the B-spline basis that holds them all exactly
    private sealed class Direction
    {
        private readonly BSplineCurve3D _first, _second;
        private readonly Point3D _origin;
        private readonly bool _alike;             // the two sides' weights are in one ratio: the first's serves both
        private readonly double _ratio = 1;
        private readonly List<(double At, int Smooth)> _inner = [];

        public int Degree { get; }

        public int Count { get; }

        private Direction(BSplineCurve3D first, BSplineCurve3D second, Point3D origin)
        {
            (_first, _second, _origin) = (first, second, origin);
            // Every inner knot of either, with the least smoothness a side has there
            foreach (var curve in (BSplineCurve3D[])[first, second])
            {
                double k0 = curve.Knot(curve.FirstUKnotIndex()), k1 = curve.Knot(curve.LastUKnotIndex());
                for (int k = curve.FirstUKnotIndex() + 1; k < curve.LastUKnotIndex(); k++)
                {
                    double at = (curve.Knot(k) - k0) / (k1 - k0);
                    int smooth = curve.Degree - curve.Multiplicity(k), same = _inner.FindIndex(x => Math.Abs(x.At - at) <= KnotTolerance);
                    if (same < 0)
                    {
                        _inner.Add((at, smooth));
                    }
                    else
                    {
                        _inner[same] = (_inner[same].At, Math.Min(_inner[same].Smooth, smooth));
                    }
                }
            }
            _inner.Sort((x, y) => x.At.CompareTo(y.At));
            // Alike, measured at more points than the two weights' product has coefficients to a span
            int degreeOfBoth = first.Degree + second.Degree;
            double[] breaks = [0, .. _inner.Select(x => x.At), 1];
            _ratio = Weight(second, 0) / Weight(first, 0);
            _alike = true;
            for (int s = 0; s + 1 < breaks.Length && _alike; s++)
            {
                for (int k = 0; k <= degreeOfBoth + 1 && _alike; k++)
                {
                    double t = breaks[s] + (breaks[s + 1] - breaks[s]) * k / (degreeOfBoth + 1);
                    _alike = Math.Abs(Weight(second, t) / Weight(first, t) / _ratio - 1) <= 1e-13;
                }
            }
            bool constant = _alike && !first.IsRational;
            int weightDegree = constant ? 0 : _alike ? Math.Max(first.Degree, second.Degree) : (first.IsRational ? first.Degree : 0) + (second.IsRational ? second.Degree : 0);
            int numerator = _alike ? Math.Max(first.Degree, second.Degree)
                : Math.Max(first.Degree + (second.IsRational ? second.Degree : 0), second.Degree + (first.IsRational ? first.Degree : 0));
            Degree = Math.Max(weightDegree + 1, numerator);
            Count = Degree + 1 + _inner.Sum(x => Degree - x.Smooth);
        }

        public static Direction Of(BSplineCurve3D first, BSplineCurve3D second, Point3D origin) => new(first, second, origin);

        public NCollection_Array1<double> Knots()
        {
            var knots = new NCollection_Array1<double>(1, _inner.Count + 2);
            knots[1] = 0;
            for (int i = 0; i < _inner.Count; i++)
            {
                knots[i + 2] = _inner[i].At;
            }
            knots[_inner.Count + 2] = 1;
            return knots;
        }

        public NCollection_Array1<int> Multiplicities()
        {
            var multiplicities = new NCollection_Array1<int>(1, _inner.Count + 2);
            multiplicities[1] = multiplicities[_inner.Count + 2] = Degree + 1;
            for (int i = 0; i < _inner.Count; i++)
            {
                multiplicities[i + 2] = Degree - _inner[i].Smooth;
            }
            return multiplicities;
        }

        // The poles of the weight, the weight times the parameter, and the two sides' numerators over that weight, from the
        // functions' values at the basis's Schoenberg points
        public double[][] Poles()
        {
            const int functions = 8;
            var flat = new NCollection_Array1<double>(1, Count + Degree + 1);
            BSplCLib.KnotSequence(Knots(), Multiplicities(), flat);
            var at = new NCollection_Array1<double>(1, Count);
            BSplCLib.BuildSchoenbergPoints(Degree, flat, at);
            var contact = new NCollection_Array1<int>(1, Count);
            var values = new double[Count * functions];
            for (int i = 0; i < Count; i++)
            {
                double t = Math.Clamp(at[i + 1], 0, 1);
                at[i + 1] = t;
                contact[i + 1] = 0;
                double w1 = Weight(_first, t), w2 = Weight(_second, t), w = _alike ? w1 : w1 * w2;
                Vector3D p1 = At(_first, t) - _origin, p2 = At(_second, t) - _origin;
                ReadOnlySpan<double> row = [w, w * t, w * p1.X, w * p1.Y, w * p1.Z, w * p2.X, w * p2.Y, w * p2.Z];
                row.CopyTo(values.AsSpan(i * functions));
            }
            BSplCLib.Interpolate(Degree, flat, at, contact, functions, values, out _);
            var poles = new double[functions][];
            for (int f = 0; f < functions; f++)
            {
                poles[f] = new double[Count];
                for (int i = 0; i < Count; i++)
                {
                    poles[f][i] = values[i * functions + f];
                }
            }
            return poles;
        }

        private static double Parameter(BSplineCurve3D curve, double t)
        {
            double k0 = curve.Knot(curve.FirstUKnotIndex()), k1 = curve.Knot(curve.LastUKnotIndex());
            return t >= 1 ? k1 : k0 + t * (k1 - k0);
        }

        private static Point3D At(BSplineCurve3D curve, double t) => curve.Evaluate(Parameter(curve, t));

        // The curve's weight function at t
        private static double Weight(BSplineCurve3D curve, double t)
        {
            if (!curve.IsRational)
            {
                return 1;
            }
            BSplCLib.D0(Parameter(curve, t), 0, curve.Degree, false, curve.InternalWeights()!, BSplCLib.NoWeights(), curve.InternalKnots(), curve.InternalMultiplicities(), out double weight);
            return weight;
        }
    }
}
