// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Geometry;

namespace Kerf.Engine.Healing.Analysis;

/// <summary>
/// Where the meridian of a surface of revolution meets the axis, or comes nearest to it (Kerf, decision 79101). Every
/// point of the axis is at no distance from it in any direction, so with one direction across the axis chosen, the
/// meridian's poles are among the roots of its height in that direction: a scalar function, solved in closed form for a
/// line or a conic and by its control points and samples for the rest. The places where it comes nearest without a root
/// are given too: an arc that ends within tolerance of the axis may turn back before it. A place further from the axis
/// than a ten-thousandth of the meridian's size is no pole and isn't given: a ring's inside, or a root of a meridian that
/// isn't in a plane with the axis. How near each of the rest is is for the caller to measure.
/// </summary>
internal static class RevolutionPoles
{
    /// <summary>The meridian's parameters of its meetings with the axis inside the range, in no order.</summary>
    internal static List<double> Find(RevolutionSurface surface, double first, double last) => Find(surface, first, last, out _);

    /// <summary>As the other, and gives how far from the axis or from a pole counts as at it, whatever the tolerance.</summary>
    internal static List<double> Find(RevolutionSurface surface, double first, double last, out double reach)
    {
        Curve3D meridian = surface.BasisCurve;
        while (meridian is TrimmedCurve3D trimmed)
        {
            meridian = trimmed.BasisCurve;
        }

        Axis3D axis = surface.Axis;
        Vector3D along = axis.Direction.ToVector();
        Point3D origin = axis.Origin;
        Vector3D Across(Vector3D w) => w - (along * w.Dot(along));
        var found = new List<double>();
        double extent = 0.0;

        switch (meridian)
        {
            case LineCurve3D line:
            {
                // nearest to the axis: once, and nowhere on a line along it
                Vector3D from = Across(line.Axis.Origin - origin), step = Across(line.Axis.Direction.ToVector());
                double square = step.Dot(step);
                if (square > 1e-24)
                {
                    extent = Math.Sqrt(square);
                    Add(-from.Dot(step) / square);
                }
                break;
            }

            case ConicCurve3D conic:
            {
                Vector3D centre = Across(conic.Frame.Origin - origin);
                Vector3D x = Across(conic.Frame.XDirection.ToVector()), y = Across(conic.Frame.YDirection.ToVector());
                Vector3D side = Longest(x, Longest(y, centre));
                if (!(side.Magnitude > 1e-12))
                {
                    break;
                }

                side /= side.Magnitude;
                double c = centre.Dot(side), a = x.Dot(side), b = y.Dot(side);
                switch (conic)
                {
                    case CircleCurve3D circle:
                        extent = circle.Radius;
                        Turns(a * circle.Radius, b * circle.Radius, c);
                        break;
                    case EllipseCurve3D ellipse:
                        extent = ellipse.MajorRadius;
                        Turns(a * ellipse.MajorRadius, b * ellipse.MinorRadius, c);
                        break;
                    case HyperbolaCurve3D hyperbola:
                    {
                        // a cosh t + b sinh t + c = 0, a quadratic in e^t
                        extent = Math.Max(hyperbola.MajorRadius, hyperbola.MinorRadius);
                        double p = a * hyperbola.MajorRadius, q = b * hyperbola.MinorRadius;
                        Quadratic(0.5 * (p + q), c, 0.5 * (p - q), w =>
                        {
                            if (w > 0.0)
                            {
                                Add(Math.Log(w));
                            }
                        });
                        break;
                    }

                    case ParabolaCurve3D parabola:
                        extent = parabola.FocalLength;
                        Quadratic(a / (4.0 * parabola.FocalLength), b, c, Add);
                        break;
                }
                break;
            }

            default:
                try
                {
                    Sampled(meridian);
                }
                catch (Exception caught) when (Refusal.IsFailure(caught))
                {
                    // an offset curve has no value where its basis has no tangent: read as OCCT reads it
                }
                break;
        }

        double atPole = reach = 1e-4 * extent;
        found.RemoveAll(v => !(Across(meridian.Value(v) - origin).Magnitude <= atPole));
        return found;

        void Add(double v)
        {
            if (double.IsFinite(v) && v >= first && v <= last && !found.Exists(w => Math.Abs(w - v) <= Precision.PConfusion()))
            {
                found.Add(v);
            }
        }

        // p cos v + q sin v + c = 0, and where it is nearest
        void Turns(double p, double q, double c)
        {
            double size = Math.Sqrt((p * p) + (q * q)), middle = Math.Atan2(q, p);
            if (!(size > 0.0))
            {
                return;
            }

            double half = Math.Acos(Math.Clamp(-c / size, -1.0, 1.0));
            foreach (double v in (ReadOnlySpan<double>)[middle - half, middle + half])
            {
                for (double turn = v + (2.0 * Math.PI * Math.Ceiling((first - v) / (2.0 * Math.PI))); turn <= last; turn += 2.0 * Math.PI)
                {
                    Add(turn);
                }
            }
        }

        static void Quadratic(double p, double q, double c, Action<double> root)
        {
            double under = (q * q) - (4.0 * p * c);
            // no root: where it is nearest
            double r = -0.5 * (q + Math.CopySign(Math.Sqrt(Math.Max(under, 0.0)), q));
            if (p != 0.0)
            {
                root(r / p);
            }
            if (under >= 0.0 && r != 0.0)
            {
                root(c / r);
            }
        }

        void Sampled(Curve3D curve)
        {
            if (Precision.IsInfinite(first) || Precision.IsInfinite(last))
            {
                return;
            }

            // each stretch on which the curve is smooth. A B-spline's is passed over where its control points lie all on
            // one side of the axis and clear of it, as the curve lies between them
            var adaptor = new CurveAdaptor(curve, first, last);
            var ends = new NCollection_Array1<double>(1, adaptor.NbIntervals(Continuity.CN) + 1);
            adaptor.Intervals(ends, Continuity.CN);
            const int probes = 16;
            Vector3D side = new Vector3D(0, 0, 0);
            for (int i = 0; i <= probes; i++)
            {
                side = Longest(side, Across(curve.Value(first + ((last - first) * i / probes)) - origin));
            }

            double size = side.Magnitude;
            if (!(size > 0.0))
            {
                return;
            }

            side /= size;
            extent = size;
            for (int i = 1; i < ends.Upper(); i++)
            {
                double from = ends[i], to = ends[i + 1];
                if (to - from > Precision.PConfusion() && !(curve is BSplineCurve3D { IsPeriodic: false } spline && Clear(spline, 0.5 * (from + to), side, 1e-2 * size)))
                {
                    Stretch(curve, from, to, side);
                }
            }
        }

        bool Clear(BSplineCurve3D spline, double within, Vector3D side, double margin)
        {
            NCollection_Array1<double> knots = spline.InternalKnotSequence();
            NCollection_Array1<Point3D> poles = spline.InternalPoles();
            int low = knots.Lower() + spline.Degree, high = knots.Upper() - spline.Degree;
            while (high - low > 1)
            {
                int middle = (low + high) / 2;
                if (knots[middle] <= within)
                {
                    low = middle;
                }
                else
                {
                    high = middle;
                }
            }

            int above = 0, below = 0;
            for (int k = 0; k <= spline.Degree; k++)
            {
                int pole = low - knots.Lower() - spline.Degree + k;
                double height = (poles[poles.Lower() + pole] - origin).Dot(side);
                above += height > margin ? 1 : 0;
                below += height < -margin ? 1 : 0;
            }
            return above > spline.Degree || below > spline.Degree;
        }

        void Stretch(Curve3D curve, double from, double to, Vector3D side)
        {
            double Height(double v) => (curve.Value(v) - origin).Dot(side);
            double Slope(double v) => curve.EvalD1(v).D1.Dot(side);
            int cells = curve switch { BSplineCurve3D s => 2 * (s.Degree + 1), BezierCurve3D z => 4 * (z.Degree + 1), _ => 32 };

            // between two samples the height goes one way, or turns once
            double v0 = from, h0 = Height(from);
            for (int i = 1; i <= cells; i++)
            {
                double v1 = i == cells ? to : from + ((to - from) * i / cells), h1 = Height(v1);
                // a stretch's ends may be corners, where the slope is one side's or the other's
                double inset = 1e-6 * (v1 - v0), s0 = Slope(v0 + inset), s1 = Slope(v1 - inset);
                if (s0 * s1 < 0.0)
                {
                    double turn = Root(Slope, v0 + inset, v1 - inset, s0), height = Height(turn);
                    Crossing(v0, h0, turn, height);
                    Crossing(turn, height, v1, h1);
                    if (h0 * height > 0.0 && height * h1 > 0.0 && Math.Abs(height) < Math.Min(Math.Abs(h0), Math.Abs(h1)))
                    {
                        Add(turn);
                    }
                }
                else
                {
                    Crossing(v0, h0, v1, h1);
                }

                v0 = v1;
                h0 = h1;
            }

            void Crossing(double a, double ha, double b, double hb)
            {
                if (ha == 0.0)
                {
                    Add(a);
                }
                if (hb == 0.0)
                {
                    Add(b);
                }
                if (ha * hb < 0.0)
                {
                    Add(Root(Height, a, b, ha));
                }
            }
        }
    }

    private static Vector3D Longest(Vector3D a, Vector3D b) => a.Dot(a) >= b.Dot(b) ? a : b;

    private static double Root(Func<double, double> f, double a, double b, double fa)
    {
        for (int i = 0; i < 100; i++)
        {
            double middle = 0.5 * (a + b);
            if (!(middle > a && middle < b))
            {
                break;
            }

            double value = f(middle);
            if (value == 0.0)
            {
                return middle;
            }
            if (value > 0.0 == fa > 0.0)
            {
                a = middle;
            }
            else
            {
                b = middle;
            }
        }
        return 0.5 * (a + b);
    }
}
