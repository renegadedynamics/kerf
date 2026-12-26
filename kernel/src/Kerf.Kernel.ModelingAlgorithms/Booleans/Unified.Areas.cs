// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Booleans;

internal static partial class Unified
{
    // The eight points of Gauss on -1 to 1 and their weights: exact to degree 15, a polynomial curve of degree 7 on a plane
    private static readonly double[] GaussAt = [0.1834346424956498, 0.5255324099163290, 0.7966664774136267, 0.9602898564975363];
    private static readonly double[] GaussWeight = [0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763];

    /// <summary>
    /// Whether the faces a unification took and those it made cover the same area of the same surfaces (decision 86904), within
    /// <paramref name="tolerance"/> along their bounds and 1e-8 of it: a cheap question, with no integral over a face. The area is
    /// taken round the faces' loops by Green's theorem, in closed form across the surface, so a face turned inside out counts
    /// as less than nothing, and one bounded by its holes alone as what they leave out. False where they differ or it can't
    /// tell; then the volumes decide.
    /// </summary>
    private static bool AreasAgree(List<Shape> gone, List<Shape> made, double tolerance)
    {
        var sum = new Covered();
        return gone.TrueForAll(f => sum.Add(ShapeCasts.Face(f), 1.0)) && made.TrueForAll(f => sum.Add(ShapeCasts.Face(f), -1.0)) && sum.IsNothing(tolerance);
    }

    private sealed class Covered
    {
        // A plane's faces add up along its normal, those of the round surfaces by the area they cover seen from outside
        private Vector3D _flat;
        private double _round;
        private double _all;
        private readonly Dictionary<Surface, (double Range, double Reach, double Scale)> _others = new(ReferenceEqualityComparer.Instance);

        internal bool Add(in Face face, double sign)
        {
            if (face.Orientation is not (Orientation.Forward or Orientation.Reversed))
            {
                return true;
            }
            Surface? surface = Tool.Surface(face, out Placement location);
            while (surface is TrimmedSurface trimmed)
            {
                surface = trimmed.BasisSurface;
            }
            if (surface is null)
            {
                return false;
            }
            double turned = face.Orientation == Orientation.Reversed ? -1.0 : 1.0;
            double scale = Math.Abs(location.Transform.ScaleFactor);

            // The surface's area up to v, for each unit of u; and how far v goes before the curve is taken in pieces
            Func<double, double> upTo;
            bool isTurn = false;
            switch (surface)
            {
                case PlaneSurface:
                    upTo = static v => v;
                    break;
                case CylindricalSurface cylinder:
                    upTo = v => cylinder.Radius * v;
                    break;
                case ConicalSurface cone:
                    double radius = cone.ReferenceRadius, slope = 0.5 * Math.Sin(cone.SemiAngle.Radians);
                    upTo = v => v * (radius + slope * v);
                    break;
                case SphericalSurface sphere:
                    upTo = v => sphere.Radius * sphere.Radius * Math.Sin(v);
                    isTurn = true;
                    break;
                case ToroidalSurface torus:
                    upTo = v => torus.MinorRadius * (torus.MajorRadius * v + torus.MinorRadius * Math.Sin(v));
                    isTurn = true;
                    break;
                default:
                    upTo = static v => v;
                    break;
            }

            double area = 0.0;
            Face forward = ShapeCasts.Face(face.Oriented(Orientation.Forward));
            for (var edges = new Explorer(forward, ShapeKind.Edge); edges.More(); edges.Next())
            {
                Edge edge = ShapeCasts.Edge(edges.Current());
                if (edge.Orientation is not (Orientation.Forward or Orientation.Reversed))
                {
                    continue;
                }
                if (Tool.CurveOnSurface(edge, forward, out double first, out double last) is not { } curve)
                {
                    return false;
                }
                area += (edge.Orientation == Orientation.Reversed ? 1.0 : -1.0) * Along(curve, first, last, upTo, isTurn);
            }

            if (surface is PlaneSurface plane)
            {
                area *= scale * scale;
                CoordinateSystem at = plane.CoordinateSystem;
                Vector3D normal = new Vector3D(at.XDirection).Transformed(location.Transform).Cross(new Vector3D(at.YDirection).Transformed(location.Transform)).Normalized();
                _flat += normal * (sign * turned * area);
                _all += Math.Abs(area);
            }
            else if (surface is ElementarySurface round)
            {
                area *= scale * scale;
                bool isMirrored = !round.CoordinateSystem.IsRightHanded ^ location.Transform.IsNegative;
                _round += sign * turned * (isMirrored ? -area : area);
                _all += Math.Abs(area);
            }
            else
            {
                (double range, double reach, double stretch) = _others.TryGetValue(surface, out var kept) ? kept : (0.0, 0.0, Stretch(surface));
                _others[surface] = (range + sign * turned * area, reach + Math.Abs(area), Math.Max(stretch, stretch * scale * scale));
            }
            return true;
        }

        internal bool IsNothing(double tolerance)
        {
            bool Small(double area, double of) => Math.Abs(area) <= Rounding * of + 4.0 * tolerance * Math.Sqrt(of);
            return Small(_flat.Magnitude, _all) && Small(_round, _all)
                && _others.Values.All(o => Small(o.Range * o.Scale, o.Reach * o.Scale));
        }

        // The largest of the surface's stretches from its parameters at a few points
        private static double Stretch(Surface surface)
        {
            surface.ParameterBounds(out double u0, out double u1, out double v0, out double v1);
            static double At(double first, double last, double part) =>
                double.IsInfinity(first) || double.IsInfinity(last) || Math.Abs(first) > 1e50 || Math.Abs(last) > 1e50
                    ? (Math.Abs(first) < 1e50 ? first : 0.0) + part
                    : first + part * (last - first);
            double largest = 0.0;
            foreach (double i in (ReadOnlySpan<double>)[0.21, 0.53, 0.83])
            {
                foreach (double j in (ReadOnlySpan<double>)[0.23, 0.51, 0.79])
                {
                    surface.D1(At(u0, u1, i), At(v0, v1, j), out _, out Vector3D du, out Vector3D dv);
                    largest = Math.Max(largest, du.Cross(dv).Magnitude);
                }
            }
            return largest;
        }
    }

    // The integral of upTo(v) du along a curve on a surface
    private static double Along(Curve2D curve, double first, double last, Func<double, double> upTo, bool isTurn)
    {
        while (curve is TrimmedCurve2D trimmed)
        {
            curve = trimmed.BasisCurve;
        }
        if (curve is LineCurve2D line)
        {
            Point2D a = line.Value(first), b = line.Value(last);
            if (a.X == b.X)
            {
                return 0.0;
            }
            int steps = isTurn ? 1 + (int)Math.Min(1000.0, Math.Abs(b.Y - a.Y)) : 1;
            return Pieces(line, first, last, steps, upTo);
        }
        if (curve is BSplineCurve2D spline)
        {
            // span by span, a curve on past its knots as one piece either side; each short enough for a round surface
            double sum = 0.0, from = first;
            int steps = isTurn ? 2 : 1;
            for (int i = 1; i <= spline.KnotCount; i++)
            {
                double knot = spline.Knot(i);
                if (knot > from && knot < last)
                {
                    sum += Pieces(spline, from, knot, steps, upTo);
                    from = knot;
                }
            }
            return sum + Pieces(spline, from, last, steps, upTo);
        }
        return Pieces(curve, first, last, 8, upTo);
    }

    private static double Pieces(Curve2D curve, double first, double last, int count, Func<double, double> upTo)
    {
        double sum = 0.0, half = 0.5 * (last - first) / count;
        for (int i = 0; i < count; i++)
        {
            double middle = first + (2 * i + 1) * half;
            for (int k = 0; k < GaussAt.Length; k++)
            {
                Curve2D.ResD1 above = curve.EvalD1(middle + half * GaussAt[k]), below = curve.EvalD1(middle - half * GaussAt[k]);
                sum += GaussWeight[k] * half * (upTo(above.Point.Y) * above.D1.X + upTo(below.Point.Y) * below.D1.X);
            }
        }
        return sum;
    }
}
