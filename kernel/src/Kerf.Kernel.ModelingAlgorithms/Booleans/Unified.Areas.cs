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

    // What the areas say of a unification: every surface covered as before, one they can't tell of, or one that isn't
    private enum Cover
    {
        Same,
        Unknown,
        Other,
    }

    // The faces of one surface: those the unification took and those it made, what they cover, the one less the other, and all told
    private sealed class OnOneSurface(Surface surface, Placement location, Point3D at, Direction3D along, double first, double second, double stretch)
    {
        private Point3D[]? _samples;

        internal List<Shape> Gone { get; } = [];
        internal List<Shape> Made { get; } = [];
        internal double Difference { get; set; }
        internal double Reach { get; set; }

        // Whether an edge of a face here has no curve on it to go round by
        internal bool IsUntold { get; set; }

        internal Cover Covered(double tolerance)
        {
            if (IsUntold)
            {
                return Cover.Unknown;
            }
            double all = Reach * stretch;
            return Math.Abs(Difference) * stretch <= Rounding * all + 4.0 * tolerance * Math.Sqrt(all) ? Cover.Same
                : surface is ElementarySurface ? Cover.Other : Cover.Unknown;
        }

        // Whether a surface is this one, near enough for faces of the two to be merged
        internal bool Is(Surface other, in Placement otherLocation, in Point3D otherAt, in Direction3D otherAlong, double otherFirst, double otherSecond, double tolerance)
        {
            if (ReferenceEquals(surface, other) && location.Equals(otherLocation))
            {
                return true;
            }
            if (surface.GetType() != other.GetType())
            {
                return false;
            }
            if (surface is not ElementarySurface)
            {
                // A copy, as a face merged on such a surface is given: the same points at the same parameters
                _samples ??= [.. Samples(surface).Select(p => surface.EvalD0(p.X, p.Y).Transformed(location.Transform))];
                int k = 0;
                foreach (Point2D p in Samples(surface))
                {
                    if (_samples[k++].DistanceTo(other.EvalD0(p.X, p.Y).Transformed(otherLocation.Transform)) > 0.1 * tolerance)
                    {
                        return false;
                    }
                }
                return true;
            }
            Vector3D between = otherAt - at, axis = new(along);
            double slack = 10.0 * tolerance + 1e-8 * (between.Magnitude + first);
            if (Math.Abs(first - otherFirst) > slack || Math.Abs(second - otherSecond) > (surface is ConicalSurface ? 1e-6 : slack))
            {
                return false;
            }
            if (surface is SphericalSurface)
            {
                return between.Magnitude <= slack;
            }
            var otherAxis = new Vector3D(otherAlong);
            double apart = surface switch
            {
                PlaneSurface => Math.Abs(between.Dot(axis)),
                CylindricalSurface => between.Cross(axis).Magnitude,
                _ => between.Magnitude,
            };
            return apart <= slack && axis.Cross(otherAxis).Magnitude <= 1e-6 && (surface is not ConicalSurface || axis.Dot(otherAxis) > 0.0);
        }

        // A plane's area is counted from this one's own side
        internal double Side(in Direction3D otherAlong) => surface is PlaneSurface && new Vector3D(along).Dot(new Vector3D(otherAlong)) < 0.0 ? -1.0 : 1.0;
    }

    /// <summary>
    /// Whether the faces a unification took and those it made cover the same area of each surface (decision 86904), within
    /// <paramref name="tolerance"/> along their bounds and 1e-8 of it: a cheap question, with no integral over a face. The area is
    /// taken round the faces' loops by Green's theorem, in closed form across the surface, so a face turned inside out counts
    /// as less than nothing, and one bounded by its holes alone as what they leave out. Surface by surface: summed over them all,
    /// a hole's two rims lost from a plate's opposite sides cancelled. <paramref name="suspects"/> are the surfaces that don't
    /// agree, or that it can't tell of.
    /// </summary>
    private static Cover SameAreas(List<Shape> gone, List<Shape> made, double tolerance, out List<OnOneSurface> surfaces, out List<OnOneSurface> suspects)
    {
        List<OnOneSurface> all = surfaces = [];
        suspects = [];
        gone.ForEach(f => Add(all, ShapeCasts.Face(f), true, tolerance));
        made.ForEach(f => Add(all, ShapeCasts.Face(f), false, tolerance));
        Cover worst = Cover.Same;
        foreach (OnOneSurface one in surfaces)
        {
            Cover covered = one.Covered(tolerance);
            if (covered != Cover.Same)
            {
                suspects.Add(one);
                worst = covered > worst ? covered : worst;
            }
        }
        return worst;
    }

    private static void Add(List<OnOneSurface> surfaces, Face face, bool isGone, double tolerance)
    {
        if (face.Orientation is not (Orientation.Forward or Orientation.Reversed))
        {
            return;
        }
        Surface? surface = Tool.Surface(face, out Placement location);
        while (surface is TrimmedSurface trimmed)
        {
            surface = trimmed.BasisSurface;
        }
        if (surface is null)
        {
            return; // no surface, no merging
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
        bool isUntold = false;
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
                isUntold = true;
                break;
            }
            area += (edge.Orientation == Orientation.Reversed ? 1.0 : -1.0) * Along(curve, first, last, upTo, isTurn);
        }

        Point3D at = Point3D.Origin;
        Direction3D along = Direction3D.UnitZ;
        double size = 0.0, second = 0.0;
        if (surface is ElementarySurface elementary)
        {
            area *= scale * scale;
            CoordinateSystem frame = elementary.CoordinateSystem;
            at = (elementary is ConicalSurface pointed ? pointed.Apex : frame.Origin).Transformed(location.Transform);
            Vector3D x = new Vector3D(frame.XDirection).Transformed(location.Transform), y = new Vector3D(frame.YDirection).Transformed(location.Transform);
            Vector3D axis = elementary is PlaneSurface ? x.Cross(y) : new Vector3D(frame.ZDirection).Transformed(location.Transform);
            (size, second) = elementary switch
            {
                CylindricalSurface c => (c.Radius * scale, 0.0),
                ConicalSurface c => (0.0, c.SemiAngle.Radians),
                SphericalSurface c => (c.Radius * scale, 0.0),
                ToroidalSurface c => (c.MajorRadius * scale, c.MinorRadius * scale),
                _ => (0.0, 0.0),
            };
            if (second < 0.0)
            {
                (axis, second) = (-axis, -second);
            }
            along = new Direction3D(axis.X, axis.Y, axis.Z);
            // A round surface's area is counted seen from outside
            if (elementary is not PlaneSurface && !frame.IsRightHanded ^ location.Transform.IsNegative)
            {
                area = -area;
            }
        }
        OnOneSurface? one = surfaces.Find(s => s.Is(surface, location, at, along, size, second, tolerance));
        if (one is null)
        {
            surfaces.Add(one = new OnOneSurface(surface, location, at, along, size, second, surface is ElementarySurface ? 1.0 : Stretch(surface) * scale * scale));
        }
        one.Difference += (isGone ? 1.0 : -1.0) * turned * one.Side(along) * area;
        one.Reach += Math.Abs(area);
        (isGone ? one.Gone : one.Made).Add(face);
        one.IsUntold |= isUntold;
    }

    // The largest of the surface's stretches from its parameters at a few points
    private static double Stretch(Surface surface)
    {
        double largest = 0.0;
        foreach (Point2D p in Samples(surface))
        {
            surface.D1(p.X, p.Y, out _, out Vector3D du, out Vector3D dv);
            largest = Math.Max(largest, du.Cross(dv).Magnitude);
        }
        return largest;
    }

    // A few parameters of a surface, none on another's line
    private static IEnumerable<Point2D> Samples(Surface surface)
    {
        surface.ParameterBounds(out double u0, out double u1, out double v0, out double v1);
        static double At(double first, double last, double part) =>
            double.IsInfinity(first) || double.IsInfinity(last) || Math.Abs(first) > 1e50 || Math.Abs(last) > 1e50
                ? (Math.Abs(first) < 1e50 ? first : 0.0) + part
                : first + part * (last - first);
        foreach ((double u, double v) in ((double, double)[])[(0.21, 0.51), (0.37, 0.13), (0.53, 0.79), (0.71, 0.34), (0.89, 0.66)])
        {
            yield return new Point2D(At(u0, u1, u), At(v0, v1, v));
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
