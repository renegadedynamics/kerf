// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Numerics;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Construction;

/// <summary>
/// Kerf (decision 7903): a solid's volume integrated exactly, where every face allows it, and a proved upper bound on its
/// area, for the loft's check that it encloses something and isn't inside out (decisions 1927 and 2866). A face allows it if
/// it is
/// <list type="bullet">
/// <item>a plane bounded by lines and B-spline or Bézier curves without weights: its part of the volume, a third of
/// <c>S·N</c> times its area, the area being half the integral of <c>u v′ − v u′</c> round its pcurves, here <c>∮ u dv</c>,
/// which on each span of a pcurve of degree p is a polynomial of degree 2p − 1, integrated exactly by Gauss with p points
/// a span; or</item>
/// <item>a B-spline surface without weights bounded by one wire of iso-lines on the edges of its parameter box (exactly,
/// to the bit) that goes round it once: the face is the whole box, and its part, a third of <c>S·(Su × Sv)</c>, is on each
/// span of the knots a polynomial of degree 3p − 1 in u and 3q − 1 in v, integrated exactly by Gauss with ⌈3p/2⌉ × ⌈3q/2⌉
/// points a span. Its area isn't a polynomial, but <c>∫|Su × Sv| ≤ ∫|Su||Sv| ≤ √(∫|Su|² ∫|Sv|²)</c> (Cauchy–Schwarz), and
/// those two integrals are polynomials of lower degree, which the same rule integrates exactly.</item>
/// </list>
/// Any other face (a cylinder, a circle's pcurve, weights, a trimmed B-spline face, more points than the Gauss tables hold)
/// and the solid isn't measured here: the caller measures it as before.
/// </summary>
/// <remarks>
/// The figure is exact but for rounding. <see cref="TryMeasure"/>'s <c>error</c> allows for that generously, by argument
/// rather than proof: a billionth of the sum, over the terms, of the sizes of what each multiplies (<c>|S||Su||Sv|</c>, the
/// distance of the plane from the origin times <c>|u||v′|</c>), where double precision rounds a term by about 1e-16 of
/// it. A computed derivative's error scales with the poles' coordinates and spans rather than with the derivative, so
/// where sections are closer than about 1e-7 of their distance from the origin a term's relative error can pass 1e-9
/// locally; the allowance, summed over every term, still covers that many times over, and a figure near the line is left
/// to the confirmed measurement (review 1 of the lane found no case deciding wrongly in 125 lofts across the line).
/// </remarks>
internal static class ExactVolume
{
    // The rounding allowed for, per unit of the terms' sizes: far over what double precision makes of them (argued)
    private const double Rounding = 1e-9;

    /// <summary>
    /// The volume of <paramref name="solid"/>, exact but for rounding, a bound on its area, and the bound on the volume's
    /// rounding, if every face allows it; false otherwise, and false for a shape that isn't a solid.
    /// </summary>
    internal static bool TryMeasure(in Shape solid, out double volume, out double areaBound, out double error)
    {
        volume = 0;
        areaBound = 0;
        error = 0;
        if (solid.Type != ShapeType.Solid)
        {
            return false;
        }
        double size = 0, areaSize = 0;
        bool any = false;
        for (var faces = new Explorer(solid, ShapeType.Face); faces.More(); faces.Next())
        {
            var face = (Face)faces.Current();
            if (face.Orientation is not (Orientation.Forward or Orientation.Reversed))
            {
                return false;
            }
            double sign = face.Orientation == Orientation.Reversed ? -1 : 1;
            var forward = (Face)face.Oriented(Orientation.Forward);
            Surface? surface = Tool.Surface(forward, out Placement placement);
            Transform3D t = (Transform3D)placement;
            if (surface is null || t.ScaleFactor != 1.0)
            {
                return false;
            }
            Part part;
            if (surface is PlaneSurface)
            {
                if (Plane(forward, surface, t) is not { } plane)
                {
                    return false;
                }
                part = plane;
            }
            else if (surface is BSplineSurface bspline && !bspline.IsURational && !bspline.IsVRational)
            {
                if (BSpline(forward, bspline, t) is not { } patch)
                {
                    return false;
                }
                part = patch;
            }
            else
            {
                return false;
            }
            volume += sign * part.Volume;
            areaBound += part.AreaBound;
            size += part.Size;
            areaSize += part.AreaSize;
            any = true;
        }
        if (!any)
        {
            return false;
        }
        error = Rounding * size;
        areaBound += Rounding * areaSize;
        return double.IsFinite(volume) && double.IsFinite(areaBound) && double.IsFinite(error);
    }

    // A face's part: its volume, the bound on its area, and the sizes of their terms, which bound their rounding
    private readonly record struct Part(double Volume, double AreaBound, double Size, double AreaSize);

    private static Part? Plane(in Face face, Surface surface, in Transform3D t)
    {
        surface.D1(0, 0, out Point3D origin, out Vector3D su, out Vector3D sv);
        origin = origin.Transformed(t);
        su = su.Transformed(t);
        sv = sv.Transformed(t);
        // The plane's unit normal (its axes are unit and square), and its distance from the origin along it
        (double nx, double ny, double nz) = Cross(su, sv);
        double offset = origin.X * nx + origin.Y * ny + origin.Z * nz;
        double reach = Math.Abs(origin.X) + Math.Abs(origin.Y) + Math.Abs(origin.Z);
        double enclosed = 0, sizes = 0;
        for (var edges = new Explorer(face, ShapeType.Edge); edges.More(); edges.Next())
        {
            var edge = (Edge)edges.Current();
            if (Tool.Degenerated(edge))
            {
                continue;
            }
            if (edge.Orientation is not (Orientation.Forward or Orientation.Reversed))
            {
                return null;
            }
            Curve2D? pcurve = Tool.CurveOnSurface(edge, face, out double first, out double last);
            if (pcurve is null || !(last > first) || Polynomial(pcurve, first, last) is not var (breaks, degree))
            {
                return null;
            }
            double sense = edge.Orientation == Orientation.Reversed ? -1 : 1;
            double part = 0;
            if (!Gauss(breaks, degree, (x, w) =>
                {
                    pcurve.D1(x, out Point2D p, out Vector2D d);
                    part += p.X * d.Y * w;
                    sizes += Math.Abs(p.X * d.Y * w);
                }))
            {
                return null;
            }
            enclosed += sense * part;
        }
        // S·N is the offset all over the plane; |N| is 1
        return new Part(offset * enclosed / 3, Math.Abs(enclosed), reach * sizes / 3, sizes);
    }

    private static Part? BSpline(in Face face, BSplineSurface surface, in Transform3D t)
    {
        surface.ParameterBounds(out double u0, out double u1, out double v0, out double v1);
        int wires = 0;
        for (var w = new Explorer(face, ShapeType.Wire); w.More(); w.Next())
        {
            wires++;
        }
        if (wires != 1)
        {
            return null;
        }
        // Every edge an iso-line on an edge of the box, and the wire round the box once: the face is the box
        double enclosed = 0;
        for (var edges = new Explorer(face, ShapeType.Edge); edges.More(); edges.Next())
        {
            var edge = (Edge)edges.Current();
            if (edge.Orientation is not (Orientation.Forward or Orientation.Reversed))
            {
                return null;
            }
            Curve2D? pcurve = Tool.CurveOnSurface(edge, face, out double first, out double last);
            while (pcurve is TrimmedCurve2D trimmed)
            {
                pcurve = trimmed.BasisCurve;
            }
            if (pcurve is not LineCurve2D line)
            {
                return null;
            }
            Point2D a = line.Value(first), b = line.Value(last);
            Direction2D d = line.Direction;
            bool onBox = (d.X == 0 && a.X == b.X && (a.X == u0 || a.X == u1))
                         || (d.Y == 0 && a.Y == b.Y && (a.Y == v0 || a.Y == v1));
            if (!onBox)
            {
                return null;
            }
            if (edge.Orientation == Orientation.Reversed)
            {
                (a, b) = (b, a);
            }
            enclosed += 0.5 * (a.X + b.X) * (b.Y - a.Y);
        }
        double box = (u1 - u0) * (v1 - v0);
        if (!(Math.Abs(enclosed - box) <= 1e-6 * box))
        {
            return null;
        }

        var uBreaks = new List<double>(surface.InternalUKnots().Length());
        var vBreaks = new List<double>(surface.InternalVKnots().Length());
        foreach (double k in surface.InternalUKnots())
        {
            uBreaks.Add(k);
        }
        foreach (double k in surface.InternalVKnots())
        {
            vBreaks.Add(k);
        }
        if (uBreaks[0] != u0 || uBreaks[^1] != u1 || vBreaks[0] != v0 || vBreaks[^1] != v1)
        {
            return null;
        }
        int gu = (3 * surface.UDegree + 1) / 2, gv = (3 * surface.VDegree + 1) / 2;
        if (gu > NumericTables.GaussPointsMax() || gv > NumericTables.GaussPointsMax())
        {
            return null;
        }
        double volume = 0, e = 0, g = 0, size = 0;
        Transform3D placed = t;
        Gauss(vBreaks, gv, (y, wy) => Gauss(uBreaks, gu, (x, wx) =>
        {
            surface.D1(x, y, out Point3D p, out Vector3D su, out Vector3D sv);
            p = p.Transformed(placed);
            su = su.Transformed(placed);
            sv = sv.Transformed(placed);
            double w = wx * wy;
            (double cx, double cy, double cz) = Cross(su, sv);
            volume += (p.X * cx + p.Y * cy + p.Z * cz) * w / 3;
            double uu = su.X * su.X + su.Y * su.Y + su.Z * su.Z;
            double vv = sv.X * sv.X + sv.Y * sv.Y + sv.Z * sv.Z;
            e += uu * w;
            g += vv * w;
            size += (Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z)) * Math.Sqrt(uu * vv) * w / 3;
        }));
        // √(E G) bounds the area; E and G are sums of positive terms, which round by far less than Rounding of them
        return new Part(volume, Math.Sqrt(e * g), size, Math.Sqrt(e * g));
    }

    // Each span between breaks, its Gauss points and weights, n of them; false, having done nothing, if the tables have
    // fewer than n (the rule wouldn't be exact)
    private static bool Gauss(List<double> breaks, int n, Action<double, double> at)
    {
        if (n < 1 || n > NumericTables.GaussPointsMax())
        {
            return false;
        }
        var points = new math_Vector(1, n);
        var weights = new math_Vector(1, n);
        NumericTables.GaussPoints(n, points);
        NumericTables.GaussWeights(n, weights);
        for (int i = 0; i + 1 < breaks.Count; i++)
        {
            double a = breaks[i], b = breaks[i + 1];
            if (!(b > a))
            {
                continue;
            }
            double middle = 0.5 * (a + b), half = 0.5 * (b - a);
            for (int k = 1; k <= n; k++)
            {
                at(middle + half * points[k], half * weights[k]);
            }
        }
        return true;
    }

    // A pcurve's spans over [first, last], and its degree, if it is a polynomial on each: a line, or a Bézier or B-spline
    // curve without weights
    private static (List<double> Breaks, int Degree)? Polynomial(Curve2D curve, double first, double last)
    {
        while (curve is TrimmedCurve2D trimmed)
        {
            curve = trimmed.BasisCurve;
        }
        switch (curve)
        {
            case LineCurve2D:
                return ([first, last], 1);
            case BezierCurve2D bezier when !bezier.IsRational:
                return ([first, last], bezier.Degree);
            case BSplineCurve2D bspline when !bspline.IsRational:
            {
                var knots = new List<double>();
                foreach (double k in bspline.InternalKnots())
                {
                    knots.Add(k);
                }
                var breaks = new List<double> { first, last };
                if (bspline.IsPeriodic)
                {
                    // The knots of every period the range reaches
                    double period = knots[^1] - knots[0];
                    if (!(period > 0))
                    {
                        return null;
                    }
                    long from = (long)Math.Floor((first - knots[0]) / period) - 1, to = (long)Math.Ceiling((last - knots[0]) / period) + 1;
                    if (to - from > 64)
                    {
                        return null;
                    }
                    for (long shift = from; shift <= to; shift++)
                    {
                        foreach (double k in knots)
                        {
                            double at = k + shift * period;
                            if (at > first && at < last)
                            {
                                breaks.Add(at);
                            }
                        }
                    }
                }
                else
                {
                    breaks.AddRange(knots.Where(k => k > first && k < last));
                }
                breaks.Sort();
                return (breaks, bspline.Degree);
            }
            default:
                return null;
        }
    }

    private static (double X, double Y, double Z) Cross(in Vector3D a, in Vector3D b) =>
        (a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
}
