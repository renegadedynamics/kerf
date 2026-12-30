// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// How near a face is to points, asked of many of them (decision 87501): the distance to a point of the face, found from the
/// nearest of a grid of its points and brought nearer by Newton's steps inside the face. So never less than the distance to the face, which is
/// what a proof that a point is too near needs; the least only where the grid's nearest leads to it.
/// </summary>
internal sealed class OffsetNearest
{
    // Points a side of the grid, spread over the spans between the surface's knots
    private const int Side = 24;

    private readonly FaceSurfaceAdaptor _surface;
    private readonly FClass2d _within;
    private readonly double _u, _spanU, _v, _spanV;
    private readonly List<(double U, double V, Point3D At)> _points = [];

    public OffsetNearest(Face face, double[]? us = null, double[]? vs = null)
    {
        _surface = new FaceSurfaceAdaptor(face, false);
        _within = new FClass2d(face, Math.Max(Tolerances.Linear, Tool.Tolerance(face)));
        BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
        (_u, _spanU, _v, _spanV) = ((u0 + u1) / 2, u1 - u0, (v0 + v1) / 2, v1 - v0);
        us ??= [.. Enumerable.Range(0, Side + 1).Select(i => u0 + (u1 - u0) * i / Side)];
        vs ??= [.. Enumerable.Range(0, Side + 1).Select(i => v0 + (v1 - v0) * i / Side)];
        foreach (double u in us)
        {
            foreach (double v in vs)
            {
                if (In(u, v))
                {
                    _points.Add((u, v, _surface.Value(u, v)));
                }
            }
        }
        foreach (Edge edge in face.AllEdges())
        {
            if (Tool.CurveOnSurface(edge, face, out double first, out double last) is { } curve && double.IsFinite(first) && double.IsFinite(last))
            {
                for (int i = 0; i <= Side; i++)
                {
                    Point2D at = curve.Value(first + (last - first) * i / Side);
                    _points.Add((at.X, at.Y, _surface.Value(at.X, at.Y)));
                }
            }
        }
    }

    // A step from where a surface comes to a point, as at a cone's apex, can go any distance: only one over the face's own box, or
    // as far again for a closed one, is looked at
    private bool In(double u, double v) => Math.Abs(u - _u) <= _spanU && Math.Abs(v - _v) <= _spanV && _within.Perform(new Point2D(u, v)) != Containment.Out;

    /// <summary>The distance from the point to a point of the face, near its nearest; with <paramref name="enough"/>, any
    /// under that will do.</summary>
    public double To(Point3D point, double enough = 0) => To(point, enough, out _);

    /// <summary>As <see cref="To(Point3D, double)"/>, with that point of the face.</summary>
    public double To(Point3D point, double enough, out Point3D foot)
    {
        foot = point;
        double least = double.PositiveInfinity;
        // The grid's nearest few, as the two sides of a bend are as near as each other
        Span<int> starts = stackalloc int[4];
        int found = 0;
        for (; found < starts.Length; found++)
        {
            int best = -1;
            double near = double.PositiveInfinity;
            for (int i = 0; i < _points.Count; i++)
            {
                double away = _points[i].At.DistanceSquaredTo(point);
                if (away < near)
                {
                    bool apart = true;
                    for (int k = 0; k < found; k++)
                    {
                        // Another start only from another place
                        apart &= _points[i].At.DistanceSquaredTo(_points[starts[k]].At) > 0.25 * _points[starts[k]].At.DistanceSquaredTo(point);
                    }
                    if (apart)
                    {
                        (best, near) = (i, away);
                    }
                }
            }
            if (best < 0)
            {
                break;
            }
            starts[found] = best;
            double down = Descend(_points[best].U, _points[best].V, point, out Point3D there);
            if (down < least)
            {
                (least, foot) = (down, there);
            }
            if (least < enough)
            {
                break;
            }
        }
        return least;
    }

    private double Descend(double u, double v, Point3D point, out Point3D foot)
    {
        foot = _surface.Value(u, v);
        double away = foot.DistanceTo(point);
        for (int k = 0; k < 20; k++)
        {
            _surface.D2(u, v, out Point3D at, out Vector3D du, out Vector3D dv, out Vector3D duu, out Vector3D dvv, out Vector3D duv);
            Vector3D gap = new(point, at);
            double fu = gap.Dot(du), fv = gap.Dot(dv);
            double a = du.Dot(du) + gap.Dot(duu), b = du.Dot(dv) + gap.Dot(duv), c = dv.Dot(dv) + gap.Dot(dvv), det = a * c - b * b;
            // Where the full second-order step doesn't go down, the first-order one, which does
            if (!(det > 0) || !(a > 0))
            {
                (a, b, c) = (du.Dot(du), du.Dot(dv), dv.Dot(dv));
                det = a * c - b * b;
            }
            if (!(det > 0))
            {
                break;
            }
            double su = (b * fv - c * fu) / det, sv = (b * fu - a * fv) / det;
            bool nearer = false;
            for (int half = 0; half < 12; half++, su /= 2, sv /= 2)
            {
                double u2 = u + su, v2 = v + sv;
                if (In(u2, v2) && _surface.Value(u2, v2) is var there && there.DistanceTo(point) is var trial && trial < away)
                {
                    foot = there;
                    nearer = away - trial > 1e-13 * away;
                    (u, v, away) = (u2, v2, trial);
                    break;
                }
            }
            if (!nearer)
            {
                break;
            }
        }
        return away;
    }
}
