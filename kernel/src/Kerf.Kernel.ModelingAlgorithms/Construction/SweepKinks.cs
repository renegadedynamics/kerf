// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Surfaces;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Construction;

/// <summary>
/// Kerf (decision 84606): how far a sweep smooths over a corner inside one of its path's edges, a point where the edge's curve
/// is only C0. No corner is trimmed or rounded there: the swept surface is fitted through it. Measured on the faces made:
/// points of them on either side of the corner are held to the section carried along the leg on their side of the bisecting
/// plane, that leg run on straight past its end.
/// </summary>
internal static class SweepKinks
{
    // Turns less than this are no corner: the modelling layer's own least, 1e-5 degrees
    private const double Least = 1e-5 * Math.PI / 180;

    // The points taken: across each face, and along the path either side of the corner, from 1e-4 of the reach to 3 of it
    private const int Across = 24, Along = 16;
    private const double Nearest = 1e-4, Furthest = 3;

    // The distance said is wider than the one found by this much: the distance back, from the legs to the faces, was up to
    // 1.14 times it (two arcs turning by 0.01 to 3 degrees)
    private const double Margin = 1.2;

    /// <summary>The worst corner smoothed over (its place, its turn, how far the sweep strays there), or null for none.</summary>
    public static (Point3D Point, double Turn, double Off)? Worst(MakePipeShell pipe, bool oneSection)
    {
        if (pipe.Location is not { } location)
        {
            return null;
        }

        (Point3D Point, double Turn, double Off)? worst = null;
        double reach = -1;
        List<(Face Face, int Path, bool PathAlongU)>? faces = null;
        Section? section = null;
        for (int k = 1; k <= location.LawCount; k++)
        {
            SurfaceLocationLaw law = location.Law(k);
            if (law.GetCurve() is not { } curve || curve.GetType() is not (CurveKind.BSplineCurve or CurveKind.OtherCurve))
            {
                continue;
            }

            law.GetDomain(out double first, out double last);
            foreach (double at in Breaks(curve, first, last))
            {
                double step = 1e-9 * (last - first);
                Vector3D before = curve.EvalD1(at - step).D1, after = curve.EvalD1(at + step).D1;
                double turn = Math.Atan2(before.Cross(after).Magnitude, before.Dot(after));
                if (!(turn > Least))
                {
                    continue;
                }

                if (reach < 0)
                {
                    reach = SweepMeasures.ReachOf(pipe);
                    faces = pipe.SweptFaces();
                    section = oneSection ? Section.Of(pipe) : null;
                }

                // A plane (the flat top of a sweep in a plane) isn't smoothed, and its edges are its neighbours' too. A face not laid
                // along the path, or none at all, can't be measured, and there the smoothing is reckoned
                double reckoned = 0.5 * turn * turn * reach;
                double? off = null;
                foreach (var face in faces!.Where(f => f.Path == k))
                {
                    if (Tool.Surface(face.Face) is not { } surface || surface is PlaneSurface)
                    {
                        continue;
                    }

                    BrepTools.UVBounds(face.Face, out double u0, out double u1, out double v0, out double v1);
                    // Near a corner smoothed over the faces stray along the path too, by up to 3e-3 of the reach at 5 degrees
                    double found = AlongPath(law, surface, (u0, u1, v0, v1), face.PathAlongU, 0.05 * reach)
                        ? Off(law, curve, at, step, reach, surface, (u0, u1, v0, v1), face.PathAlongU, section) : reckoned;
                    off = Math.Max(off ?? 0, section is null ? Math.Max(found, reckoned) : found);
                }

                off ??= reckoned;

                if (worst is null || Margin * off.Value > worst.Value.Off)
                {
                    worst = (curve.Value(at), turn, Margin * off.Value);
                }
            }
        }

        return worst;
    }

    private static IEnumerable<double> Breaks(CurveAdaptorBase curve, double first, double last)
    {
        int count = curve.NbIntervals(Continuity.C1);
        if (count < 2)
        {
            return [];
        }

        var bounds = new NCollection_Array1<double>(1, count + 1);
        curve.Intervals(bounds, Continuity.C1);
        double least = 1e-7 * (last - first);
        return [.. Enumerable.Range(2, count - 1).Select(i => bounds[i]).Where(t => t > first + least && t < last - least)];
    }

    // Whether the face's parameter along the path is the law's, away from the corner: the section at the same parameter passes
    // through its points
    private static bool AlongPath(SurfaceLocationLaw law, Surface surface, (double U0, double U1, double V0, double V1) bounds, bool pathAlongU, double near)
    {
        var (u0, u1, v0, v1) = bounds;
        law.GetDomain(out double first, out double last);
        foreach (double k in (double[])[0.13, 0.37, 0.71, 0.93])
        {
            double w = pathAlongU ? u0 + k * (u1 - u0) : v0 + k * (v1 - v0);
            if (w < first || w > last)
            {
                return false;
            }

            Point3D x = pathAlongU ? surface.Value(w, 0.5 * (v0 + v1)) : surface.Value(0.5 * (u0 + u1), w);
            (Point3D at, Vector3D normal) = SweepCrossing.SectionPlane(law, w);
            if (Math.Abs(new Vector3D(at, x).Dot(normal)) > near)
            {
                return false;
            }
        }

        return true;
    }

    private static double Off(SurfaceLocationLaw law, CurveAdaptorBase curve, double at, double step, double reach, Surface surface,
                              (double U0, double U1, double V0, double V1) bounds, bool pathAlongU, Section? only)
    {
        var (u0, u1, v0, v1) = bounds;
        (double lo, double hi) = pathAlongU ? (u0, u1) : (v0, v1);
        (double s0, double s1) = pathAlongU ? (v0, v1) : (u0, u1);
        if (at < lo - step || at > hi + step)
        {
            return 0;
        }

        Point3D On(double across, double along) => pathAlongU ? surface.Value(along, across) : surface.Value(across, along);
        Point3D corner = curve.Value(at);
        var legs = new[] { new Leg(law, curve, at, step, -1), new Leg(law, curve, at, step, 1) };
        Vector3D bisecting = (legs[0].Tangent + legs[1].Tangent).Normalized();
        double worst = 0;
        foreach (Leg leg in legs)
        {
            // Where the sections change along the path, the section as that leg sweeps it is read from the face where the leg has
            // run clear of the corner, and carried back from two such places in a line
            double end = leg.Side < 0 ? lo : hi, rate = leg.Speed;
            double clear = Math.Min(2 * Furthest * reach / rate, 0.75 * Math.Abs(end - at));
            if (!(clear > 0))
            {
                continue;
            }

            double far = at + leg.Side * clear, near = at + leg.Side * 0.75 * clear;
            var section = new Vector3D[Across + 1];
            var change = new Vector3D[Across + 1];
            for (int j = 0; only is null && j <= Across; j++)
            {
                double s = s0 + (s1 - s0) * j / Across;
                section[j] = leg.Local(On(s, far)).Local;
                change[j] = (section[j] - leg.Local(On(s, near)).Local) / (far - near);
            }

            for (int j = 0; j <= Across; j++)
            {
                double s = s0 + (s1 - s0) * j / Across;
                Vector3D tangent = section[Math.Min(j + 1, Across)] - section[Math.Max(j - 1, 0)];
                double length = tangent.Magnitude;
                for (int i = -Along; i <= Along; i++)
                {
                    double distance = i == 0 ? 0 : Nearest * Math.Pow(Furthest / Nearest, (Math.Abs(i) - 1.0) / (Along - 1)) * reach;
                    double w = at + Math.Sign(i) * distance / rate;
                    if (w < lo || w > hi)
                    {
                        continue;
                    }

                    Point3D made = On(s, w);
                    double beyond = new Vector3D(corner, made).Dot(bisecting);
                    if (beyond * leg.Side < 0)
                    {
                        continue; // The other leg's
                    }

                    (Vector3D local, double foot) = leg.Local(made);
                    if (only is not null)
                    {
                        // The tip of a pointed section drawn in stays near the section's sides: the face's own edges, swept by
                        // the ends of the section's, are held to those ends
                        worst = Math.Max(worst, j is 0 or Across ? only.DistanceToEnds(local.X, local.Y) : only.Distance(local.X, local.Y));
                        continue;
                    }

                    Vector3D stray = local - (section[j] + change[j] * (foot - far));
                    if (length > 1e-12)
                    {
                        stray -= tangent * (stray.Dot(tangent) / (length * length));
                    }

                    worst = Math.Max(worst, stray.Magnitude);
                }
            }
        }

        return worst;
    }

    // The one section swept, drawn in the path's frame: its edges' curves, and points of them
    private sealed class Section
    {
        private const int Looked = 32;
        private readonly List<(EdgeCurveAdaptor Curve, double First, double Last, Point3D[] Points)> _edges = [];

        public static Section? Of(MakePipeShell pipe)
        {
            var section = new Section();
            foreach (Shape local in pipe.LocalSections())
            {
                for (Explorer edges = new(local, ShapeKind.Edge); edges.More(); edges.Next())
                {
                    Edge edge = ShapeCasts.Edge(edges.Current());
                    if (Tool.Degenerated(edge))
                    {
                        continue;
                    }

                    var curve = new EdgeCurveAdaptor(edge);
                    double first = curve.FirstParameter(), last = curve.LastParameter();
                    section._edges.Add((curve, first, last, [.. Enumerable.Range(0, Looked + 1).Select(i => curve.Value(first + (last - first) * i / Looked))]));
                }
            }

            return section._edges.Count > 0 ? section : null;
        }

        /// <summary>How far a point of the plane across the path lies from the nearest end of the section's edges.</summary>
        public double DistanceToEnds(double x, double y) =>
            _edges.SelectMany(e => new[] { e.Points[0], e.Points[^1] }).Min(p => Math.Sqrt((p.X - x) * (p.X - x) + (p.Y - y) * (p.Y - y)));

        /// <summary>How far a point of the plane across the path lies from the section.</summary>
        public double Distance(double x, double y)
        {
            double best = double.PositiveInfinity;
            foreach (var (curve, first, last, points) in _edges)
            {
                int nearest = 0;
                double square = double.PositiveInfinity;
                for (int i = 0; i <= Looked; i++)
                {
                    double dx = points[i].X - x, dy = points[i].Y - y, d = dx * dx + dy * dy;
                    if (d < square)
                    {
                        (nearest, square) = (i, d);
                    }
                }

                // The nearest point of the curve is by it: by steps to the foot of the point, each held to the curve's range
                double t = first + (last - first) * nearest / Looked;
                for (int i = 0; i < 8; i++)
                {
                    var on = curve.EvalD1(t);
                    double back = (x - on.Point.X) * on.D1.X + (y - on.Point.Y) * on.D1.Y;
                    double next = Math.Clamp(t + back / (on.D1.X * on.D1.X + on.D1.Y * on.D1.Y), first, last);
                    if (!double.IsFinite(next) || Math.Abs(next - t) <= 1e-12 * (last - first))
                    {
                        break;
                    }

                    t = next;
                }

                Point3D at = curve.Value(t);
                square = Math.Min(square, (at.X - x) * (at.X - x) + (at.Y - y) * (at.Y - y));
                best = Math.Min(best, square);
            }

            return Math.Sqrt(best);
        }
    }

    // The path on one side of the corner, run on in a straight line past it
    private sealed class Leg
    {
        private readonly SurfaceLocationLaw _law;
        private readonly CurveAdaptorBase _curve;
        private readonly double _at;
        private readonly Point3D _end;
        private readonly double _step;

        public Leg(SurfaceLocationLaw law, CurveAdaptorBase curve, double at, double step, int side)
        {
            (_law, _curve, _at, _step, Side) = (law, curve, at, step, side);
            Vector3D d = curve.EvalD1(at + side * step).D1;
            (_end, Speed, Tangent) = (curve.Value(at), d.Magnitude, d.Normalized());
        }

        public int Side { get; }

        public double Speed { get; }

        public Vector3D Tangent { get; }

        /// <summary>The point across the path, in the frame where the path is square to the way to it, and the parameter there. Close
        /// to the corner the law's frame may lean by part of the turn, so its first direction is set square to the leg.</summary>
        public (Vector3D Local, double Foot) Local(Point3D point)
        {
            double w = _at + new Vector3D(_end, point).Dot(Tangent) / Speed;
            Vector3D along = Tangent;
            for (int i = 0; i < 12 && Side * (w - _at) > 0; i++)
            {
                var on = _curve.EvalD1(w);
                double move = new Vector3D(on.Point, point).Dot(on.D1) / on.D1.Dot(on.D1);
                w += move;
                along = on.D1.Normalized();
                if (Math.Abs(move) * Speed < 1e-12)
                {
                    break;
                }
            }

            // Past the corner the frame stays the one the leg ends with
            Matrix3x3 m = new();
            Vector3D v = new();
            double own = Side * (w - _at) > _step ? w : _at + Side * _step;
            _law.D0(own, ref m, ref v);
            var from = new Vector3D(new Point3D(v.X, v.Y, v.Z), point);
            if (Side * (w - _at) <= 0)
            {
                along = Tangent;
            }

            var across = new Vector3D(m.Column(1));
            across = (across - along * across.Dot(along)).Normalized();
            return (new Vector3D(from.Dot(across), from.Dot(along.Cross(across)), 0), w);
        }
    }
}
