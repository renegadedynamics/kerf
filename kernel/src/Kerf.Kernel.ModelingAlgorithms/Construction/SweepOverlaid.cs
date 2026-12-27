// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Construction.Filling;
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
/// Kerf (decision 84610): whether a sweep's path runs back along an earlier stretch of itself, so that two of its legs lie in
/// one another with their sides together. <see cref="SweepCrossing"/> and <see cref="SweepParts"/> intersect the legs' faces,
/// and faces that lie on each other cross nowhere. So it is looked for along the path: where one leg's point has its foot
/// inside another leg, the two running the same way or against each other, the two sections there are compared as figures.
/// </summary>
internal static class SweepOverlaid
{
    // Legs that turn from each other by more than this cross at an angle, which the other checks see
    private const double Alike = 0.02;

    // How deep in the other's section a point must lie, as a share of the reach; a face's section is drawn in chords that
    // stray by less than a fifth of it
    private const double Deep = 1e-3;
    private const int Chords = 200;

    /// <summary>The error for a built solid two of whose legs lie in one another, or null.</summary>
    public static Diagnostic? Problem(MakePipeShell pipe, bool oneSection, double tolerance, string advice)
    {
        if (pipe.Location is not { LawCount: > 1 } location)
        {
            return null;
        }

        int count = location.LawCount;
        double reach = SweepMeasures.ReachOf(pipe);
        var legs = new Leg[count + 1];
        for (int k = 1; k <= count; k++)
        {
            legs[k] = new Leg(location.Law(k));
        }

        for (int k = 1; k <= count; k++)
        {
            // The bisecting planes of the corners at the leg's ends, or the planes square to it there: what lies past either is
            // not looked at, whichever way the corner was made
            int before = k > 1 ? k - 1 : location.IsClosed() ? count : 0, after = k < count ? k + 1 : location.IsClosed() ? 1 : 0;
            legs[k].Trim(before > 0 ? legs[before] : null, after > 0 ? legs[after] : null, reach);
        }

        double least = Math.Max(tolerance, 1e-6);
        Func<int, double, List<Point3D[]>>? section = null;
        for (int i = 1; i <= count; i++)
        {
            for (int j = i + 1; j <= count; j++)
            {
                if (legs[i].Clear(legs[j], 2 * reach))
                {
                    continue;
                }

                foreach (double w in legs[i].Stations(legs[j], least))
                {
                    (Point3D at, Vector3D along) = legs[i].On(w);
                    if (legs[j].Foot(at) is not { } foot)
                    {
                        continue;
                    }

                    (Point3D other, Vector3D way) = legs[j].On(foot);
                    if (other.DistanceTo(at) > 2 * reach || along.Cross(way).Magnitude > Alike)
                    {
                        continue;
                    }

                    section ??= oneSection ? Drawn(pipe, location) : Read(pipe);
                    if (Inside(section(i, w), section(j, foot), legs[i], legs[j], at, along, Deep * reach) is { } inside)
                    {
                        string where = string.Create(CultureInfo.InvariantCulture, $"({inside.X:G6}, {inside.Y:G6}, {inside.Z:G6})");
                        return Diagnostic.Error(ConstructionDiagnostics.SweepFolds,
                            $"The sweep's surface folds back on itself or crosses itself: its path runs back along an earlier stretch of itself, and the two parts "
                            + $"of the sweep there lie in one another near {where}, so the sweep crosses itself and its volume is wrong. {advice}");
                    }
                }
            }
        }

        return null;
    }

    // A point of either section just inside its boundary that lies inside the other too, on both legs' own sides of their
    // corners; null for none. The sections are taken in the plane square to the first leg
    private static Point3D? Inside(List<Point3D[]> first, List<Point3D[]> second, Leg a, Leg b, Point3D at, Vector3D along, double deep)
    {
        Vector3D x = along.Cross(Math.Abs(along.Z) < 0.9 ? new Vector3D(0, 0, 1) : new Vector3D(1, 0, 0)).Normalized(), y = along.Cross(x);
        var one = Figure(first);
        var two = Figure(second);
        foreach (var (own, other) in new[] { (one, two), (two, one) })
        {
            foreach (var (p, q) in own)
            {
                (double dx, double dy) = (q.X - p.X, q.Y - p.Y);
                double length = Math.Sqrt(dx * dx + dy * dy);
                if (!(length > 1e-12))
                {
                    continue;
                }

                foreach (int side in new[] { 1, -1 })
                {
                    (double X, double Y) point = (0.5 * (p.X + q.X) - side * dy / length * deep, 0.5 * (p.Y + q.Y) + side * dx / length * deep);
                    if (!Holds(own, point, 0) || !Holds(other, point, 0.5 * deep))
                    {
                        continue;
                    }

                    Point3D inside = at + x * point.X + y * point.Y;
                    if (a.Holds(inside) && b.Holds(inside))
                    {
                        return inside;
                    }
                }
            }
        }

        return null;

        List<((double X, double Y) From, (double X, double Y) To)> Figure(List<Point3D[]> section)
        {
            var figure = new List<((double, double), (double, double))>();
            foreach (Point3D[] edge in section)
            {
                for (int c = 1; c < edge.Length; c++)
                {
                    figure.Add((Flat(edge[c - 1]), Flat(edge[c])));
                }
            }

            return figure;

            (double, double) Flat(Point3D point) => (new Vector3D(at, point).Dot(x), new Vector3D(at, point).Dot(y));
        }

        // Whether the point is inside the figure, by the crossings of a ray, and no nearer its boundary than clear
        static bool Holds(List<((double X, double Y) From, (double X, double Y) To)> figure, (double X, double Y) point, double clear)
        {
            bool inside = false;
            foreach (var (p, q) in figure)
            {
                if (p.Y > point.Y != q.Y > point.Y && point.X < (q.X - p.X) * (point.Y - p.Y) / (q.Y - p.Y) + p.X)
                {
                    inside = !inside;
                }

                if (clear > 0)
                {
                    (double dx, double dy, double px, double py) = (q.X - p.X, q.Y - p.Y, point.X - p.X, point.Y - p.Y);
                    double square = dx * dx + dy * dy, k = square > 0 ? Math.Clamp((px * dx + py * dy) / square, 0, 1) : 0;
                    (px, py) = (px - k * dx, py - k * dy);
                    if (px * px + py * py < clear * clear)
                    {
                        return false;
                    }
                }
            }

            return inside;
        }
    }

    // The one section swept, as the law carries it to a parameter of a leg
    private static Func<int, double, List<Point3D[]>> Drawn(MakePipeShell pipe, LocationLaw location)
    {
        var edges = new List<Point3D[]>();
        foreach (Shape local in pipe.LocalSections())
        {
            for (Explorer own = new(local, ShapeKind.Edge); own.More(); own.Next())
            {
                Edge edge = ShapeCasts.Edge(own.Current());
                if (!Tool.Degenerated(edge))
                {
                    var curve = new EdgeCurveAdaptor(edge);
                    double first = curve.FirstParameter(), last = curve.LastParameter();
                    edges.Add([.. Enumerable.Range(0, Chords + 1).Select(c => curve.Value(first + (last - first) * c / Chords))]);
                }
            }
        }

        return (leg, w) =>
        {
            Matrix3x3 turned = new();
            Vector3D moved = new();
            location.Law(leg).D0(w, ref turned, ref moved);
            (Vector3D x, Vector3D y, Vector3D z) = (new(turned.Column(1)), new(turned.Column(2)), new(turned.Column(3)));
            return [.. edges.Select(points => points.Select(p => new Point3D(moved.X, moved.Y, moved.Z) + x * p.X + y * p.Y + z * p.Z).ToArray())];
        };
    }

    // The section at a parameter of a leg where several are swept: read from the faces, whose parameter along the path is the leg's
    private static Func<int, double, List<Point3D[]>> Read(MakePipeShell pipe)
    {
        var faces = pipe.SweptFaces().ToLookup(f => f.Path);
        return (leg, w) =>
        {
            var edges = new List<Point3D[]>();
            foreach (var (face, _, pathAlongU) in faces[leg])
            {
                if (Tool.Surface(face) is { } surface)
                {
                    BrepTools.UVBounds(face, out double u0, out double u1, out double v0, out double v1);
                    (double s0, double s1) = pathAlongU ? (v0, v1) : (u0, u1);
                    edges.Add([.. Enumerable.Range(0, Chords + 1).Select(c => s0 + (s1 - s0) * c / Chords)
                        .Select(s => pathAlongU ? surface.Value(w, s) : surface.Value(s, w))]);
                }
            }

            return edges;
        };
    }

    // A leg of the path: its law's curve
    private sealed class Leg
    {
        private readonly CurveAdaptorBase _curve;
        private readonly double _first, _last;
        private readonly Point3D[] _points;
        private readonly double _sag;
        private (Point3D At, Vector3D Way, double Within)[] _sides = [];

        public Leg(SurfaceLocationLaw law)
        {
            _curve = law.GetCurve()!;
            law.GetDomain(out _first, out _last);
            _points = new Point3D[_curve.GetType() == CurveKind.Line ? 2 : 65];
            for (int i = 0; i <= Looked; i++)
            {
                _points[i] = _curve.Value(At(i));
            }

            // The points stray from the chord between their neighbours by four times as much as the curve from its own chords
            for (int i = 1; i < Looked; i++)
            {
                _sag = Math.Max(_sag, _points[i].DistanceTo(_points[i - 1] + new Vector3D(_points[i - 1], _points[i + 1]) * 0.5));
            }
        }

        private int Looked => _points.Length - 1;

        private double At(int i) => _first + (_last - _first) * i / Looked;

        public (Point3D Point, Vector3D Along) On(double w)
        {
            var on = _curve.EvalD1(w);
            return (on.Point, on.D1.Normalized());
        }

        public void Trim(Leg? before, Leg? after, double reach)
        {
            (Point3D start, Vector3D into) = On(_first);
            (Point3D end, Vector3D outof) = On(_last);
            var sides = new List<(Point3D, Vector3D, double)>();
            if (before is not null)
            {
                Side(start, into, before.On(before._last).Along);
            }

            if (after is not null)
            {
                Side(end, -outof, -after.On(after._first).Along);
            }

            _sides = [.. sides];

            // A curved leg may come round behind the plane at its own end, so it is held to that only near there
            void Side(Point3D at, Vector3D way, Vector3D other)
            {
                Vector3D bisecting = way + other;
                double half = 0.5 * Math.Atan2(way.Cross(other).Magnitude, way.Dot(other));
                sides.Add((at, bisecting, Looked == 1 ? double.PositiveInfinity : reach * (2 + Math.Tan(Math.Min(half, 1.55)))));
            }
        }

        /// <summary>Whether the leg holds the point across its path: between its ends, and on its side of the corners' planes there.</summary>
        public bool Holds(Point3D point) =>
            Foot(point) is not null && _sides.All(s => s.At.DistanceTo(point) > s.Within || new Vector3D(s.At, point).Dot(s.Way) >= -1e-9);

        /// <summary>Whether no point of this leg is within the distance of one of the other.</summary>
        public bool Clear(Leg other, double distance)
        {
            double within = distance + _sag + other._sag;
            for (int i = 1; i <= Looked; i++)
            {
                for (int j = 1; j <= other.Looked; j++)
                {
                    if (SweepCrossing.Apart(_points[i - 1], _points[i], other._points[j - 1], other._points[j]) <= within)
                    {
                        return false;
                    }
                }
            }

            return true;
        }

        /// <summary>The middle of each stretch of this leg between its ends and the feet on it of the other's: two legs that lie
        /// on each other do so over whole stretches.</summary>
        public IEnumerable<double> Stations(Leg other, double least)
        {
            var bounds = new List<double> { _first, _last };
            foreach (Point3D end in new[] { other._points[0], other._points[^1] })
            {
                if (Foot(end) is { } foot)
                {
                    bounds.Add(foot);
                }
            }

            bounds.Sort();
            for (int i = 1; i < bounds.Count; i++)
            {
                double middle = 0.5 * (bounds[i - 1] + bounds[i]);
                if ((bounds[i] - bounds[i - 1]) * _curve.EvalD1(middle).D1.Magnitude > least)
                {
                    yield return middle;
                }
            }
        }

        /// <summary>The parameter of this leg's point nearest the one given; null where that is an end of it.</summary>
        public double? Foot(Point3D point)
        {
            int nearest = Enumerable.Range(0, Looked + 1).MinBy(i => _points[i].DistanceTo(point));
            double w = At(nearest);
            for (int i = 0; i < 20; i++)
            {
                var on = _curve.EvalD1(w);
                double move = new Vector3D(on.Point, point).Dot(on.D1) / on.D1.Dot(on.D1);
                w += move;
                if (w <= _first || w >= _last)
                {
                    // A foot past an end by rounding is none, and one that only overshoots on its way comes back
                    if (i > 0)
                    {
                        return null;
                    }

                    w = Math.Clamp(w, _first, _last);
                }

                if (Math.Abs(move) <= 1e-9 * (_last - _first))
                {
                    break;
                }
            }

            return w > _first && w < _last ? w : null;
        }
    }
}
