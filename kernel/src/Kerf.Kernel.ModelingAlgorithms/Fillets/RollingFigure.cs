// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

/// <summary>
/// How far a finished round is from the surface its ball sweeps (lane VRF): the balls solved again on the faces beside the
/// chain (<see cref="RollingChain"/>), apart from the round's construction, and at each point of the round's faces the
/// distance to the boundary of the balls' union: the least over the stations of |x − c(w)| − r(w), which is nothing on it.
/// </summary>
/// <remarks>
/// <para>Measured, not proved. Each face is read on every knot span of its surface both ways, at three points for each
/// coefficient of the span (its degree and one more) and never fewer than seven across and nine along: a fitted surface is off
/// its aim by about as many waves a span as it has coefficients, of which eight points a span read too few on the fits of degree
/// 11 and 13 the varying rounds are given, and stated up to a half less than was there (review 2). Every local peak of what is
/// read is then followed up to where it is highest, but those under a hundredth of the largest. Each edge of each face is read
/// too, along its curve on the surface and as closely as the grid's lines lie, and its peaks followed along it: a round cut off
/// across its end is furthest from its balls at the cut. A face is held against the balls of the chain's edges it was made on and
/// of those next to them (decision 81108).</para>
/// <para>The balls a point is held against are solved once and kept: the next point starts from the last one's, which on one
/// section of the round is the same ball.</para>
/// </remarks>
internal sealed class RollingFigure
{
    private const int Along = 8, Across = 6, EachCoefficient = 3;
    private const double Share = 0.01; // of the largest: a peak under it is not refined

    private readonly RollingChain _chain;
    private readonly Func<double, (double Radius, double Slope)> _law;
    private readonly List<Node> _table = [];

    // A part of one edge along which the law is smooth: the balls' path has no corner inside it
    private sealed record Part(RollingChain.Link Link, double First, double Last);

    // A ball kept: its station, its radius and the radius's slope there, on its part's side of the part's ends
    private readonly record struct Node(double Station, Part Part, RollingChain.Ball Ball, double Radius, double Slope);

    // The edges of the chain whose balls the face being measured is held against; all of them where null
    private bool[]? _held;
    private readonly bool[] _heldAt; // the same for each ball of the table
    private readonly Dictionary<RollingChain.Link, int> _place = new(ReferenceEqualityComparer.Instance);

    private bool Held(int i) => _heldAt[i];

    // Where the last point's nearest ball was found: between the table's places Index and Index + 1
    private (bool Known, int Index, Node At) _last;

    // The table in runs of eight places and the one after: a ball about their centres wide enough for the path between them, and a
    // radius none of theirs is above, so that a run far from a point is left out at once
    private readonly List<(int First, int Last, Point3D Centre, double Reach, double Radius)> _runs = [];

    /// <param name="chain">The chain.</param>
    /// <param name="law">The radius at each station, and its slope.</param>
    /// <param name="cuts">The stations where the law isn't smooth.</param>
    /// <param name="positions">How many balls to keep along the chain, at the least four for each part between cuts.</param>
    public RollingFigure(RollingChain chain, Func<double, (double Radius, double Slope)> law, IEnumerable<double> cuts, int positions)
    {
        _chain = chain;
        _law = law;
        for (int i = 0; i < chain.Links.Count; i++)
        {
            _place[chain.Links[i]] = i;
        }
        double hair = 1e-9 * chain.Length;
        double[] at = [.. cuts.Order()];
        foreach (RollingChain.Link link in chain.Links)
        {
            double from = link.First;
            RollingChain.Ball? near = null;
            foreach (double to in at.Where(c => c > link.First + hair && c < link.Last - hair).Append(link.Last))
            {
                var part = new Part(link, from, to);
                int count = Math.Max((int)Math.Ceiling(positions * (to - from) / chain.Length), 4);
                for (int i = 0; i <= count; i++)
                {
                    double station = i == count ? to : from + (to - from) * i / count;
                    if (Ball(part, station, near, out double radius, out double slope) is { } ball)
                    {
                        _table.Add(new Node(station, part, ball, radius, slope));
                        near = ball;
                    }
                }
                from = to;
            }
        }
        _heldAt = new bool[_table.Count];
        for (int first = 0; first < _table.Count; first += 8)
        {
            int last = Math.Min(first + 8, _table.Count - 1);
            double x = 0, y = 0, z = 0, apart = 0, steepest = 0, radius = 0;
            for (int i = first; i <= last; i++)
            {
                Point3D c = _table[i].Ball.Center;
                (x, y, z) = (x + c.X, y + c.Y, z + c.Z);
                apart = i > first ? Math.Max(apart, Math.Max(_table[i].Station - _table[i - 1].Station, c.DistanceTo(_table[i - 1].Ball.Center))) : apart;
                steepest = Math.Max(steepest, Math.Abs(_table[i].Slope));
                radius = Math.Max(radius, _table[i].Radius);
            }
            int count = last - first + 1;
            var centre = new Point3D(x / count, y / count, z / count);
            double reach = 0;
            for (int i = first; i <= last; i++)
            {
                reach = Math.Max(reach, centre.DistanceTo(_table[i].Ball.Center));
            }
            _runs.Add((first, last, centre, reach + 0.5 * apart, radius + steepest * apart));
        }
    }

    /// <summary>Whether the balls could be solved all along.</summary>
    public bool IsReady => _table.Count > 0;

    // The ball at a station of a part, the law read on the part's side of its ends
    private RollingChain.Ball? Ball(Part part, double station, RollingChain.Ball? near, out double r, out double slope)
    {
        double hair = 1e-9 * (part.Last - part.First);
        double inside = Math.Abs(station - part.First) <= hair ? part.First + hair : Math.Abs(station - part.Last) <= hair ? part.Last - hair : station;
        r = _law(station).Radius;
        slope = _law(inside).Slope;
        if (r <= 1e-12 * _chain.Length)
        {
            // Run down to nothing: a point of the edge
            RollingChain.Frame(part.Link, station, out Point3D point, out Vector3D way, out _);
            return new RollingChain.Ball(point, point, point, default, default, default, default, way, way);
        }
        return RollingChain.Solve(part.Link, station, r, slope, near is { } b && b.Normal1 != default ? near : null);
    }

    /// <summary>The largest distance found of the faces from the balls' union, infinite where a ball couldn't be solved at a point of
    /// them; and the largest coordinate read, which its rounding goes with.</summary>
    /// <param name="faces">The round's faces, each with the chain's edges it was made on (by their places in the chain): it is
    /// held against the balls of those edges and of the ones next to them, and past an open chain's end only where it is of the
    /// chain's first or last edge. None: against all of them.</param>
    public (double Largest, double Scale, Point3D At) Measure(IEnumerable<(Face Face, IReadOnlyCollection<int> Edges)> faces)
    {
        double largest = 0, scale = 0;
        Point3D worst = Point3D.Origin;
        int links = _chain.Links.Count;
        foreach ((Face face, IReadOnlyCollection<int> madeOn) in faces)
        {
            Cancellation.ThrowIfRequested();
            // The balls a face answers to. Those past an open chain's end are no part of the round but where its end's own face
            // is carried on; and the far end's balls, real or carried on, say nothing of a face where the two ends of a chain
            // meet at a sharp corner: each end's round is cut off by the other's there, well inside the other's balls (review 2:
            // such a chain was refused as a whole radius off its round)
            _held = null;
            if (madeOn.Count > 0)
            {
                _held = new bool[links];
                foreach (int edge in madeOn)
                {
                    for (int k = -1; k <= 1; k++)
                    {
                        int at = edge + k;
                        if (_chain.IsClosed)
                        {
                            at = ((at % links) + links) % links;
                        }
                        if (at >= 0 && at < links)
                        {
                            _held[at] = true;
                        }
                    }
                }
            }
            for (int i = 0; i < _heldAt.Length; i++)
            {
                _heldAt[i] = _held is null || _held[_place[_table[i].Part.Link]];
            }
            var surface = new FaceSurfaceAdaptor(face);
            BrepTools.UVBounds(face, out double u1, out double u2, out double v1, out double v2);
            double[] us = Knots(surface, true, u1, u2, Across), vs = Knots(surface, false, v1, v2, Along);
            var off = new double[us.Length, vs.Length];
            // A face that is the whole of its bounds, as a round's is that nothing cuts into: every point between them is on it
            bool whole = Whole(face, u1, u2, v1, v2);
            _last = default;
            for (int j = 0; j < vs.Length; j++)
            {
                Cancellation.ThrowIfRequested();
                // A row and then the next back again, so that each point is beside the last
                for (int k = 0; k < us.Length; k++)
                {
                    int i = (j & 1) == 0 ? k : us.Length - 1 - k;
                    Point3D p = surface.Value(us[i], vs[j]);
                    scale = Math.Max(scale, Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z))));
                    off[i, j] = Off(p);
                }
            }
            // Only the face counts: its surface goes on past its boundary, and leaves the balls there past a crease. A point is a peak
            // where none of its neighbours on the face is further off; whether one is on the face is asked only where that decides it
            var within = new bool?[us.Length, vs.Length];
            // Asked of one classifier made for the face, which samples its wires once (the Booleans'): asked of a new one at each
            // point, whether a point is on the face was half of the measure's cost on a chain of eight edges
            Kerf.Engine.Classification.FaceClassifier2D? inside = whole ? null : new(face, 1e-9);
            bool On(int i, int j) => within[i, j] ??= Within(inside, new Point2D(us[i], vs[j]));
            bool Peak(int i, int j)
            {
                Span<(double Off, int I, int J)> higher = stackalloc (double, int, int)[8];
                int count = 0;
                for (int a = Math.Max(i - 1, 0); a <= Math.Min(i + 1, us.Length - 1); a++)
                {
                    for (int b = Math.Max(j - 1, 0); b <= Math.Min(j + 1, vs.Length - 1); b++)
                    {
                        if (off[a, b] > off[i, j])
                        {
                            higher[count++] = (off[a, b], a, b);
                        }
                    }
                }
                higher = higher[..count];
                higher.Sort(static (x, y) => y.Off.CompareTo(x.Off));
                foreach ((_, int a, int b) in higher)
                {
                    if (On(a, b))
                    {
                        return false;
                    }
                }
                return On(i, j);
            }
            // What rounding alone puts there has no peak to refine
            double rounding = 1e-13 * Math.Max(scale, _chain.Length), most = 0;
            var peaks = new List<(double Off, double U, double V)>();
            foreach ((int i, int j) in Enumerable.Range(0, us.Length).SelectMany(i => Enumerable.Range(0, vs.Length).Select(j => (i, j))).OrderByDescending(at => off[at.i, at.j]))
            {
                double here = off[i, j];
                if (here < Share * most)
                {
                    break;
                }
                if (here <= rounding)
                {
                    peaks.Add((here, us[i], vs[j]));
                    break;
                }
                if (Peak(i, j))
                {
                    most = Math.Max(most, here);
                    peaks.Add(Refined(surface, us, vs, off, i, j, On, inside));
                }
            }
            // The face's boundary, which the grid's points aren't on: where the round is cut off across its end it is furthest
            // from its balls at the cut itself, and review 2's closer look found there more than was stated. Each edge of the
            // face is read along its curve on the surface, as closely as the grid's points lie, and its peaks followed along it
            var rims = new List<(Curve2D Curve, double First, double Step, double[] Off)>();
            for (var edges = new Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
            {
                Cancellation.ThrowIfRequested();
                Edge edge = ShapeCasts.Edge(edges.Current());
                if (Tool.Degenerated(edge) || Tool.CurveOnSurface(edge, face, out double first, out double last) is not { } curve || !(last > first))
                {
                    continue;
                }
                double cells = 0;
                Point2D before = curve.Value(first);
                for (int k = 1; k <= 16; k++)
                {
                    Point2D next = curve.Value(first + (last - first) * k / 16);
                    cells += Crossed(us, before.X, next.X) + Crossed(vs, before.Y, next.Y);
                    before = next;
                }
                int count = (int)Math.Clamp(Math.Ceiling(cells), 8, 4096);
                double[] along = new double[count + 1];
                _last = default;
                for (int k = 0; k <= count; k++)
                {
                    Point2D uv = curve.Value(k == count ? last : first + (last - first) * k / count);
                    Point3D p = surface.Value(uv.X, uv.Y);
                    scale = Math.Max(scale, Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z))));
                    along[k] = Off(p);
                }
                rims.Add((curve, first, (last - first) / count, along));
            }
            foreach ((int rim, int k) in Enumerable.Range(0, rims.Count).SelectMany(rim => Enumerable.Range(0, rims[rim].Off.Length).Select(k => (rim, k)))
                .OrderByDescending(at => rims[at.rim].Off[at.k]))
            {
                (Curve2D curve, double first, double step, double[] along) = rims[rim];
                double here = along[k];
                if (here < Share * most || here <= rounding)
                {
                    break;
                }
                if ((k == 0 || along[k - 1] <= here) && (k + 1 == along.Length || along[k + 1] <= here))
                {
                    most = Math.Max(most, here);
                    _last = default;
                    (double d, double t) = Refined(t => curve.Value(t) is var q ? Off(surface.Value(q.X, q.Y)) : 0, first + k * step, here, step,
                        k > 0 ? along[k - 1] : double.NaN, k + 1 < along.Length ? along[k + 1] : double.NaN, first, first + (along.Length - 1) * step);
                    Point2D uv = curve.Value(t);
                    peaks.Add((d, uv.X, uv.Y));
                }
            }
            foreach ((double d, double u, double v) in peaks)
            {
                if (d > largest)
                {
                    largest = d;
                    worst = surface.Value(u, v);
                }
            }
        }
        return (largest, scale, worst);
    }

    // Whether a face is the whole of its bounds on its surface: each of its edges a straight line there along one of the four
    // sides, to a billionth of the bounds' size
    private static bool Whole(Face face, double u1, double u2, double v1, double v2)
    {
        double hairU = 1e-9 * (u2 - u1), hairV = 1e-9 * (v2 - v1);
        int count = 0;
        for (var edges = new Explorer(face, ShapeKind.Edge); edges.More(); edges.Next())
        {
            Edge edge = ShapeCasts.Edge(edges.Current());
            if (Tool.CurveOnSurface(edge, face, out double first, out double last) is not { } curve
                || (curve is TrimmedCurve2D trimmed ? trimmed.BasisCurve : curve) is not LineCurve2D)
            {
                return false;
            }
            Point2D a = curve.Value(first), b = curve.Value(last);
            bool along = (Math.Abs(a.X - u1) <= hairU && Math.Abs(b.X - u1) <= hairU) || (Math.Abs(a.X - u2) <= hairU && Math.Abs(b.X - u2) <= hairU)
                || (Math.Abs(a.Y - v1) <= hairV && Math.Abs(b.Y - v1) <= hairV) || (Math.Abs(a.Y - v2) <= hairV && Math.Abs(b.Y - v2) <= hairV);
            if (!along)
            {
                return false;
            }
            count++;
        }
        return count >= 3;
    }

    // How many of the grid's lines lie between two values
    private static int Crossed(double[] at, double a, double b)
    {
        static int Below(double[] at, double x)
        {
            int i = Array.BinarySearch(at, x);
            return i >= 0 ? i : ~i;
        }
        return Math.Abs(Below(at, a) - Below(at, b));
    }

    // Where the parabola through three even points is highest, in steps from the middle one; none where that isn't the highest
    private static double Vertex(double before, double at, double after) =>
        before <= at && after <= at && before + after < 2 * at ? 0.5 * (before - after) / (before - 2 * at + after) : double.NaN;

    // A peak along a curve followed up, as one of the grid's is both ways: the vertex of the parabola through the points beside
    // it, again on points a quarter as far apart, and then steps halved about it to a 128th of the way between two points
    private static (double Off, double T) Refined(Func<double, double> off, double t, double here, double step, double before, double after, double from, double to)
    {
        bool Take(double next)
        {
            next = Math.Clamp(next, from, to);
            if (next == t)
            {
                return false;
            }
            double d = off(next);
            if (d > here)
            {
                (here, t) = (d, next);
                return true;
            }
            return false;
        }
        bool smooth = false;
        double h = step / 2;
        if (!double.IsNaN(before) && !double.IsNaN(after) && Vertex(before, here, after) is var a && !double.IsNaN(a))
        {
            Take(t + a * step);
            double quarter = step / 4, centre = t;
            if (centre - quarter >= from && centre + quarter <= to)
            {
                double west = off(centre - quarter), east = off(centre + quarter);
                a = Vertex(west, here, east);
                if (!double.IsNaN(a))
                {
                    smooth = true;
                    Take(centre + a * quarter);
                    h = quarter / 8;
                }
                else
                {
                    _ = (west > here && Take(centre - quarter)) | (east > here && Take(centre + quarter));
                    h = quarter;
                }
            }
        }
        int halvings = smooth ? 1 : 6;
        for (int k = 0, halved = 0; k < 24 && halved < halvings; k++)
        {
            if (!(Take(t - h) | Take(t + h)))
            {
                h /= 2;
                halved++;
            }
            else if (smooth)
            {
                (smooth, halvings) = (false, 3);
            }
        }
        return (here, t);
    }

    private static bool Within(Kerf.Engine.Classification.FaceClassifier2D? inside, in Point2D uv)
    {
        if (inside is null)
        {
            return true; // the face is the whole of its bounds
        }
        return inside.Perform(uv) is Containment.In or Containment.On;
    }

    // A peak followed up. Where the points beside it are on the face and lower, the vertex of the parabola through them each
    // way, and again on points a quarter as far apart about the better of the two: a smooth peak is then within a millionth of
    // its rise. Then, as before, steps halved about it, on the face, to a 128th of the way between two points, which finds what a
    // parabola doesn't: a peak at a crease or at the face's boundary
    private (double Off, double U, double V) Refined(FaceSurfaceAdaptor surface, double[] us, double[] vs, double[,] off, int i, int j, Func<int, int, bool> on, Kerf.Engine.Classification.FaceClassifier2D? classifier)
    {
        double u = us[i], v = vs[j], here = off[i, j];
        double du = Step(us, i), dv = Step(vs, j);
        _last = default;
        bool Take(double nu, double nv)
        {
            nu = Math.Clamp(nu, us[0], us[^1]);
            nv = Math.Clamp(nv, vs[0], vs[^1]);
            if (nu == u && nv == v)
            {
                return false;
            }
            double d = Off(surface.Value(nu, nv));
            if (d > here && Within(classifier, new Point2D(nu, nv)))
            {
                (here, u, v) = (d, nu, nv);
                return true;
            }
            return false;
        }
        // From the grid's own points beside it
        bool inside = i > 0 && i + 1 < us.Length && j > 0 && j + 1 < vs.Length;
        bool smooth = false;
        if (inside && on(i - 1, j) && on(i + 1, j) && on(i, j - 1) && on(i, j + 1)
            && us[i + 1] - us[i] is var right && us[i] - us[i - 1] is var left && Math.Abs(right - left) <= 1e-9 * (right + left)
            && vs[j + 1] - vs[j] is var up && vs[j] - vs[j - 1] is var down && Math.Abs(up - down) <= 1e-9 * (up + down))
        {
            double a = Vertex(off[i - 1, j], here, off[i + 1, j]), b = Vertex(off[i, j - 1], here, off[i, j + 1]);
            if (!double.IsNaN(a) && !double.IsNaN(b))
            {
                Take(u + a * right, v + b * up);
                // And on a cross a quarter the size about where that came to
                double hu = right / 4, hv = up / 4, cu = u, cv = v, centre = here;
                double west = Off(surface.Value(cu - hu, cv)), east = Off(surface.Value(cu + hu, cv));
                double south = Off(surface.Value(cu, cv - hv)), north = Off(surface.Value(cu, cv + hv));
                a = Vertex(west, centre, east);
                b = Vertex(south, centre, north);
                if (!double.IsNaN(a) && !double.IsNaN(b))
                {
                    smooth = true;
                    Take(cu + a * hu, cv + b * hv);
                    (du, dv) = (hu / 8, hv / 8);
                }
                else
                {
                    // Higher beside it: not the peak yet
                    _ = (west > here && Take(cu - hu, cv)) | (east > here && Take(cu + hu, cv)) | (south > here && Take(cu, cv - hv)) | (north > here && Take(cu, cv + hv));
                    (du, dv) = (hu, hv);
                }
            }
        }
        // Nothing higher a 32nd of the way to the next point from a smooth peak, and it is the peak; else on as from any other
        int halvings = smooth ? 1 : 6;
        for (int k = 0, halved = 0; k < 24 && halved < halvings; k++)
        {
            bool moved = false;
            foreach ((double a, double b) in (ReadOnlySpan<(double, double)>)[(-1, 0), (1, 0), (0, -1), (0, 1)])
            {
                moved |= Take(u + a * du, v + b * dv);
            }
            if (!moved)
            {
                (du, dv) = (du / 2, dv / 2);
                halved++;
            }
            else if (smooth)
            {
                (smooth, halvings) = (false, 3);
            }
        }
        return (here, u, v);

        static double Step(double[] at, int i) => Math.Max(i > 0 ? at[i] - at[i - 1] : 0, i + 1 < at.Length ? at[i + 1] - at[i] : 0) / 2;
    }

    // The surface's knots over the face, and points between them: three for each coefficient of a span, and no fewer than asked
    private static double[] Knots(FaceSurfaceAdaptor surface, bool alongU, double from, double to, int between)
    {
        int count = alongU ? surface.NbUIntervals(Continuity.CN) : surface.NbVIntervals(Continuity.CN);
        var spans = new List<double> { from };
        if (count > 1)
        {
            NCollection_Array1<double> knots = new(1, count + 1);
            if (alongU)
            {
                surface.UIntervals(knots, Continuity.CN);
            }
            else
            {
                surface.VIntervals(knots, Continuity.CN);
            }
            double hair = 1e-9 * (to - from);
            spans.AddRange(knots.Where(k => k > from + hair && k < to - hair).Order());
        }
        spans.Add(to);
        bool fitted = surface.GetType() is SurfaceKind.BSplineSurface or SurfaceKind.BezierSurface;
        int degree = fitted ? alongU ? surface.UDegree() : surface.VDegree() : 0;
        // An analytic surface has no knots: as many spans as a fitted one of its size would
        int each = fitted ? Math.Max(between, EachCoefficient * (degree + 1)) : 4 * between;
        var all = new List<double>();
        for (int i = 0; i + 1 < spans.Count; i++)
        {
            for (int k = 0; k < each; k++)
            {
                all.Add(spans[i] + (spans[i + 1] - spans[i]) * k / each);
            }
        }
        all.Add(to);
        return [.. all];
    }

    // How far a point is from the boundary of the balls' union: the least of |x - c| - r over the stations. The table's places
    // give where it may be least: between two of one part where g = ((|x - c|^2 - r^2) / 2)' goes from falling to rising, and past
    // an open chain's end where it is still falling there. Beside a corner of the balls' path there are two such places, one on
    // each side, so every one that may be the least is followed: all but those whose two tangents, which a low lies above where
    // the gap curves upwards between them, meet higher than the least found by half as much again as they dip. (Before review 2
    // a low was left out where the table's place went down less to it than a quarter of its rise to the next place, which beside
    // a corner of the path, where a part has no place before its first, left out the very ball the point was on: a law with a
    // peak was refused as off its round.)
    private double Off(in Point3D p)
    {
        int n = _table.Count;
        Span<double> gaps = n <= 512 ? stackalloc double[n] : new double[n];
        Span<double> falls = n <= 512 ? stackalloc double[n] : new double[n];
        Span<double> far = n <= 512 ? stackalloc double[n] : new double[n];
        gaps.Fill(double.NaN);
        double least = double.PositiveInfinity;
        (bool Known, int Index, Node At) found = default;
        // Where the last point's was first: it is most often there, and then the others are soon left out
        int first = -1;
        if (_last.Known && _last.Index + 1 < n && Held(_last.Index))
        {
            Read(p, _last.Index, gaps, falls, far, ref least);
            Read(p, _last.Index + 1, gaps, falls, far, ref least);
            if (Between(_last.Index, falls))
            {
                first = _last.Index;
                Follow(p, first, _last.At, falls, ref least, ref found);
            }
        }
        foreach ((int from, _, _, _, _) in _runs)
        {
            if (Held(from))
            {
                Read(p, from, gaps, falls, far, ref least);
            }
        }
        for (int run = 0; run < _runs.Count; run++)
        {
            (int from, int to, Point3D centre, double reach, double radius) = _runs[run];
            // Past an open chain's ends the balls go on: its first and last runs are always read
            bool open = (run == 0 && _table[0].Part.Link.OpensStart) || (run == _runs.Count - 1 && _table[n - 1].Part.Link.OpensEnd);
            if (!open && p.DistanceTo(centre) - reach - radius > least)
            {
                continue;
            }
            for (int i = from; i <= to; i++)
            {
                if (Held(i))
                {
                    Read(p, i, gaps, falls, far, ref least);
                }
            }
            for (int i = from; i <= to; i++)
            {
                if (!Held(i))
                {
                    continue;
                }
                Node node = _table[i];
                if (i == 0 && node.Part.Link.OpensStart && falls[i] > 0)
                {
                    Follow(p, -1, node, falls, ref least, ref found); // past the chain's start
                }
                if (i == n - 1 && node.Part.Link.OpensEnd && falls[i] < 0)
                {
                    Follow(p, n - 1, node, falls, ref least, ref found); // past its end
                }
                if (i == first || i == to || !Between(i, falls))
                {
                    continue;
                }
                // The tangents of the gap at the two places: where they meet, a low between them is no lower if the gap curves upwards
                double a = Slope(i, falls, far), b = Slope(i + 1, falls, far), width = _table[i + 1].Station - node.Station;
                if (a < 0 && b > 0)
                {
                    double along = (gaps[i + 1] - gaps[i] - b * width) / (a - b);
                    if (along >= 0 && along <= width)
                    {
                        double meet = gaps[i] + a * along;
                        if (meet - 0.5 * (Math.Min(gaps[i], gaps[i + 1]) - meet) > least)
                        {
                            continue;
                        }
                    }
                }
                Follow(p, i, null, falls, ref least, ref found);
            }
        }
        _last = found.Known ? found : _last;
        return Math.Abs(least);
    }

    // The gap at a place of the table, and whether it falls or rises there
    private void Read(in Point3D p, int i, Span<double> gaps, Span<double> falls, Span<double> far, ref double least)
    {
        if (!double.IsNaN(gaps[i]))
        {
            return;
        }
        Node node = _table[i];
        Vector3D to = new(node.Ball.Center, p);
        far[i] = to.Magnitude;
        gaps[i] = far[i] - node.Radius;
        falls[i] = -to.Dot(node.Ball.Speed) - node.Radius * node.Slope;
        least = Math.Min(least, gaps[i]);
    }

    // Whether a low lies between the places i and i + 1: of one part, falling at the first and rising at the second
    private bool Between(int i, ReadOnlySpan<double> falls) => ReferenceEquals(_table[i].Part, _table[i + 1].Part) && falls[i] <= 0 && falls[i + 1] >= 0;

    // The gap's own slope at a place
    private double Slope(int i, ReadOnlySpan<double> falls, ReadOnlySpan<double> far) =>
        far[i] > 0 ? (falls[i] + _table[i].Radius * _table[i].Slope) / far[i] - _table[i].Slope : 0;

    // The gap where it is least between the table's places i and i + 1, or past the chain's start (i = -1) or its end (the last
    // place): where g = ((|x - c|^2 - r^2) / 2)' = 0, by the line through the last two, or a step as if the ball's path were
    // straight, kept between the places and halving that where it is slow. From a ball already known where one is given (the last
    // point's), which costs no solving where it is the point's own too
    private void Follow(in Point3D p, int i, Node? from, ReadOnlySpan<double> falls, ref double least, ref (bool Known, int Index, Node At) found)
    {
        int n = _table.Count;
        bool before = i < 0, after = i == n - 1;
        Node node = _table[before ? 0 : i];
        Part part = node.Part;
        double low = before ? double.NegativeInfinity : node.Station, high = before ? node.Station : after ? double.PositiveInfinity : _table[i + 1].Station;
        double lastW, lastG, w;
        Node at;
        if (from is { } known && ReferenceEquals(known.Part, part) && known.Station >= low && known.Station <= high)
        {
            at = known;
            (lastW, lastG) = before || after ? (double.NaN, double.NaN) : Math.Abs(known.Station - low) > Math.Abs(known.Station - high) ? (low, falls[i]) : (high, falls[i + 1]);
        }
        else if (before || after)
        {
            at = node;
            (lastW, lastG) = (double.NaN, double.NaN);
        }
        else
        {
            // Where the line through the two places' g crosses nothing
            double a = falls[i], b = falls[i + 1];
            w = b - a > 0 ? low + (high - low) * -a / (b - a) : 0.5 * (low + high);
            if (w <= low || w >= high)
            {
                w = 0.5 * (low + high);
            }
            if (Ball(part, w, node.Ball, out double radius, out double slope) is not { } ball)
            {
                return;
            }
            at = new Node(w, part, ball, radius, slope);
            (lastW, lastG) = w - low > high - w ? (low, a) : (high, b);
        }
        w = at.Station;
        double width = double.PositiveInfinity;
        for (int k = 0; k < 80; k++)
        {
            if (k > 0)
            {
                if (Ball(part, w, at.Ball, out double radius, out double slope) is not { } next)
                {
                    break;
                }
                at = new Node(w, part, next, radius, slope);
            }
            RollingChain.Ball ball = at.Ball;
            double r = at.Radius;
            Vector3D to = new(ball.Center, p);
            double gap = to.Magnitude - r;
            if (gap < least)
            {
                least = gap;
                found = (!before && !after, i, at);
            }
            double g = -to.Dot(ball.Speed) - r * at.Slope, h = ball.Speed.MagnitudeSquared - at.Slope * at.Slope;
            if (g > 0)
            {
                high = w;
            }
            else
            {
                low = w;
            }
            double secant = (g - lastG) / (w - lastW);
            double rate = secant > 0 ? secant : h > 1e-12 * ball.Speed.MagnitudeSquared ? h : double.NaN;
            double step = double.IsNaN(rate) ? -Math.Sign(g) * 0.1 * _chain.Length / n : -g / rate;
            // A change of the gap too small to say: about g step / (2 r)
            if (g == 0 || Math.Abs(g * step) <= 1e-12 * r * r || Math.Abs(step) <= 1e-13 * _chain.Length || high - low <= 1e-13 * _chain.Length)
            {
                break;
            }
            (lastW, lastG) = (w, g);
            bool bracketed = double.IsFinite(low) && double.IsFinite(high), slow = bracketed && k % 3 == 2 && high - low > 0.5 * width;
            if (bracketed && k % 3 == 2)
            {
                width = high - low;
            }
            double ahead = w + step;
            w = ahead > low && ahead < high && !slow ? ahead : bracketed ? (low + high) / 2 : w + step / 2;
        }
    }
}
