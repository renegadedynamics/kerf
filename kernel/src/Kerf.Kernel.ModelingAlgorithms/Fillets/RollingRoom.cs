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
/// The room a fillet has along a chain of tangent edges (lane VRF): at each station, the greatest radius whose ball touches
/// both faces inside them. Found from the faces' boundaries inwards: for each point of a boundary edge of a face beside the
/// chain, the ball that touches the face just there and the other face too, and the station it is at. So a feature
/// however narrow is met wherever its edge is, and on planes each point's answer is exact.
/// </summary>
/// <remarks>
/// <para>Left out: a boundary the contact rolls on over (the next face is tangent there), a seam, and, along an open chain, the
/// edges at its two ends: the round is cut off by those, wherever along them its contact comes to, and doesn't fit only where the
/// contacts cut off at the one end pass those cut off at the other (<see cref="Ends"/>).</para>
/// <para>A boundary edge that is rounded too, on this chain or another, leaves its own round's share of the way to it.</para>
/// </remarks>
internal sealed class RollingRoom
{
    /// <summary>Another round on a boundary of the faces beside the chain.</summary>
    /// <param name="Edge">Its edge.</param>
    /// <param name="Radius">Its radius at a parameter of the edge; null where it is this chain's own law, whatever that is.</param>
    public readonly record struct Other(Edge Edge, Func<double, double>? Radius);

    /// <summary>What a boundary leaves at a station.</summary>
    /// <param name="Station">The station of the ball that reaches the boundary there.</param>
    /// <param name="Radius">That ball's radius, or where the boundary is rounded too, what its round leaves of it.</param>
    /// <param name="Of">How many of this chain's radii have to fit in it: 1, or more where the boundary is rounded by the same law.</param>
    /// <param name="At">The point of the boundary.</param>
    public readonly record struct Place(double Station, double Radius, double Of, Point3D At)
    {
        /// <summary>The radius that fits.</summary>
        public double Room => Radius / Of;
    }

    /// <summary>Where a law stands closest to its room, or past it.</summary>
    /// <param name="Station">The station.</param>
    /// <param name="Radius">The law's radius there.</param>
    /// <param name="Room">The room there.</param>
    /// <param name="At">The point of the face's boundary that sets it.</param>
    public readonly record struct Tightest(double Station, double Radius, double Room, Point3D At)
    {
        /// <summary>The share of the law that fits: 1 or more where it all does.</summary>
        public double Share => Radius > 0 ? Room / Radius : double.PositiveInfinity;
    }

    private enum Role
    {
        Wall,
        Start,
        End,
    }

    private sealed class Wall(RollingChain.Link link, bool first, Edge edge, Curve2D curve, double from, double to, Role role, Func<double, double>? other, bool shared)
    {
        public RollingChain.Link Link => link;
        public bool First => first;
        public Role Role => role;
        public double From => from;
        public double To => to;

        // The ball that touches the face at the boundary's parameter
        public Place? At(double t, ref double station)
        {
            Point2D uv = curve.Value(t);
            if (RollingChain.RadiusThrough(link, first, uv, ref station) is not { } radius)
            {
                return null;
            }
            // The next edge of the chain itself, where it goes on from this one: the two share that point, and leave each other alone there
            if (shared && radius <= 1e-9 * link.Length)
            {
                return null;
            }
            double of = 1;
            Point3D at = (first ? link.One : link.Two).Surface.Value(uv.X, uv.Y);
            if (shared || other is not null)
            {
                // The way between the two edges shared by their contacts: each radius's by the angle its own faces turn through
                double mine = Math.Tan(RollingChain.Turn(link, station, out _, out _) / 2), theirs = OtherReach(t);
                if (!(mine > 0))
                {
                    return null;
                }
                if (shared)
                {
                    of += theirs / mine;
                }
                else
                {
                    radius -= other!(t) * theirs / mine;
                }
            }
            return new Place(station, radius, of, at);
        }

        private readonly Point3D[] _along = [.. Enumerable.Range(0, 33).Select(i => link.Curve.Value(
            link.Curve.FirstParameter() + (link.Curve.LastParameter() - link.Curve.FirstParameter()) * (link.Forward ? i : 32 - i) / 32))];

        /// <summary>About the station of the link's point nearest to the boundary's.</summary>
        public double Nearest(double t)
        {
            Point2D uv = curve.Value(t);
            Point3D at = (first ? link.One : link.Two).Surface.Value(uv.X, uv.Y);
            int best = 0;
            double least = double.PositiveInfinity;
            for (int i = 0; i < _along.Length; i++)
            {
                if (_along[i].DistanceTo(at) is var d && d < least)
                {
                    (least, best) = (d, i);
                }
            }
            return link.First + link.Length * best / 32;
        }

        /// <summary>The knots of the boundary's curves, between which it is smooth.</summary>
        public IEnumerable<double> Knots()
        {
            var along = new EdgeCurveAdaptor(edge);
            int count = along.NbIntervals(Continuity.CN);
            if (count < 2)
            {
                return [];
            }
            NCollection_Array1<double> knots = new(1, count + 1);
            along.Intervals(knots, Continuity.CN);
            return knots;
        }

        /// <summary>About how long the boundary is between two of its parameters.</summary>
        public double Width(double a, double b)
        {
            var along = new EdgeCurveAdaptor(edge);
            Point3D last = along.Value(a);
            double sum = 0;
            for (int i = 1; i <= 8; i++)
            {
                Point3D p = along.Value(a + (b - a) * i / 8);
                sum += p.DistanceTo(last);
                last = p;
            }
            return sum;
        }

        public Func<Edge, double, double> Reach { get; init; } = static (_, _) => 0;

        public Edge Edge => edge;

        /// <summary>Whether the boundary is rounded too.</summary>
        public bool Rounded => shared || other is not null;

        /// <summary>The face's inner boundary the edge is of; null on its outer one, or the one the chain is on.</summary>
        public Shape? Inner { get; init; }

        /// <summary>How many edges that boundary has.</summary>
        public int Edges { get; init; }

        /// <summary>Whether what the inner boundary is the foot of stands out of the face there, as a boss or a rib does, where a
        /// dimple or a hole goes into it: the edge isn't shown to be convex.</summary>
        public bool Proud { get; init; }

        private double OtherReach(double t) => Reach(edge, t);
    }

    private readonly record struct Sample(double T, Place? Place);

    private readonly RollingChain _chain;
    private readonly List<Wall> _walls = [];
    private readonly Dictionary<Wall, List<Sample>> _samples = new(ReferenceEqualityComparer.Instance);
    private readonly List<(double First, double Last, double Radius, Point3D At)> _bends = [];
    private readonly double _fine;
    private readonly bool _meetsAnother;

    /// <summary>The room along a chain for radii up to <paramref name="reach"/>.</summary>
    /// <param name="neighbours">The part's faces and edges.</param>
    /// <param name="chain">The chain.</param>
    /// <param name="reach">The greatest radius asked about: a boundary further off is left out.</param>
    /// <param name="fine">The least distance along the chain over which a law changes: the boundaries are read an eighth of it apart.</param>
    /// <param name="others">The other edges being rounded.</param>
    /// <param name="bends">Where a face beside the chain bends, the edge and the radius at which the contact closes there.</param>
    public RollingRoom(FilletLimits.Neighbours neighbours, RollingChain chain, double reach, double fine, IReadOnlyList<Other> others,
                       IEnumerable<(Edge Edge, double Radius)> bends)
    {
        _chain = chain;
        _fine = fine;
        Vertex? start = null, end = null;
        if (!chain.IsClosed)
        {
            start = EndOf(chain.Links[0], true);
            end = EndOf(chain.Links[^1], false);
            _meetsAnother = others.Any(o => !chain.Links.Any(l => l.Edge.IsSame(o.Edge))
                && o.Edge.AllVertices().Any(v => (start is { } s && v.IsSame(s)) || (end is { } e && v.IsSame(e))));
        }
        foreach (RollingChain.Link link in chain.Links)
        {
            Cancellation.ThrowIfRequested();
            double far = 0;
            for (int i = 0; i <= 4; i++)
            {
                far = Math.Max(far, Math.Tan(Math.Min(RollingChain.Turn(link, link.First + link.Length * (0.02 + 0.24 * i), out _, out _), 3.0) / 2));
            }
            far = 2 * reach * Math.Max(far, 1);
            BoundingBox box = Box(link.Curve, link.Curve.FirstParameter(), link.Curve.LastParameter(), 16);
            foreach (bool first in (ReadOnlySpan<bool>)[true, false])
            {
                RollingChain.Side side = first ? link.One : link.Two;
                Wire[] inners = [.. side.Face.AllWires().Where(w => !w.IsSame(BrepTools.OuterWire(side.Face)) && !w.AllEdges().Any(e => chain.Links.Any(l => l.Edge.IsSame(e))))];
                foreach (Edge edge in neighbours.Edges(side.Face))
                {
                    if (edge.IsSame(link.Edge) || Tool.Degenerated(edge) || Tool.CurveOnSurface(edge, side.Face, out double from, out double to) is not { } curve)
                    {
                        continue;
                    }
                    var along = new EdgeCurveAdaptor(edge);
                    if (Apart(box, Box(along, from, to, 16), far))
                    {
                        continue;
                    }
                    IReadOnlyList<Face> beside = neighbours.Faces(edge);
                    if (beside.Count != 2 || Smooth(edge, beside[0], beside[1], (from + to) / 2))
                    {
                        continue;
                    }
                    Vertex[] ends = [.. edge.AllVertices()];
                    bool atStart = start is { } s && ends.Any(v => v.IsSame(s)), atEnd = end is { } e && ends.Any(v => v.IsSame(e));
                    if (atStart && atEnd)
                    {
                        continue;
                    }
                    Other? round = others.Where(o => o.Edge.IsSame(edge)).Select(static o => (Other?)o).FirstOrDefault();
                    // Another edge of the chain itself is no end of it, though it has the chain's end vertex: the round goes on along
                    // it. (Before review 2 a chain of two edges had each for the other's end, and the contacts cut off there passed
                    // each other at the vertex between them with no room at all: every law on it was refused.)
                    bool own = chain.Links.Any(l => l.Edge.IsSame(edge));
                    Role role = own ? Role.Wall : atStart ? Role.Start : atEnd ? Role.End : Role.Wall;
                    Wire? inner = inners.Where(w => w.AllEdges().Any(e => e.IsSame(edge))).Select(static w => (Wire?)w).FirstOrDefault();
                    _walls.Add(new Wall(link, first, edge, curve, from, to, role, round is { } r && role == Role.Wall ? r.Radius : null,
                                        round is { Radius: null } && role == Role.Wall)
                    {
                        Reach = (g, t) => Half(g, beside[0], beside[1], t),
                        Inner = inner is { } loop ? (Shape)loop : null,
                        Edges = inner?.AllEdges().Count(static e => !Tool.Degenerated(e)) ?? 0,
                        Proud = inner is not null && !RollingChain.IsConvex(neighbours, edge, beside[0], beside[1], (from + to) / 2),
                    });
                }
            }
        }
        foreach ((Edge edge, double radius) in bends)
        {
            foreach (RollingChain.Link link in chain.Links.Where(l => l.Edge.IsSame(edge)))
            {
                _bends.Add((link.First, link.Last, radius, link.Curve.Value((link.Curve.FirstParameter() + link.Curve.LastParameter()) / 2)));
            }
        }
    }

    // The tangent of half the angle the faces' normals turn through at a point of an edge
    private static double Half(Edge edge, Face one, Face two, double t)
    {
        Vector3D n1 = Outward(edge, one, t), n2 = Outward(edge, two, t);
        return n1.Magnitude > 0 && n2.Magnitude > 0 ? Math.Tan(Math.Min(n1.AngleRadiansTo(n2), 3.1) / 2) : 0;
    }

    private static bool Smooth(Edge edge, Face one, Face two, double t)
    {
        if (one.IsSame(two))
        {
            return true;
        }
        Vector3D n1 = Outward(edge, one, t), n2 = Outward(edge, two, t);
        return !(n1.Magnitude > 0 && n2.Magnitude > 0) || n1.AngleRadiansTo(n2) < 1e-2;
    }

    private static Vector3D Outward(Edge edge, Face face, double t)
    {
        if (Tool.CurveOnSurface(edge, face, out _, out _) is not { } curve)
        {
            return default;
        }
        Point2D uv = curve.Value(t);
        new FaceSurfaceAdaptor(face).D1(uv.X, uv.Y, out _, out Vector3D du, out Vector3D dv);
        Vector3D n = du.Cross(dv);
        return face.Orientation == Orientation.Reversed ? n.Reversed() : n;
    }

    private static Vertex? EndOf(RollingChain.Link link, bool start)
    {
        Point3D at = link.Curve.Value(start == link.Forward ? link.Curve.FirstParameter() : link.Curve.LastParameter());
        Vertex[] ends = [.. link.Edge.AllVertices()];
        return ends.Length == 0 ? null : ends.MinBy(v => Tool.Pnt(v).DistanceTo(at));
    }

    private readonly record struct BoundingBox(double X0, double Y0, double Z0, double X1, double Y1, double Z1);

    // The box of points along a curve, wide enough for what lies between them
    private static BoundingBox Box(EdgeCurveAdaptor curve, double from, double to, int count)
    {
        double x0 = double.MaxValue, y0 = x0, z0 = x0, x1 = -x0, y1 = -x0, z1 = -x0, step = 0;
        Point3D? last = null;
        for (int i = 0; i <= count; i++)
        {
            Point3D p = curve.Value(from + (to - from) * i / count);
            (x0, y0, z0) = (Math.Min(x0, p.X), Math.Min(y0, p.Y), Math.Min(z0, p.Z));
            (x1, y1, z1) = (Math.Max(x1, p.X), Math.Max(y1, p.Y), Math.Max(z1, p.Z));
            step = last is { } q ? Math.Max(step, p.DistanceTo(q)) : step;
            last = p;
        }
        return curve.GetType() == CurveKind.Line ? new(x0, y0, z0, x1, y1, z1) : new(x0 - step, y0 - step, z0 - step, x1 + step, y1 + step, z1 + step);
    }

    private static bool Apart(in BoundingBox a, in BoundingBox b, double far) =>
        a.X0 - b.X1 > far || b.X0 - a.X1 > far || a.Y0 - b.Y1 > far || b.Y0 - a.Y1 > far || a.Z0 - b.Z1 > far || b.Z0 - a.Z1 > far;

    // The wall read along its length: on every span of its curve, and as finely as the law asked about changes
    private List<Sample> Samples(Wall wall)
    {
        if (_samples.TryGetValue(wall, out List<Sample>? known))
        {
            return known;
        }
        var samples = new List<Sample>();
        var ts = new SortedSet<double> { wall.From, wall.To };
        foreach (double knot in wall.Knots())
        {
            ts.Add(Math.Clamp(knot, wall.From, wall.To));
        }
        double[] spans = [.. ts];
        double station = (wall.Link.First + wall.Link.Last) / 2;
        for (int i = 0; i + 1 < spans.Length; i++)
        {
            int count = Math.Max(spans.Length > 3 ? 8 : 24, (int)Math.Min(Math.Ceiling(8 * wall.Width(spans[i], spans[i + 1]) / _fine), 1 << 16));
            for (int k = i == 0 ? 0 : 1; k <= count; k++)
            {
                if ((k & 255) == 0)
                {
                    Cancellation.ThrowIfRequested();
                }
                double t = spans[i] + (spans[i + 1] - spans[i]) * k / count;
                samples.Add(new Sample(t, Found(wall, t, ref station)));
            }
        }
        return _samples[wall] = samples;
    }

    private static Place? Found(Wall wall, double t, ref double station)
    {
        double from = Math.Clamp(station, wall.Link.First, wall.Link.Last);
        Place? near = wall.At(t, ref from);
        // And from the link's nearest point: across a round edge a point has a second ball, on the edge's far side, and the least counts
        double other = wall.Nearest(t);
        if (wall.At(t, ref other) is { } nearest && !(near is { } n && n.Radius <= nearest.Radius))
        {
            (near, from) = (nearest, other);
        }
        if (near is not null)
        {
            station = from;
            return near;
        }
        // From elsewhere along the link, where the last point's station leads nowhere
        for (int i = 0; i <= 4; i++)
        {
            from = wall.Link.First + wall.Link.Length * i / 4;
            if (wall.At(t, ref from) is { } found)
            {
                station = from;
                return found;
            }
        }
        return null;
    }

    private static bool On(RollingChain.Link link, double station) =>
        station >= link.First - 1e-9 * link.Length && station <= link.Last + 1e-9 * link.Length;

    // The places of a wall over its link. One that only comes up to an open end of the chain from past it is none of the chain's, as the
    // foot of a step past the edge's end: the round goes on over it there, as one of one radius does (review 4). Not at a corner of several rounds
    private IEnumerable<(double T, Place Place)> Places(Wall wall)
    {
        (double T, Place Place)[] all = [.. OnLink(wall)];
        double first = _chain.Links[0].First, last = _chain.Links[^1].Last, near = 1e-7 * wall.Link.Length;
        return !_chain.IsClosed && !_meetsAnother && wall.Role == Role.Wall
            && (Array.TrueForAll(all, p => p.Place.Station <= first + near) && Samples(wall).Exists(s => s.Place is { } p && p.Station < first - near)
                || Array.TrueForAll(all, p => p.Place.Station >= last - near) && Samples(wall).Exists(s => s.Place is { } p && p.Station > last + near)) ? [] : all;
    }

    // Those where it crosses the link's ends among them
    private IEnumerable<(double T, Place Place)> OnLink(Wall wall)
    {
        Sample? last = null;
        foreach (Sample sample in Samples(wall))
        {
            bool now = sample.Place is { } p && On(wall.Link, p.Station);
            if (last is { Place: { } q } before && sample.Place is { } r)
            {
                foreach (double end in new[] { wall.Link.First, wall.Link.Last })
                {
                    if ((q.Station < end) != (r.Station < end) && Crossing(wall, before.T, sample.T, end) is { } crossed)
                    {
                        yield return crossed;
                    }
                }
            }
            if (now)
            {
                yield return (sample.T, sample.Place!.Value);
            }
            last = sample;
        }
    }

    // Where the wall's place is at a station, between two parameters whose stations lie either side of it
    private static (double T, Place Place)? Crossing(Wall wall, double a, double b, double station)
    {
        double at = station;
        if (Found(wall, a, ref at) is not { } low)
        {
            return null;
        }
        bool below = low.Station < station;
        (double T, Place Place)? best = null;
        for (int i = 0; i < 48; i++)
        {
            double middle = (a + b) / 2;
            at = station;
            if (Found(wall, middle, ref at) is not { } m)
            {
                break;
            }
            best = (middle, m with { Station = station });
            if (Math.Abs(m.Station - station) <= 1e-12 * wall.Link.Length)
            {
                break;
            }
            if ((m.Station < station) == below)
            {
                a = middle;
            }
            else
            {
                b = middle;
            }
        }
        return best;
    }

    /// <summary>The room at a station: the least any boundary leaves there; infinite where none is within reach.</summary>
    public (double Room, Point3D At) At(double station)
    {
        station = _chain.Wrapped(station);
        (double Room, Point3D At) least = (double.PositiveInfinity, Point3D.Origin);
        void Take(double room, Point3D at)
        {
            if (room < least.Room)
            {
                least = (Math.Max(room, 0), at);
            }
        }
        foreach ((double first, double last, double radius, Point3D at) in _bends)
        {
            if (station >= first && station <= last)
            {
                Take(radius, at);
            }
        }
        foreach (Wall wall in _walls)
        {
            if (wall.Role != Role.Wall || !On(wall.Link, station))
            {
                continue;
            }
            Sample? last = null;
            foreach (Sample sample in Samples(wall))
            {
                if (sample.Place is { } p)
                {
                    if (p.Station == station)
                    {
                        Take(p.Room, p.At);
                    }
                    else if (last is { Place: { } q } before && (q.Station < station) != (p.Station < station)
                             && Crossing(wall, before.T, sample.T, station) is { } found)
                    {
                        Take(found.Place.Room, found.Place.At);
                    }
                }
                last = sample;
            }
        }
        return least;
    }

    /// <summary>The least room between two stations (the second may run past a closed chain's end).</summary>
    public (double Room, double Station, Point3D At) Least(double from, double to)
    {
        (double Room, double Station, Point3D At) least = (double.PositiveInfinity, from, Point3D.Origin);
        foreach (double end in (ReadOnlySpan<double>)[from, to])
        {
            (double room, Point3D at) = At(end);
            if (room < least.Room)
            {
                least = (room, end, at);
            }
        }
        bool Between(double station) =>
            (station >= from && station <= to) || (_chain.IsClosed && ((station + _chain.Length >= from && station + _chain.Length <= to) || (station - _chain.Length >= from && station - _chain.Length <= to)));
        Tightest found = Worst(static _ => 1, Between);
        return found.Room < least.Room ? (found.Room, found.Station, found.At) : least;
    }

    /// <summary>Where the law <paramref name="radius"/> of the station stands closest to its room: every place read, and each
    /// that comes nearest among its neighbours refined.</summary>
    /// <param name="radius">The law.</param>
    /// <param name="within">The stations asked about; all of them where null.</param>
    /// <param name="rollsOver">Whether an inner boundary the law's contacts pass all round leaves the law its way: the round takes the
    /// whole of what is there, as a dimple beside the edge, and whether it did is asked of its result.</param>
    public Tightest Worst(Func<double, double> radius, Func<double, bool>? within = null, bool rollsOver = false)
    {
        HashSet<Wall> passed = rollsOver ? Passed(radius) : [];
        var worst = new Tightest(0, 0, double.PositiveInfinity, Point3D.Origin);
        double Ratio(in Place p) => radius(p.Station) / Math.Max(p.Room, 1e-300);
        double most = 0;
        void Take(in Place p)
        {
            if ((within is null || within(p.Station)) && Ratio(p) > most)
            {
                most = Ratio(p);
                worst = new Tightest(p.Station, radius(p.Station), Math.Max(p.Room, 0), p.At);
            }
        }
        foreach ((double first, double last, double room, Point3D at) in _bends)
        {
            int count = Math.Max(16, (int)Math.Min(Math.Ceiling(8 * (last - first) / _fine), 1 << 16));
            for (int i = 0; i <= count; i++)
            {
                Take(new Place(first + (last - first) * i / count, room, 1, at));
            }
        }
        foreach (Wall wall in _walls)
        {
            Cancellation.ThrowIfRequested();
            if (wall.Role != Role.Wall || passed.Contains(wall))
            {
                continue;
            }
            (double T, Place Place)[] places = [.. Places(wall)];
            for (int i = 0; i < places.Length; i++)
            {
                Take(places[i].Place);
                double here = Ratio(places[i].Place);
                bool peak = here > 0.5 * most && (i == 0 || here >= Ratio(places[i - 1].Place)) && (i == places.Length - 1 || here >= Ratio(places[i + 1].Place));
                if (!peak || places.Length < 2)
                {
                    continue;
                }
                double lo = places[Math.Max(i - 1, 0)].T, hi = places[Math.Min(i + 1, places.Length - 1)].T, g = (Math.Sqrt(5) - 1) / 2;
                double station = places[i].Place.Station;
                double Of(double t)
                {
                    if (Found(wall, t, ref station) is { } p && On(wall.Link, p.Station))
                    {
                        Take(p);
                        return Ratio(p);
                    }
                    return 0;
                }
                double c = hi - g * (hi - lo), d = lo + g * (hi - lo), fc = Of(c), fd = Of(d);
                for (int k = 0; k < 40; k++)
                {
                    if (fc > fd)
                    {
                        (hi, d, fd) = (d, c, fc);
                        c = hi - g * (hi - lo);
                        fc = Of(c);
                    }
                    else
                    {
                        (lo, c, fc) = (c, d, fd);
                        d = lo + g * (hi - lo);
                        fd = Of(d);
                    }
                }
            }
        }
        return worst;
    }

    // The walls of the inner boundaries that lie wholly on the edge's side of a law's contacts: each of their points read is at a
    // station of the chain where the law is above the ball that reaches it, by more than that ball changes to the next point read.
    // Only those of what goes into the face, a dimple or a hole, which the round can take away whole (whether it did is asked of
    // its result). The foot of what stands out of the face, a boss or a rib, is never passed: no round takes that away, so it
    // leaves the law the room up to it as any other boundary does (review 2's blocker: such a boss was deleted without a word)
    private HashSet<Wall> Passed(Func<double, double> radius)
    {
        var passed = new HashSet<Wall>(ReferenceEqualityComparer.Instance);
        foreach (IGrouping<Shape, Wall> inner in _walls.Where(static w => w.Inner is not null).GroupBy(static w => w.Inner!.Value, ShapeHasher.Instance))
        {
            // One boundary is read once for each edge of the chain its face is beside: a point counts by any of them
            IGrouping<Shape, Wall>[] edges = [.. inner.GroupBy(static w => (Shape)w.Edge, ShapeHasher.Instance)];
            bool all = edges.Length == inner.First().Edges && !inner.Any(static w => w.Proud);
            foreach (IGrouping<Shape, Wall> edge in edges)
            {
                bool[]? over = null;
                foreach (Wall wall in edge)
                {
                    List<Sample> samples = Samples(wall);
                    over ??= new bool[samples.Count];
                    for (int i = 0; i < samples.Count && samples.Count == over.Length; i++)
                    {
                        if (samples[i].Place is { } p && On(wall.Link, p.Station))
                        {
                            double step = Math.Max(Change(samples, i, -1), Change(samples, i, 1));
                            over[i] |= wall.Role == Role.Wall && !wall.Rounded && radius(p.Station) - p.Radius > Math.Max(step, 1e-3 * p.Radius);
                        }
                    }
                }
                all &= over is not null && Array.TrueForAll(over, static o => o);
            }
            if (all)
            {
                passed.UnionWith(inner);
            }
        }
        return passed;

        double Change(List<Sample> samples, int i, int way) => i + way < 0 || i + way >= samples.Count ? 0
            : samples[i + way].Place is { } next ? Math.Abs(next.Radius - samples[i].Place!.Value.Radius) + Math.Abs(radius(next.Station) - radius(samples[i].Place!.Value.Station))
            : double.PositiveInfinity;
    }

    /// <summary>
    /// Whether the contacts cut off by the faces' edges at an open chain's start pass those cut off at its end, on either face:
    /// the share of the law up to which they don't, and where; a share of 1 or more where the whole of it is well.
    /// </summary>
    public Tightest Ends(Func<double, double> radius)
    {
        var worst = new Tightest(0, 0, double.PositiveInfinity, Point3D.Origin);
        double share = 1;
        foreach (bool first in (ReadOnlySpan<bool>)[true, false])
        {
            (double T, Place Place)[] starts = [.. _walls.Where(w => w.Role == Role.Start && w.First == first).SelectMany(Places)];
            (double T, Place Place)[] ends = [.. _walls.Where(w => w.Role == Role.End && w.First == first).SelectMany(Places)];
            if (starts.Length == 0 || ends.Length == 0)
            {
                continue;
            }
            (Place Start, Place End)? Passed(double part)
            {
                Place[] s = [.. starts.Select(static p => p.Place).Where(p => part * radius(p.Station) > p.Room)];
                Place[] e = [.. ends.Select(static p => p.Place).Where(p => part * radius(p.Station) > p.Room)];
                if (s.Length == 0 || e.Length == 0)
                {
                    return null;
                }
                Place a = s.MaxBy(static p => p.Station), b = e.MinBy(static p => p.Station);
                return a.Station > b.Station ? (a, b) : null;
            }
            if (Passed(share) is not { } passed)
            {
                continue;
            }
            double lo = 0, hi = share;
            for (int i = 0; i < 50; i++)
            {
                double middle = (lo + hi) / 2;
                if (Passed(middle) is { } still)
                {
                    (hi, passed) = (middle, still);
                }
                else
                {
                    lo = middle;
                }
            }
            share = lo;
            double r = radius(passed.Start.Station);
            worst = new Tightest(passed.Start.Station, r, lo * r, passed.Start.At);
        }
        return worst;
    }
}
