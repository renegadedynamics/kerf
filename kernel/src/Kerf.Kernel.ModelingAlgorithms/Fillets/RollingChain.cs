// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Fillets.Data;
using Kerf.Engine.Measurement;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Geometry;
using Kerf.Topology;

namespace Kerf.Fillets;

/// <summary>
/// The balls that roll along a chain of tangent edges, solved on the edges' own faces apart from ChFi3d (lane VRF): what a
/// radius law's room, a round's width and a finished round's deviation are all worked out from. The ball of radius r at the
/// station w (a length along the chain) touches both faces beside the edge, and the middle of its two contacts lies in the
/// plane square to the chain at w, as ChFi3d places its own sections.
/// </summary>
/// <remarks>Not safe to share between threads: each solve starts from what the last one found.</remarks>
internal sealed class RollingChain
{
    /// <summary>One face beside an edge of the chain.</summary>
    /// <param name="Face">The face.</param>
    /// <param name="Surface">Its surface.</param>
    /// <param name="Curve">The edge on it.</param>
    /// <param name="Outward">1 where the surface's normal points out of the part, -1 where into it.</param>
    /// <param name="Held">1 where the face holds the edge the way its curve runs, -1 the other way.</param>
    public sealed record Side(Face Face, FaceSurfaceAdaptor Surface, Curve2D Curve, double Outward, double Held);

    /// <summary>One edge of the chain, between the stations First and Last.</summary>
    /// <param name="Edge">The edge.</param>
    /// <param name="Curve">Its curve.</param>
    /// <param name="Forward">Whether the chain runs the way the curve does.</param>
    /// <param name="First">Its first station.</param>
    /// <param name="Last">Its last.</param>
    /// <param name="One">A face beside it.</param>
    /// <param name="Two">The other.</param>
    /// <param name="Into">-1 where the ball lies in the part (a convex edge), 1 where it lies outside (a concave one).</param>
    public sealed record Link(Edge Edge, EdgeCurveAdaptor Curve, bool Forward, double First, double Last, Side One, Side Two, double Into)
    {
        public double Length => Last - First;

        /// <summary>Whether it starts at an open chain's start, past which its balls go on.</summary>
        public bool OpensStart { get; init; }

        /// <summary>Whether it ends at an open chain's end.</summary>
        public bool OpensEnd { get; init; }

        /// <summary>The lengths along its curve, where that is neither a line nor a circle.</summary>
        internal Lengths? Along { get; } = Curve.GetType() is CurveKind.Line or CurveKind.Circle ? null : new Lengths(Curve);
    }

    /// <summary>
    /// The parameter of a curve at a length along it, as smooth as the curve itself (review 3's H2; decision 81117). The engine's
    /// <see cref="AbscissaPoint"/> answers with a knot of a B-spline for every length within 1e-7 of that knot's own, sometimes
    /// 1e-9: the parameter stood still across each knot and jumped at either side of it, so a ball's place wasn't a continuous
    /// function of its station there, and a station looked for by Newton's method inside such a step wasn't found. Here the length
    /// from the curve's start to a parameter is one fixed rule's: Gauss's sixteen points on each piece between two breaks (the
    /// knots, and each span between them in four) and on the part of the last piece up to the parameter. That is continuous across
    /// every break, smooth between them, and its own inverse by Newton's method to rounding.
    /// </summary>
    internal sealed class Lengths
    {
        private static ReadOnlySpan<double> Nodes =>
        [
            0.0950125098376374, 0.2816035507792589, 0.4580167776572274, 0.6178762444026438,
            0.7554044083550030, 0.8656312023878318, 0.9445750230732326, 0.9894009349916499,
        ];

        private static ReadOnlySpan<double> Weights =>
        [
            0.1894506104550685, 0.1826034150449236, 0.1691565193950025, 0.1495959888165767,
            0.1246289712555339, 0.0951585116824928, 0.0622535239386479, 0.0271524594117541,
        ];

        private readonly EdgeCurveAdaptor _curve;
        private readonly double[] _breaks;
        private readonly double[] _upTo;
        private readonly double[] _speed; // at each break

        public Lengths(EdgeCurveAdaptor curve)
        {
            _curve = curve;
            double a = curve.FirstParameter(), b = curve.LastParameter();
            var ends = new List<double> { a };
            if (curve.GetType() == CurveKind.BSplineCurve)
            {
                foreach (double knot in curve.BSpline().Knots)
                {
                    if (knot > ends[^1] + 1e-12 * (b - a) && knot < b - 1e-12 * (b - a))
                    {
                        ends.Add(knot);
                    }
                }
            }
            ends.Add(b);
            int pieces = curve.GetType() == CurveKind.BSplineCurve ? 4 : 16;
            _breaks = new double[(ends.Count - 1) * pieces + 1];
            for (int i = 0; i + 1 < ends.Count; i++)
            {
                for (int k = 0; k < pieces; k++)
                {
                    _breaks[i * pieces + k] = ends[i] + (ends[i + 1] - ends[i]) * k / pieces;
                }
            }
            _breaks[^1] = b;
            _upTo = new double[_breaks.Length];
            _speed = [.. _breaks.Select(Speed)];
            for (int i = 1; i < _breaks.Length; i++)
            {
                _upTo[i] = _upTo[i - 1] + Piece(_breaks[i - 1], _breaks[i]);
            }
        }

        /// <summary>The curve's whole length by this rule.</summary>
        public double Whole => _upTo[^1];

        private double Speed(double t)
        {
            _curve.D1(t, out _, out Vector3D d);
            return d.Magnitude;
        }

        // The length between two parameters of one piece
        private double Piece(double from, double to)
        {
            double middle = (from + to) / 2, half = (to - from) / 2, sum = 0;
            for (int k = 0; k < Nodes.Length; k++)
            {
                sum += Weights[k] * (Speed(middle + half * Nodes[k]) + Speed(middle - half * Nodes[k]));
            }
            return half * sum;
        }

        /// <summary>The parameter at a share of the curve's whole length from its start, between 0 and 1.</summary>
        public double Parameter(double share)
        {
            double length = share * Whole;
            int low = 0, high = _breaks.Length - 2;
            while (low < high)
            {
                int middle = (low + high + 1) / 2;
                if (_upTo[middle] <= length)
                {
                    low = middle;
                }
                else
                {
                    high = middle - 1;
                }
            }
            double from = _breaks[low], to = _breaks[low + 1], rest = length - _upTo[low], whole = _upTo[low + 1] - _upTo[low];
            double part = whole > 0 ? rest / whole : 0, t = from + (to - from) * part;
            if (whole > 0 && _speed[low] > 0 && _speed[low + 1] > 0)
            {
                // From the cubic with the parameter's own slopes over the length at both ends, which is mostly a step from it
                double back = 1 - part, near = from + part * whole / _speed[low], far = to - back * whole / _speed[low + 1];
                t = Math.Clamp(back * back * (1 + 2 * part) * from + part * part * (1 + 2 * back) * to + back * back * (near - from) - part * part * (to - far), from, to);
            }
            for (int i = 0; i < 20; i++)
            {
                double speed = Speed(t);
                if (!(speed > 0))
                {
                    break;
                }
                double step = (rest - Piece(from, t)) / speed, next = Math.Clamp(t + step, from, to);
                // What is left after a step goes with its square
                bool settled = Math.Abs(next - t) <= Math.Max(4e-16 * (Math.Abs(from) + Math.Abs(to)), 1e-9 * (to - from));
                t = next;
                if (settled)
                {
                    break;
                }
            }
            return t;
        }
    }

    /// <summary>A ball at rest on both faces.</summary>
    /// <param name="Center">Its centre.</param>
    /// <param name="One">Its contact with the link's first face.</param>
    /// <param name="Two">Its contact with the second.</param>
    /// <param name="Uv1">The first contact's parameters.</param>
    /// <param name="Uv2">The second's.</param>
    /// <param name="Normal1">The first face's outward normal there.</param>
    /// <param name="Normal2">The second's.</param>
    /// <param name="Speed">How the centre moves for each unit of station, with the radius changing at the slope asked.</param>
    /// <param name="MiddleSpeed">How the middle of the two contacts does.</param>
    public readonly record struct Ball(Point3D Center, Point3D One, Point3D Two, Point2D Uv1, Point2D Uv2, Vector3D Normal1, Vector3D Normal2, Vector3D Speed, Vector3D MiddleSpeed);

    private RollingChain(IReadOnlyList<Link> links, bool closed)
    {
        Links = links;
        IsClosed = closed;
        Length = links[^1].Last;
    }

    /// <summary>The chain's edges in order, from station 0.</summary>
    public IReadOnlyList<Link> Links { get; }

    /// <summary>Whether it closes on itself, tangent.</summary>
    public bool IsClosed { get; }

    /// <summary>The chain's length.</summary>
    public double Length { get; }

    /// <summary>
    /// The chain ChFi3d found (<paramref name="spine"/>), read from the shape; null where an edge of it isn't between two faces with
    /// a corner between them, or can't be read.
    /// </summary>
    public static RollingChain? Read(FilletLimits.Neighbours neighbours, Spine spine)
    {
        var links = new List<Link>();
        double at = 0;
        for (int i = 1; i <= spine.EdgeCount; i++)
        {
            Edge edge = spine.Edges(i);
            IReadOnlyList<Face> faces = neighbours.Faces(edge);
            if (Tool.Degenerated(edge) || faces.Count != 2 || faces[0].IsSame(faces[1]))
            {
                return null;
            }
            var curve = new EdgeCurveAdaptor(edge);
            if (ReadSide(neighbours, edge, faces[0]) is not { } one || ReadSide(neighbours, edge, faces[1]) is not { } two)
            {
                return null;
            }
            double length = spine.Length(i), middle = (curve.FirstParameter() + curve.LastParameter()) / 2;
            curve.D1(middle, out _, out Vector3D tangent);
            Vector3D into = Inward(one, middle, tangent), n2 = Normal(two, two.Curve.Value(middle));
            if (!(length > 0) || into.Magnitude < 1e-12 || n2.Magnitude < 1e-12)
            {
                return null;
            }
            double turn = into.Dot(n2);
            links.Add(new Link(edge, curve, edge.Orientation != Orientation.Reversed, at, at + length, one, two, turn < 0 ? -1 : 1)
            {
                OpensStart = i == 1 && !spine.IsPeriodic,
                OpensEnd = i == spine.EdgeCount && !spine.IsPeriodic,
            });
            at += length;
        }
        return links.Count == 0 ? null : new RollingChain(links, spine.IsPeriodic);
    }

    /// <summary>Whether an edge between two faces is shown to be convex at a parameter of it: the part fills less than half the
    /// space about it, as at the rim of a hole or a dimple, and not as at the foot of a boss. False where it can't be read.</summary>
    public static bool IsConvex(FilletLimits.Neighbours neighbours, Edge edge, Face one, Face two, double t)
    {
        if (one.IsSame(two) || ReadSide(neighbours, edge, one) is not { } first || ReadSide(neighbours, edge, two) is not { } second)
        {
            return false;
        }
        new EdgeCurveAdaptor(edge).D1(t, out _, out Vector3D tangent);
        Vector3D into = Inward(first, t, tangent), normal = Normal(second, second.Curve.Value(t));
        return into.Magnitude > 1e-12 && normal.Magnitude > 1e-12 && into.Dot(normal) < -1e-9;
    }

    private static Side? ReadSide(FilletLimits.Neighbours neighbours, Edge edge, Face face)
    {
        Curve2D? curve = Tool.CurveOnSurface(edge, face, out _, out _);
        return curve is null ? null
            : new Side(face, new FaceSurfaceAdaptor(face), curve, face.Orientation == Orientation.Reversed ? -1 : 1,
                       neighbours.Oriented(face, edge).Orientation == Orientation.Reversed ? -1 : 1);
    }

    // A face's outward unit normal
    private static Vector3D Normal(Side side, Point2D uv)
    {
        side.Surface.D1(uv.X, uv.Y, out _, out Vector3D du, out Vector3D dv);
        Vector3D n = du.Cross(dv);
        double size = n.Magnitude;
        return size > 0 ? side.Outward / size * n : default;
    }

    // The unit way into the face from its edge, square to it: the face is on the left of the edge as it holds it
    private static Vector3D Inward(Side side, double t, Vector3D tangent)
    {
        Vector3D into = side.Held * Normal(side, side.Curve.Value(t)).Cross(tangent);
        double size = into.Magnitude;
        return size > 0 ? into / size : default;
    }

    /// <summary>The station brought into the chain: round it where it closes; as it is where it doesn't.</summary>
    public double Wrapped(double station) => IsClosed ? station - Math.Floor(station / Length) * Length : station;

    /// <summary>The link a station is on; the first and last go on past the chain's ends.</summary>
    public Link At(double station)
    {
        station = Wrapped(station);
        int low = 0, high = Links.Count - 1;
        while (low < high)
        {
            int middle = (low + high) / 2;
            if (station < Links[middle].Last)
            {
                high = middle;
            }
            else
            {
                low = middle + 1;
            }
        }
        return Links[low];
    }

    /// <summary>The curve's parameter at a station of the link.</summary>
    public static double Parameter(Link link, double station)
    {
        double a = link.Curve.FirstParameter(), b = link.Curve.LastParameter(), along = Math.Clamp(station - link.First, 0, link.Length);
        if (!link.Forward)
        {
            along = link.Length - along;
        }
        double t = a + (b - a) * along / link.Length;
        if (link.Along is not { } lengths || along <= 0 || along >= link.Length)
        {
            return t;
        }
        return lengths.Parameter(along / link.Length);
    }

    /// <summary>The chain's point at a station, its unit way on and its curvature vector. Past the link's ends its curve goes on, by its
    /// length still, so that the station is as smooth there as inside.</summary>
    public static void Frame(Link link, double station, out Point3D point, out Vector3D way, out Vector3D bend)
    {
        double t = Parameter(link, station), past = station - Math.Clamp(station, link.First, link.Last);
        link.Curve.D2(t, out point, out Vector3D d1, out Vector3D d2);
        if (past != 0)
        {
            link.Curve.D2(Beyond(link, t, link.Forward ? past : -past, d1.Magnitude), out point, out d1, out d2);
        }
        double speed = d1.Magnitude;
        way = (link.Forward ? 1 : -1) / speed * d1;
        bend = (d2 - d2.Dot(way) * way) / (speed * speed);
    }

    // The parameter a length past an end of a link's curve, by Newton's method on the length, integrated by Gauss's five points
    private static double Beyond(Link link, double t, double length, double speed)
    {
        double at = t + length / speed;
        if (link.Curve.GetType() is CurveKind.Line or CurveKind.Circle)
        {
            return at;
        }
        ReadOnlySpan<double> x = [0, 0.538469310105683, 0.906179845938664], w = [0.568888888888889, 0.478628670499366, 0.236926885056189];
        for (int i = 0; i < 6; i++)
        {
            double middle = (t + at) / 2, half = (at - t) / 2, sum = 0;
            for (int k = 0; k < 3; k++)
            {
                sum += w[k] * Speed(middle + half * x[k]);
                if (k > 0)
                {
                    sum += w[k] * Speed(middle - half * x[k]);
                }
            }
            double step = (length - half * sum) / Speed(at);
            if (!(Math.Abs(step) <= 2 * Math.Abs(length / speed)))
            {
                return t + length / speed; // the curve stops there
            }
            at += step;
            if (Math.Abs(step) <= 1e-14 * (Math.Abs(t) + Math.Abs(at)))
            {
                break;
            }
        }
        return at;

        double Speed(double u)
        {
            link.Curve.D1(u, out _, out Vector3D d);
            return d.Magnitude;
        }
    }

    /// <summary>The station of the point nearest <paramref name="p"/>'s own plane square to the link, by Newton's method from the
    /// station given: where (p - C) . C' is nothing.</summary>
    public static bool Station(Link link, in Point3D p, ref double station)
    {
        for (int i = 0; i < 40; i++)
        {
            Frame(link, station, out Point3D c, out Vector3D way, out Vector3D bend);
            Vector3D to = new(c, p);
            double off = to.Dot(way), slope = 1 - to.Dot(bend);
            if (Math.Abs(off) <= 1e-13 * (link.Length + Math.Abs(station)))
            {
                return true;
            }
            if (slope <= 1e-3)
            {
                return false; // past the centre the chain bends about
            }
            station += Math.Clamp(off / slope, -0.25 * link.Length, 0.25 * link.Length);
        }
        return false;
    }

    /// <summary>The angle between the two faces' normals at a station's point of the edge, which the round turns through between
    /// planes, and the ways into the faces from it.</summary>
    public static double Turn(Link link, double station, out Vector3D into1, out Vector3D into2)
    {
        double t = Parameter(link, station);
        link.Curve.D1(t, out _, out Vector3D tangent);
        into1 = Inward(link.One, t, tangent);
        into2 = Inward(link.Two, t, tangent);
        return Normal(link.One, link.One.Curve.Value(t)).AngleRadiansTo(Normal(link.Two, link.Two.Curve.Value(t)));
    }

    /// <summary>The ball of radius <paramref name="r"/> at a station, its radius changing at <paramref name="slope"/> for each unit of
    /// it; null where none was found touching both surfaces there.</summary>
    /// <param name="link">The link the station is on.</param>
    /// <param name="station">The station.</param>
    /// <param name="r">The radius.</param>
    /// <param name="slope">The radius's change with the station.</param>
    /// <param name="near">A ball near it to start from, on the same link; or null to start from the edge.</param>
    public static Ball? Solve(Link link, double station, double r, double slope, Ball? near = null)
    {
        Frame(link, station, out Point3D at, out Vector3D way, out Vector3D bend);
        Span<double> x = stackalloc double[4];
        if (near is { } from)
        {
            (x[0], x[1], x[2], x[3]) = (from.Uv1.X, from.Uv1.Y, from.Uv2.X, from.Uv2.Y);
            if (Newton(link, at, way, r, x))
            {
                return Finish(link, at, way, bend, r, slope, x);
            }
        }
        // From the edge: the contacts of the ball between the two tangent planes, in steps of radius where one is too far
        double turn = Turn(link, station, out Vector3D into1, out Vector3D into2);
        double t = Parameter(link, station), past = station - Math.Clamp(station, link.First, link.Last);
        foreach (int steps in (ReadOnlySpan<int>)[1, 4, 16])
        {
            Point2D uv1 = link.One.Curve.Value(t), uv2 = link.Two.Curve.Value(t);
            (x[0], x[1], x[2], x[3]) = (uv1.X, uv1.Y, uv2.X, uv2.Y);
            bool found = true;
            for (int k = 1; k <= steps && found; k++)
            {
                double set = r / steps * Math.Tan(turn / 2);
                Vector3D on = k == 1 ? past * way : default;
                Move(link.One.Surface, x[..2], set * into1 + on);
                Move(link.Two.Surface, x[2..], set * into2 + on);
                found = Newton(link, at, way, r * k / steps, x);
            }
            if (found)
            {
                return Finish(link, at, way, bend, r, slope, x);
            }
        }
        return null;
    }

    // Moves a point of a surface by a way near its tangent plane
    private static void Move(FaceSurfaceAdaptor surface, Span<double> uv, Vector3D by)
    {
        surface.D1(uv[0], uv[1], out _, out Vector3D du, out Vector3D dv);
        double a = du.Dot(du), b = du.Dot(dv), c = dv.Dot(dv), det = a * c - b * b;
        if (det > 1e-24 * a * c)
        {
            double p = by.Dot(du), q = by.Dot(dv);
            uv[0] += (c * p - b * q) / det;
            uv[1] += (a * q - b * p) / det;
        }
    }

    private readonly ref struct Contact
    {
        public readonly Point3D P;
        public readonly Vector3D Du, Dv, N, Nu, Nv;

        public Contact(Side side, double u, double v)
        {
            side.Surface.D2(u, v, out P, out Du, out Dv, out Vector3D duu, out Vector3D dvv, out Vector3D duv);
            Vector3D n = Du.Cross(Dv);
            double size = n.Magnitude, k = size > 0 ? side.Outward / size : 0;
            N = k * n;
            Vector3D nu = k * (duu.Cross(Dv) + Du.Cross(duv)), nv = k * (duv.Cross(Dv) + Du.Cross(dvv));
            Nu = nu - nu.Dot(N) * N;
            Nv = nv - nv.Dot(N) * N;
        }
    }

    // The equations' matrix at x: the two contacts' centres the same, and their middle in the plane square to the chain
    private static void Matrix(in Contact one, in Contact two, Vector3D way, double s, Span<double> m)
    {
        Vector3D a = one.Du + s * one.Nu, b = one.Dv + s * one.Nv, c = two.Du + s * two.Nu, d = two.Dv + s * two.Nv;
        (m[0], m[1], m[2], m[3]) = (a.X, b.X, -c.X, -d.X);
        (m[4], m[5], m[6], m[7]) = (a.Y, b.Y, -c.Y, -d.Y);
        (m[8], m[9], m[10], m[11]) = (a.Z, b.Z, -c.Z, -d.Z);
        (m[12], m[13], m[14], m[15]) = (one.Du.Dot(way) / 2, one.Dv.Dot(way) / 2, two.Du.Dot(way) / 2, two.Dv.Dot(way) / 2);
    }

    private static bool Newton(Link link, in Point3D at, Vector3D way, double r, Span<double> x)
    {
        double s = link.Into * r, last = double.PositiveInfinity;
        Span<double> m = stackalloc double[16], f = stackalloc double[4];
        for (int i = 0; i < 30; i++)
        {
            var one = new Contact(link.One, x[0], x[1]);
            var two = new Contact(link.Two, x[2], x[3]);
            Vector3D gap = new Vector3D(two.P, one.P) + s * (one.N - two.N);
            Vector3D middle = (new Vector3D(at, one.P) + new Vector3D(at, two.P)) / 2;
            (f[0], f[1], f[2], f[3]) = (-gap.X, -gap.Y, -gap.Z, -middle.Dot(way));
            double off = Math.Max(gap.Magnitude, Math.Abs(f[3]));
            double size = r + Math.Abs(at.X) + Math.Abs(at.Y) + Math.Abs(at.Z);
            if (off <= 4e-16 * size || (off <= 1e-12 * size && off >= last / 4))
            {
                return true;
            }
            last = off;
            Matrix(one, two, way, s, m);
            if (!double.IsFinite(off) || !Eliminate(m, f, 4))
            {
                return false;
            }
            // No further at once than the ball's size
            double step = Math.Max((f[0] * one.Du + f[1] * one.Dv).Magnitude, (f[2] * two.Du + f[3] * two.Dv).Magnitude);
            double share = step > r && r > 0 ? r / step : 1;
            for (int k = 0; k < 4; k++)
            {
                x[k] += share * f[k];
            }
        }
        return false;
    }

    private static Ball? Finish(Link link, in Point3D at, Vector3D way, Vector3D bend, double r, double slope, ReadOnlySpan<double> x)
    {
        var one = new Contact(link.One, x[0], x[1]);
        var two = new Contact(link.Two, x[2], x[3]);
        double s = link.Into * r;
        Span<double> m = stackalloc double[16], f = stackalloc double[4];
        Matrix(one, two, way, s, m);
        Vector3D turning = -(link.Into * slope) * (one.N - two.N);
        Vector3D middle = (new Vector3D(at, one.P) + new Vector3D(at, two.P)) / 2;
        (f[0], f[1], f[2], f[3]) = (turning.X, turning.Y, turning.Z, 1 - middle.Dot(bend));
        if (!Eliminate(m, f, 4))
        {
            return null;
        }
        Vector3D speed = f[0] * (one.Du + s * one.Nu) + f[1] * (one.Dv + s * one.Nv) + link.Into * slope * one.N;
        return new Ball(one.P.Translated(s * one.N), one.P, two.P, new Point2D(x[0], x[1]), new Point2D(x[2], x[3]), one.N, two.N, speed,
                        (f[0] * one.Du + f[1] * one.Dv + f[2] * two.Du + f[3] * two.Dv) / 2);
    }

    // Gauss's elimination with pivots; false where the matrix is singular to rounding
    private static bool Eliminate(Span<double> m, Span<double> f, int n)
    {
        for (int k = 0; k < n; k++)
        {
            int best = k;
            for (int i = k + 1; i < n; i++)
            {
                if (Math.Abs(m[i * n + k]) > Math.Abs(m[best * n + k]))
                {
                    best = i;
                }
            }
            double pivot = m[best * n + k];
            if (!(Math.Abs(pivot) > 1e-300))
            {
                return false;
            }
            if (best != k)
            {
                for (int j = 0; j < n; j++)
                {
                    (m[k * n + j], m[best * n + j]) = (m[best * n + j], m[k * n + j]);
                }
                (f[k], f[best]) = (f[best], f[k]);
            }
            for (int i = k + 1; i < n; i++)
            {
                double share = m[i * n + k] / pivot;
                for (int j = k; j < n; j++)
                {
                    m[i * n + j] -= share * m[k * n + j];
                }
                f[i] -= share * f[k];
            }
        }
        for (int k = n - 1; k >= 0; k--)
        {
            for (int j = k + 1; j < n; j++)
            {
                f[k] -= m[k * n + j] * f[j];
            }
            f[k] /= m[k * n + k];
        }
        return true;
    }

    /// <summary>
    /// The ball that touches one face at the point <paramref name="uv"/> and the other face too: the largest whose contact
    /// there reaches just that point, and the station it is at. Null where there is none by the link.
    /// </summary>
    /// <param name="link">The link.</param>
    /// <param name="first">Whether the point is on the link's first face.</param>
    /// <param name="uv">The point's parameters on it.</param>
    /// <param name="station">Where to look from; the ball's own station after.</param>
    public static double? RadiusThrough(Link link, bool first, Point2D uv, ref double station)
    {
        Side on = first ? link.One : link.Two, other = first ? link.Two : link.One;
        var at = new Contact(on, uv.X, uv.Y);
        double t = Parameter(link, station);
        Point2D start = other.Curve.Value(t);
        Vector3D n = Normal(other, start);
        double open = 1 - at.N.Dot(n);
        if (open < 1e-12)
        {
            return null;
        }
        Point3D edge = link.Curve.Value(t);
        double r = link.Into * new Vector3D(edge, at.P).Dot(n) / open;
        if (!(r > 0))
        {
            return null;
        }
        // From the ball between the tangent planes: its contact with the other face
        Span<double> x = stackalloc double[2];
        (x[0], x[1]) = (start.X, start.Y);
        Move(other.Surface, x, new Vector3D(edge, at.P) + link.Into * r * (at.N - n));
        Span<double> m = stackalloc double[9], f = stackalloc double[3];
        double last = double.PositiveInfinity;
        for (int i = 0; i < 40; i++)
        {
            var two = new Contact(other, x[0], x[1]);
            double s = link.Into * r;
            Vector3D gap = new Vector3D(at.P, two.P) + s * (two.N - at.N);
            double off = gap.Magnitude, size = r + new Vector3D(Point3D.Origin, at.P).Magnitude;
            if (off <= 4e-16 * size || (off <= 1e-12 * size && off >= last / 4))
            {
                Point3D middle = at.P.Translated(new Vector3D(at.P, two.P) / 2);
                return r > 0 && Station(link, middle, ref station) ? r : null;
            }
            last = off;
            Vector3D a = two.Du + s * two.Nu, b = two.Dv + s * two.Nv, c = link.Into * (two.N - at.N);
            (m[0], m[1], m[2]) = (a.X, b.X, c.X);
            (m[3], m[4], m[5]) = (a.Y, b.Y, c.Y);
            (m[6], m[7], m[8]) = (a.Z, b.Z, c.Z);
            (f[0], f[1], f[2]) = (-gap.X, -gap.Y, -gap.Z);
            if (!double.IsFinite(off) || !Eliminate(m, f, 3))
            {
                return null;
            }
            x[0] += f[0];
            x[1] += f[1];
            r += f[2];
        }
        return null;
    }
}
