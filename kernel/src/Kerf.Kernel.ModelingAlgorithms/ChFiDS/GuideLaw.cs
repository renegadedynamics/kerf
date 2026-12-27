// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Laws;
using Kerf.Fillets;
using Kerf.Geometry;

namespace Kerf.Engine.Fillets.Data;

/// <summary>
/// A radius law of the length along a chain of edges, read over the parameter of the guide ChFi3d walks along (Kerf's own; lane
/// VRF). The guide joins the edges' curves into one B-spline and smooths it, up to 1e-3 off them, and its parameter isn't a length:
/// on a rim it runs up to a hundredth of the radius ahead of the arc or behind it. ChFi3d's section at the guide's parameter w is the
/// ball whose two contacts' middle lies in the plane square to the guide there. So the law is read at the station s whose own ball,
/// of the law's radius, has its middle M(s) in that plane, (M(s) − G(w)) · G'(w) = 0: the ball ChFi3d finds with that radius is
/// then the ball of the station, whatever the guide does.
/// </summary>
/// <remarks>Not safe to share between threads, as the guide and the spine aren't: it keeps what it last worked out.</remarks>
internal sealed class GuideLaw : LawsFunction
{
    private readonly SpineLaw _law;
    private readonly ElSpine _guide;
    private readonly RollingChain _chain;
    private readonly double _first;
    private readonly double _last;
    private double _at = double.NaN;
    private (double S, double S1, double? S2) _known;

    // The stations of the piece, within which its balls are looked for on one edge
    private readonly RollingChain.Link _link;

    // The guide's parameter less the station of a point of the piece: where to look from
    private double _shift;

    private GuideLaw(SpineLaw law, ElSpine guide, RollingChain chain, RollingChain.Link link, double first, double last, double shift)
    {
        _law = law;
        _guide = guide;
        _chain = chain;
        _link = link;
        _first = first;
        _last = last;
        _shift = shift;
    }

    /// <summary>
    /// The pieces of <paramref name="law"/> over the guide's parameters [<paramref name="first"/>, <paramref name="last"/>], cut where the
    /// law isn't smooth and where one edge gives way to the next, each reading its own side of a cut; null where a ball of it can't be
    /// solved, or its stations don't follow the guide's parameter.
    /// </summary>
    public static List<GuideLaw>? Pieces(SpineLaw law, ElSpine guide, RollingChain chain, double first, double last)
    {
        // The stations the guide runs over, a little past either end where a closed chain's stations don't start where the guide does
        double period = chain.Length;
        var cuts = new SortedSet<double>();
        foreach (double at in law.Cuts())
        {
            cuts.Add(at);
        }
        int turns = chain.IsClosed ? 2 : 0;
        for (int turn = -turns; turn <= turns; turn++)
        {
            foreach (RollingChain.Link link in chain.Links)
            {
                if (link.First > 0 || chain.IsClosed)
                {
                    cuts.Add(link.First + turn * period);
                }
            }
        }
        var pieces = new List<GuideLaw>();
        double from = first, start = double.NegativeInfinity, hair = 1e-9 * period;
        double[] ends = [.. cuts, double.PositiveInfinity];
        foreach (double end in ends)
        {
            if (end - start <= hair)
            {
                continue; // two cuts at one place
            }
            // A station inside the piece to find its edge by
            double inside = double.IsInfinity(start) ? double.IsInfinity(end) ? 0.5 * period : end - 1e-6 * period
                : double.IsInfinity(end) ? start + 1e-6 * period : 0.5 * (start + end);
            RollingChain.Link link = chain.At(inside);
            var piece = new GuideLaw(law.Piece(Math.Max(start, first - period), Math.Min(end, last + period)), guide, chain, link, from, last, 0);
            double to = last;
            if (!double.IsInfinity(end))
            {
                if (piece.ParameterOf(end) is not { } cut)
                {
                    return null;
                }
                to = Math.Min(cut, last);
            }
            if (to - from > hair)
            {
                var over = new GuideLaw(piece._law, guide, chain, link, from, to, piece._shift);
                // Followed at both ends and the middle, or not at all
                foreach (double w in (ReadOnlySpan<double>)[from, 0.5 * (from + to), to])
                {
                    if (over.Follow(w) is null)
                    {
                        return null;
                    }
                }
                pieces.Add(over);
                from = to;
            }
            if (to >= last)
            {
                break;
            }
            start = end;
        }
        return pieces.Count == 0 ? null : pieces;
    }

    // The middle of the contacts of the ball at a station, and how it moves with it
    private (Point3D Middle, Vector3D Speed)? Middle(double station)
    {
        double at = _chain.IsClosed ? _link.First + _chain.Wrapped(station - _link.First) : station;
        if (_chain.IsClosed && at > _link.Last + 0.5 * (_chain.Length - _link.Length))
        {
            at -= _chain.Length; // just before the edge, round the seam
        }
        _law.D1(station, out double r, out double slope);
        if (r <= _law.Nothing)
        {
            RollingChain.Frame(_link, at, out Point3D point, out Vector3D way, out _);
            return (point, way);
        }
        return RollingChain.Solve(_link, at, r, slope) is { } ball
            ? (ball.One.Translated(new Vector3D(ball.One, ball.Two) / 2), ball.MiddleSpeed) : null;
    }

    // The guide's parameter whose plane holds a station's middle: by Newton's method on (M − G(w)) . G'(w)
    private double? ParameterOf(double station)
    {
        if (Middle(station) is not { } middle)
        {
            return null;
        }
        double w = station;
        for (int i = 0; i < 40; i++)
        {
            _guide.D2(w, out Point3D g, out Vector3D g1, out Vector3D g2);
            Vector3D to = new(g, middle.Middle);
            double slope = g1.MagnitudeSquared - to.Dot(g2), step = to.Dot(g1) / slope;
            if (!(slope > 1e-3 * g1.MagnitudeSquared))
            {
                return null;
            }
            w += step;
            if (Math.Abs(step) <= 1e-14 * (1 + Math.Abs(w)))
            {
                break;
            }
        }
        _shift = w - station;
        return w;
    }

    // The station whose ball is the section at w, with its derivative
    private (double Station, double Slope)? Follow(double w)
    {
        _guide.D2(w, out Point3D g, out Vector3D g1, out Vector3D g2);
        // From the last one worked out where it is near, or else as the piece's own shift says
        double s = Math.Abs(w - _at) <= 0.05 * _link.Length ? _known.S + _known.S1 * (w - _at) : w - _shift, last = double.PositiveInfinity;
        for (int i = 0; i < 40; i++)
        {
            if (Middle(s) is not { } middle)
            {
                return null;
            }
            Vector3D to = new(g, middle.Middle);
            double along = middle.Speed.Dot(g1);
            if (!(along > 1e-3 * g1.Magnitude))
            {
                return null;
            }
            double step = -to.Dot(g1) / along;
            if (Math.Abs(step) <= 1e-14 * (1 + Math.Abs(s)) || (Math.Abs(step) <= 1e-11 * (1 + Math.Abs(s)) && Math.Abs(step) >= last / 2))
            {
                return (s, (g1.MagnitudeSquared - to.Dot(g2)) / along);
            }
            last = Math.Abs(step);
            s += step;
        }
        return null;
    }

    private (double S, double S1) Station(double w)
    {
        if (w == _at)
        {
            return (_known.S, _known.S1);
        }
        if (Follow(w) is not { } here)
        {
            // Followed where the piece was made, so only far outside it: the station moves on as the parameter does
            return (w - _shift, 1);
        }
        _known = (here.Station, here.Slope, null);
        _at = w;
        return here;
    }

    // The station's second derivative
    private double Second(double w)
    {
        (double S, double Slope) here = Station(w);
        if (w != _at)
        {
            return 0;
        }
        if (_known.S2 is { } known)
        {
            return known;
        }
        // Differentiated twice: F(w, s) = (M(s) − G(w)) . G'(w) = 0. M'' is by differences over the stations, along one edge's own
        // surfaces, where it is smooth; the guide, which bends sharply where it is smoothed between two edges, by its own derivatives
        _guide.D3(w, out Point3D g, out Vector3D g1, out Vector3D g2, out Vector3D g3);
        double h = 1e-4 * _link.Length, second = 0;
        if (Middle(here.S) is { } at && Middle(here.S - h) is { } before && Middle(here.S + h) is { } after)
        {
            Vector3D to = new(g, at.Middle), bend = (after.Speed - before.Speed) / (2 * h);
            double s1 = here.Slope;
            second = (3 * g1.Dot(g2) - to.Dot(g3) - 2 * s1 * at.Speed.Dot(g2) - s1 * s1 * bend.Dot(g1)) / at.Speed.Dot(g1);
        }
        _known = (here.S, here.Slope, second);
        return second;
    }

    public override double Value(double x) => _law.Value(Station(x).S);

    public override void D1(double x, out double f, out double d)
    {
        (double s, double s1) = Station(x);
        _law.D1(s, out f, out d);
        d *= s1;
    }

    public override void D2(double x, out double f, out double d, out double d2)
    {
        (double s, double s1) = Station(x);
        double s2 = Second(x);
        _law.D2(s, out f, out d, out d2);
        d2 = d2 * s1 * s1 + d * s2;
        d *= s1;
    }

    public override Continuity Continuity() => global::Kerf.Geometry.Continuity.CN;

    public override int NbIntervals(Continuity s) => 1; // a piece has no breaks inside it

    public override void Intervals(NCollection_Array1<double> t, Continuity s)
    {
        t.SetValue(t.Lower(), _first);
        t.SetValue(t.Lower() + 1, _last);
    }

    public override LawsFunction Trim(double pFirst, double pLast, double tol) => new GuideLaw(_law, _guide, _chain, _link, pFirst, pLast, _shift);

    public override void Bounds(out double pFirst, out double pLast)
    {
        pFirst = _first;
        pLast = _last;
    }
}
