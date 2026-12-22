// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Construction.Laws;
using Kerf.Geometry;

namespace Kerf.Engine.Fillets.Data;

/// <summary>
/// A radius law of the length along a chain of edges, read over the parameter of the guide ChFi3d walks along (Kerf's own; lane
/// VRF). The guide joins the edges' curves into one B-spline and smooths it, and its parameter isn't a length: on a rim it runs
/// up to a hundredth of the radius ahead of the arc or behind it. So the law is read where the guide's point is on the edges:
/// at the station s with (G(w) − C(s)) · C'(s) = 0.
/// </summary>
internal sealed class GuideLaw : LawsFunction
{
    private readonly SpineLaw _law;
    private readonly ElSpine _guide;
    private readonly FilSpine _spine;
    private readonly double _first;
    private readonly double _last;

    /// <summary>The law over the guide's parameters [<paramref name="first"/>, <paramref name="last"/>], <paramref name="law"/> the
    /// piece of it over the stations those are at.</summary>
    public GuideLaw(SpineLaw law, ElSpine guide, FilSpine spine, double first, double last)
    {
        _law = law;
        _guide = guide;
        _spine = spine;
        _first = first;
        _last = last;
    }

    /// <summary>The pieces of <paramref name="law"/>, each over the guide's parameters its stations are at.</summary>
    public static IEnumerable<GuideLaw> Pieces(SpineLaw law, ElSpine guide, FilSpine spine, double first, double last)
    {
        double from = first;
        SpineLaw[] pieces = [.. law.Pieces()];
        for (int i = 0; i < pieces.Length; i++)
        {
            pieces[i].Bounds(out _, out double cut);
            double to = i == pieces.Length - 1 ? last : Parameter(guide, spine, cut, first, last);
            yield return new GuideLaw(pieces[i], guide, spine, from, to);
            from = to;
        }
    }

    // The guide's parameter whose point is at a station: the inverse of Station, by the secant method inside the range
    private static double Parameter(ElSpine guide, FilSpine spine, double station, double first, double last)
    {
        double a = first, b = last, w = Math.Clamp(station, first, last);
        for (int i = 0; i < 60; i++)
        {
            double off = Station(guide, spine, w, out double slope, out _) - station;
            if (Math.Abs(off) <= 1e-13 * (last - first))
            {
                break;
            }
            if (off > 0)
            {
                b = w;
            }
            else
            {
                a = w;
            }
            double next = w - off / slope;
            w = next > a && next < b ? next : (a + b) / 2;
        }
        return w;
    }

    // Where the guide's point at w is on the edges, with its first two derivatives; the edges go on along their tangents past an
    // open spine's ends, as the spine does. The guide is within its tolerance of the edges, so w itself is near enough to start
    private static double Station(ElSpine guide, FilSpine spine, double w, out double d, out double d2)
    {
        guide.D2(w, out Point3D g, out Vector3D g1, out Vector3D g2);
        double s = w;
        Vector3D way = default, bend = default, to = default;
        for (int i = 0; i < 30; i++)
        {
            spine.D2(s, out Point3D c, out way, out bend);
            to = new Vector3D(c, g);
            double step = to.Dot(way) / Math.Max(1 - to.Dot(bend), 0.1);
            s += step;
            if (Math.Abs(step) <= 1e-13 * (1 + Math.Abs(s)))
            {
                break;
            }
        }
        double slope = 1 - to.Dot(bend);
        d = g1.Dot(way) / slope;
        d2 = (g2.Dot(way) + 2 * d * g1.Dot(bend)) / slope;
        return s;
    }

    public override double Value(double x) => _law.Value(Station(_guide, _spine, x, out _, out _));

    public override void D1(double x, out double f, out double d)
    {
        double s = Station(_guide, _spine, x, out double s1, out _);
        _law.D1(s, out f, out d);
        d *= s1;
    }

    public override void D2(double x, out double f, out double d, out double d2)
    {
        double s = Station(_guide, _spine, x, out double s1, out double s2);
        _law.D2(s, out f, out d, out d2);
        d2 = d2 * s1 * s1 + d * s2;
        d *= s1;
    }

    public override Continuity Continuity() => _law.Continuity();

    public override int NbIntervals(Continuity s) => 1; // a piece has no breaks inside it

    public override void Intervals(NCollection_Array1<double> t, Continuity s)
    {
        t.SetValue(t.Lower(), _first);
        t.SetValue(t.Lower() + 1, _last);
    }

    public override LawsFunction Trim(double pFirst, double pLast, double tol) => new GuideLaw(_law, _guide, _spine, pFirst, pLast);

    public override void Bounds(out double pFirst, out double pLast)
    {
        pFirst = _first;
        pLast = _last;
    }
}
