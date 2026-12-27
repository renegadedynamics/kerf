// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Engine.Construction.Laws;

/// <summary>
/// A law given over its own range, read over a fillet spine's: the law itself, with nothing sampled (Kerf's own; lane
/// VRF). The law's range [a, b] is laid on the spine's abscissae [w0, w1] (w1 below w0 runs it backwards).
/// </summary>
/// <remarks>
/// <para>Past the spine's ends, where ChFi3d carries a contour on to cut it, the law goes on along its end slope, as
/// SolidCore's does, down to nothing where it shrinks and no further, so a radius never turns negative; a law that ends at
/// nothing stays at nothing. So the law is C1 across an end, and C0 where it reaches nothing with a slope. On a closed spine
/// the law is read round and round.</para>
/// <para>Nothing is read as a radius so small that it is nothing in any part (1e-14 of the law's greatest), so that a section
/// there still has a circle to make its weights from.</para>
/// <para>Within a hair of either end of the range it is trimmed to, it is read just inside the range, so a piece that
/// ends on one of the law's own breaks takes that side's values (the nudge is 1e-12 of the range: a radius moves by
/// that much of its slope).</para>
/// </remarks>
internal sealed class SpineLaw : LawsFunction
{
    private readonly LawsFunction _inner;
    private readonly double _a;
    private readonly double _b;
    private readonly double _w0;
    private readonly double _k;
    private readonly bool _periodic;
    private readonly double _first;
    private readonly double _last;
    private readonly double _nothing;

    /// <summary>The law <paramref name="inner"/> on [<paramref name="a"/>, <paramref name="b"/>] laid on the abscissae
    /// [<paramref name="w0"/>, <paramref name="w1"/>], read over [<paramref name="first"/>, <paramref name="last"/>].</summary>
    public SpineLaw(LawsFunction inner, double a, double b, double w0, double w1, bool periodic, double first, double last)
    {
        _inner = inner;
        _a = a;
        _b = b;
        _w0 = w0;
        _k = (b - a) / (w1 - w0);
        _periodic = periodic;
        _first = first;
        _last = last;
        double greatest = 0;
        for (int i = 0; i <= 32; i++)
        {
            greatest = Math.Max(greatest, inner.Value(a + (b - a) * i / 32));
        }
        _nothing = 1e-14 * greatest;
    }

    private SpineLaw(SpineLaw other, double first, double last)
    {
        _inner = other._inner;
        _a = other._a;
        _b = other._b;
        _w0 = other._w0;
        _k = other._k;
        _periodic = other._periodic;
        _nothing = other._nothing;
        _first = first;
        _last = last;
    }

    /// <summary>The law cut where it isn't of class C3, each piece reading its own side of a cut, as a composite law tells the
    /// two sides of a corner apart.</summary>
    public IEnumerable<SpineLaw> Pieces()
    {
        double from = _first;
        foreach (double at in Cuts())
        {
            yield return new SpineLaw(this, from, at);
            from = at;
        }
        yield return new SpineLaw(this, from, _last);
    }

    /// <summary>The abscissae inside its range where the law isn't of class C3, in order.</summary>
    public IReadOnlyList<double> Cuts() => Breaks(global::Kerf.Geometry.Continuity.C3);

    /// <summary>The abscissae inside its range where its slope jumps, in order.</summary>
    public IReadOnlyList<double> Corners() => Breaks(global::Kerf.Geometry.Continuity.C1);

    /// <summary>The law read over part of its range, on that part's side of its ends.</summary>
    public SpineLaw Piece(double first, double last) => new(this, first, last);

    /// <summary>The radius that stands for none.</summary>
    public double Nothing => _nothing;

    // The law's parameter at the abscissa w, an end of the range read just inside it
    private double Parameter(double w)
    {
        double span = _last - _first;
        if (span > 0)
        {
            double hair = 1e-12 * span;
            if (Math.Abs(w - _first) <= hair)
            {
                w = _first + hair;
            }
            else if (Math.Abs(w - _last) <= hair)
            {
                w = _last - hair;
            }
        }
        double t = _a + (w - _w0) * _k;
        if (_periodic)
        {
            double period = _b - _a;
            t = _a + (t - _a) - Math.Floor((t - _a) / period) * period;
            if (t >= _b)
            {
                t = _a;
            }
        }
        return t;
    }

    private void Evaluate(double w, out double f, out double d, out double d2)
    {
        double t = Parameter(w);
        if (t >= _a && t <= _b)
        {
            _inner.D2(t, out f, out d, out d2);
        }
        else
        {
            // Past an end: the value and slope there, read from inside
            bool low = t < _a;
            double end = low ? _a : _b, x = t - end;
            _inner.D2(end, out double r0, out double m, out d2);
            f = r0 + m * x;
            d = m;
            double middle = _a + ((_first + _last) / 2 - _w0) * _k;
            if (Math.Abs(x) <= 1e-9 * (_b - _a) && middle >= _a && middle <= _b)
            {
                // The end itself but for rounding, read by a piece that comes to it from inside
                f = r0;
            }
            else
            {
                d2 = 0;
                if (r0 <= 0 || f <= 0)
                {
                    f = d = 0;
                }
            }
        }
        f = Math.Max(f, _nothing);
        d *= _k;
        d2 *= _k * _k;
    }

    public override double Value(double x)
    {
        Evaluate(x, out double f, out _, out _);
        return f;
    }

    public override void D1(double x, out double f, out double d) => Evaluate(x, out f, out d, out _);

    public override void D2(double x, out double f, out double d, out double d2) => Evaluate(x, out f, out d, out d2);

    public override LawsFunction Trim(double pFirst, double pLast, double tol) => new SpineLaw(this, pFirst, pLast);

    public override void Bounds(out double pFirst, out double pLast)
    {
        pFirst = _first;
        pLast = _last;
    }

    public override Continuity Continuity()
    {
        foreach (Continuity c in (ReadOnlySpan<Continuity>)[global::Kerf.Geometry.Continuity.CN, global::Kerf.Geometry.Continuity.C3,
                     global::Kerf.Geometry.Continuity.C2, global::Kerf.Geometry.Continuity.C1])
        {
            if (Breaks(c).Count == 0)
            {
                return c;
            }
        }
        return global::Kerf.Geometry.Continuity.C0;
    }

    public override int NbIntervals(Continuity s) => Breaks(s).Count + 1;

    public override void Intervals(NCollection_Array1<double> t, Continuity s)
    {
        List<double> breaks = Breaks(s);
        int i = t.Lower();
        t.SetValue(i++, _first);
        foreach (double w in breaks)
        {
            t.SetValue(i++, w);
        }
        t.SetValue(i, _last);
    }

    // The order of derivative a class of continuity holds to
    private static int Order(Continuity s) => s switch
    {
        global::Kerf.Geometry.Continuity.C0 => 0,
        global::Kerf.Geometry.Continuity.G1 or global::Kerf.Geometry.Continuity.C1 => 1,
        global::Kerf.Geometry.Continuity.G2 or global::Kerf.Geometry.Continuity.C2 => 2,
        global::Kerf.Geometry.Continuity.C3 => 3,
        _ => int.MaxValue,
    };

    // The abscissae strictly inside the range where the law isn't of class s, in order
    private List<double> Breaks(Continuity s)
    {
        int order = Order(s);
        var found = new List<double>();
        if (order == 0)
        {
            return found;
        }
        // The law's own, which a spline law doesn't answer for the geometric classes
        Continuity asked = s switch
        {
            global::Kerf.Geometry.Continuity.G1 => global::Kerf.Geometry.Continuity.C1,
            global::Kerf.Geometry.Continuity.G2 => global::Kerf.Geometry.Continuity.C2,
            _ => s,
        };
        var own = new List<double>();
        int count = _inner.NbIntervals(asked);
        if (count > 1)
        {
            NCollection_Array1<double> knots = new(1, count + 1);
            _inner.Intervals(knots, asked);
            for (int i = 2; i <= count; i++)
            {
                if (knots[i] > _a && knots[i] < _b)
                {
                    own.Add(knots[i]);
                }
            }
        }
        double period = _b - _a;
        double hair = 1e-9 * Math.Max(_last - _first, 0);
        void Add(double t)
        {
            double w = _w0 + (t - _a) / _k;
            if (w > _first + hair && w < _last - hair && !found.Exists(v => Math.Abs(v - w) <= hair))
            {
                found.Add(w);
            }
        }
        if (_periodic)
        {
            // Where the law closes: of the class only if its two ends agree to that order
            _inner.D2(_a, out double f0, out double d0, out double s0);
            _inner.D2(_b, out double f1, out double d1, out double s1);
            double size = Math.Max(Math.Abs(f0), Math.Abs(f1)) + 1e-300;
            bool seam = Math.Abs(d0 - d1) * period > 1e-9 * size || (order >= 2 && Math.Abs(s0 - s1) * period * period > 1e-7 * size) || order >= 3;
            double ta = _a + (_first - _w0) * _k, tb = _a + (_last - _w0) * _k;
            int from = (int)Math.Floor((Math.Min(ta, tb) - _a) / period) - 1, to = (int)Math.Ceiling((Math.Max(ta, tb) - _a) / period) + 1;
            for (int turn = from; turn <= to; turn++)
            {
                if (seam)
                {
                    Add(_a + turn * period);
                }
                foreach (double t in own)
                {
                    Add(t + turn * period);
                }
            }
        }
        else
        {
            foreach (double t in own)
            {
                Add(t);
            }
            // The ends, past which the law is carried on: C1 there, and C0 where it reaches nothing with a slope
            foreach (bool low in (ReadOnlySpan<bool>)[true, false])
            {
                double end = low ? _a : _b;
                _inner.D2(end, out double r0, out double m, out double bend);
                // It goes on straight: smooth where it was straight already, at the end and half way to the law's first break
                double inside = 0.5 * (end + (own.Count == 0 ? low ? _b : _a : low ? own.Min() : own.Max()));
                _inner.D2(inside, out _, out _, out double turn);
                bool straight = Math.Max(Math.Abs(bend), Math.Abs(turn)) * (_b - _a) * (_b - _a) <= 1e-9 * (Math.Abs(r0) + Math.Abs(m) * (_b - _a));
                if ((order >= 2 && !straight) || (r0 <= 0 && m != 0))
                {
                    Add(end);
                }
                if (r0 > 0 && (low ? m > 0 : m < 0))
                {
                    Add(end - r0 / m);
                }
            }
        }
        found.Sort();
        return found;
    }
}
