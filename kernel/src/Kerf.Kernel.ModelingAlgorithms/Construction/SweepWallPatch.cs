// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Construction;

/// <summary>
/// Kerf (decision 83205): a Bezier piece of what a sweep carries, across the outline by along the spine, in the plane the
/// outline lies in. At every place along the spine its points lie among its rows' own there, each row a curve along the spine
/// with its poles, so a line between two pieces' poles, column by column, parts the two all along (<see cref="Apart"/>).
/// </summary>
internal sealed class SweepWallPatch
{
    private readonly int _rows, _columns;

    // Across by along, row after row; times the weights where it is rational
    private readonly double[] _hx, _hy;
    private readonly double[]? _w;

    // The poles themselves
    private readonly double[] _x, _y;
    private (SweepWallPatch, SweepWallPatch)? _across, _along;

    public SweepWallPatch(int rows, int columns, double[] hx, double[] hy, double[]? w, double from, double to)
    {
        (_rows, _columns, _hx, _hy, _w, From, To) = (rows, columns, hx, hy, w, from, to);
        (_x, _y) = (hx, hy);
        if (w is not null)
        {
            (_x, _y) = (new double[hx.Length], new double[hx.Length]);
            for (int i = 0; i < w.Length; i++)
            {
                if (!(w[i] > 0))
                {
                    // Without a sign to its weights a piece isn't within its poles
                    Slack = double.PositiveInfinity;
                    return;
                }

                (_x[i], _y[i]) = (hx[i] / w[i], hy[i] / w[i]);
            }

            // A row whose weights change along the spine strays from the row without them by as much as they differ, times
            // the reach of its poles
            for (int i = 0; i < rows; i++)
            {
                double low = double.PositiveInfinity, high = 0, reach = 0;
                for (int k = 0; k < columns; k++)
                {
                    int at = i * columns + k;
                    (low, high) = (Math.Min(low, w[at]), Math.Max(high, w[at]));
                    reach = Math.Max(reach, Length(_x[at] - _x[i * columns], _y[at] - _y[i * columns]));
                }

                Slack = Math.Max(Slack, (high / low - 1) * reach);
            }
        }

        (Left, Right, Low, High) = (double.PositiveInfinity, double.NegativeInfinity, double.PositiveInfinity, double.NegativeInfinity);
        for (int i = 0; i < _x.Length; i++)
        {
            (Left, Right, Low, High) = (Math.Min(Left, _x[i]), Math.Max(Right, _x[i]), Math.Min(Low, _y[i]), Math.Max(High, _y[i]));
        }
    }

    public int Columns => _columns;

    public int Poles => _x.Length;

    public double From { get; }

    public double To { get; }

    public double Left { get; }

    public double Right { get; }

    public double Low { get; }

    public double High { get; }

    /// <summary>How far a row may stray from its poles' own curve; infinite where the piece isn't bounded by its poles.</summary>
    public double Slack { get; }

    /// <summary>Whether its weights, if any, are the same all along.</summary>
    public bool Steady => Slack == 0;

    /// <summary>How fast its poles move along the spine, at most.</summary>
    public double Speed
    {
        get
        {
            double most = 0;
            for (int i = 0; i < _rows; i++)
            {
                for (int k = 1; k < _columns; k++)
                {
                    int at = i * _columns + k;
                    most = Math.Max(most, Length(_x[at] - _x[at - 1], _y[at] - _y[at - 1]));
                }
            }

            return To > From ? most * (_columns - 1) / (To - From) : 0;
        }
    }

    /// <summary>The distance between two boxes, over all the stretch.</summary>
    public double Clear(SweepWallPatch other) =>
        Length(Math.Max(0, Math.Max(other.Left - Right, Left - other.Right)), Math.Max(0, Math.Max(other.Low - High, Low - other.High))) - Slack - other.Slack;

    public (SweepWallPatch First, SweepWallPatch Second) Across => _across ??= Halved(true);

    public (SweepWallPatch First, SweepWallPatch Second) Along => _along ??= Halved(false);

    /// <summary>Its first point across at its start or its end along the spine.</summary>
    public (double X, double Y) Corner(bool end) => (_x[end ? _columns - 1 : 0], _y[end ? _columns - 1 : 0]);

    /// <summary>How far the outline at its start or end strays from the line between its two ends there.</summary>
    public double Bulge(bool end)
    {
        int k = end ? _columns - 1 : 0, last = (_rows - 1) * _columns + k;
        double most = 0;
        for (int i = 1; i + 1 < _rows; i++)
        {
            int at = i * _columns + k;
            most = Math.Max(most, ToSegment(_x[at], _y[at], _x[k], _y[k], _x[last], _y[last]).Distance);
        }

        return most;
    }

    /// <summary>
    /// The piece along a stretch of its own, or past its ends, where its curves run on as they are.
    /// </summary>
    public SweepWallPatch Restricted(double from, double to)
    {
        if (from == From && to == To)
        {
            return this;
        }

        double a = (from - From) / (To - From), b = (to - From) / (To - From);
        double[] On(double[] poles)
        {
            // The poles of the stretch from a to b are the blossom at a, k times, and b
            int columns = from == to ? 1 : _columns, n = _columns - 1;
            var made = new double[_rows * columns];
            Span<double> work = stackalloc double[_columns];
            for (int i = 0; i < _rows; i++)
            {
                for (int k = 0; k < columns; k++)
                {
                    poles.AsSpan(i * _columns, _columns).CopyTo(work);
                    for (int step = 0; step < n; step++)
                    {
                        double t = step < k ? b : a;
                        for (int j = 0; j < n - step; j++)
                        {
                            work[j] = (1 - t) * work[j] + t * work[j + 1];
                        }
                    }

                    made[i * columns + k] = work[0];
                }
            }

            return made;
        }

        return new SweepWallPatch(_rows, from == to ? 1 : _columns, On(_hx), On(_hy), _w is null ? null : On(_w), from, to);
    }

    /// <summary>The same piece with more poles along the spine, <paramref name="columns"/>, if it has fewer and changes.</summary>
    public SweepWallPatch Raised(int columns)
    {
        if (_columns == 1 || _columns >= columns)
        {
            return this;
        }

        int n = _columns;
        double[] Up(double[] poles)
        {
            var made = new double[_rows * (n + 1)];
            for (int i = 0; i < _rows; i++)
            {
                for (int k = 0; k <= n; k++)
                {
                    double t = (double)k / n;
                    made[i * (n + 1) + k] = (k > 0 ? t * poles[i * n + k - 1] : 0) + (k < n ? (1 - t) * poles[i * n + k] : 0);
                }
            }

            return made;
        }

        return new SweepWallPatch(_rows, n + 1, Up(_hx), Up(_hy), _w is null ? null : Up(_w), From, To).Raised(columns);
    }

    /// <summary>
    /// The outline at one end of the stretch carried straight on past it, by <paramref name="length"/>, as a mitered corner
    /// carries the sweep on; null where its weights change.
    /// </summary>
    public SweepWallPatch? CarriedOn(bool end, double length)
    {
        if (!Steady)
        {
            return null;
        }

        var (x, y) = (new double[2 * _rows], new double[2 * _rows]);
        double[]? w = _w is null ? null : new double[2 * _rows];
        int k = end ? _columns - 1 : 0, beside = _columns == 1 ? k : end ? k - 1 : 1;
        double steps = _columns == 1 ? 0 : (_columns - 1) * length / (To - From);
        for (int i = 0; i < _rows; i++)
        {
            int at = i * _columns + k, by = i * _columns + beside;
            double weight = _w?[at] ?? 1;
            (x[2 * i], y[2 * i]) = (weight * _x[at], weight * _y[at]);
            (x[2 * i + 1], y[2 * i + 1]) = (weight * (_x[at] + steps * (_x[at] - _x[by])), weight * (_y[at] + steps * (_y[at] - _y[by])));
            if (w is not null)
            {
                w[2 * i] = w[2 * i + 1] = weight;
            }
        }

        double v = end ? To : From;
        return new SweepWallPatch(_rows, 2, x, y, w, v, end ? v + length : v - length);
    }

    /// <summary>
    /// How far apart two pieces are proved to be over the stretch they share, at every place along it: 0 or less where they
    /// aren't. Also the nearest they were found, and where; and which to halve to prove more: this one, the other, or the stretch.
    /// </summary>
    public (double Proved, double Found, double At, Halve Next) Apart(SweepWallPatch other, double enough)
    {
        double slack = Slack + other.Slack;
        if (double.IsInfinity(slack))
        {
            return (double.NegativeInfinity, double.PositiveInfinity, From, Halve.Stretch);
        }

        bool moves = _columns > 1 || other._columns > 1;
        var (dx, dy, gap) = Nearest(other, false);
        double found = gap + Bulge(false) + other.Bulge(false), at = From;
        var best = Along(dx, dy, gap);
        if (moves)
        {
            var (ex, ey, late) = Nearest(other, true);
            double there = late + Bulge(true) + other.Bulge(true);
            if (there < found)
            {
                (found, at) = (there, To);
            }

            if (best.Proved < enough && Along(ex, ey, late) is var second && second.Proved > best.Proved)
            {
                best = second;
            }
        }

        // The ends of the pieces are points of the outlines themselves
        for (int side = 0; side < (moves ? 2 : 1); side++)
        {
            for (int i = 0; i < 2; i++)
            {
                for (int j = 0; j < 2; j++)
                {
                    int p = i * (_rows - 1) * _columns + side * (_columns - 1), q = j * (other._rows - 1) * other._columns + side * (other._columns - 1);
                    double d = Length(_x[p] - other._x[q], _y[p] - other._y[q]);
                    if (d < found)
                    {
                        (found, at) = (d, side == 0 ? From : To);
                    }
                }
            }
        }

        return (best.Proved, found, at, best.Next);

        (double Proved, Halve Next) Along(double nx, double ny, double length)
        {
            double mine = 0, others = 0, least = double.PositiveInfinity, most = double.NegativeInfinity;
            bool crossing = !(length > 0);
            if (crossing)
            {
                // No line between them: the longest is halved
                double motion = 0;
                int n = Math.Max(_columns, other._columns);
                for (int i = 0; i < 4; i++)
                {
                    int p = (i & 1) * (_rows - 1) * _columns, q = (i >> 1) * (other._rows - 1) * other._columns;
                    motion = Math.Max(motion, Length(_x[p + _columns - 1] - _x[p] - other._x[q + other._columns - 1] + other._x[q],
                                                     _y[p + _columns - 1] - _y[p] - other._y[q + other._columns - 1] + other._y[q]));
                }

                (mine, others) = (Extent(), other.Extent());
                return (double.NegativeInfinity, n > 1 && motion > Math.Max(mine, others) ? Halve.Stretch : mine >= others ? Halve.This : Halve.Other);
            }

            (nx, ny) = (nx / length, ny / length);
            int columns = Math.Max(_columns, other._columns);
            for (int k = 0; k < columns; k++)
            {
                var (low, high) = Reach(nx, ny, Math.Min(k, _columns - 1));
                var (down, up) = other.Reach(nx, ny, Math.Min(k, other._columns - 1));
                double between = low - up;
                (least, most) = (Math.Min(least, between), Math.Max(most, between));
                (mine, others) = (Math.Max(mine, high - low), Math.Max(others, up - down));
            }

            double moved = most - least + slack;
            if (!(Math.Max(moved, Math.Max(mine, others)) > 1e-3 * length))
            {
                // Square to the line between them all are thin: the longest is halved
                (mine, others) = (Extent(), other.Extent());
            }

            return (least - slack, moved > Math.Max(mine, others) ? Halve.Stretch : mine >= others ? Halve.This : Halve.Other);
        }
    }

    public enum Halve
    {
        This,
        Other,
        Stretch,
    }

    private double Extent() => Length(Right - Left, High - Low);

    private (double Low, double High) Reach(double nx, double ny, int k)
    {
        double low = double.PositiveInfinity, high = double.NegativeInfinity;
        for (int at = k; at < _x.Length; at += _columns)
        {
            double d = nx * _x[at] + ny * _y[at];
            (low, high) = (Math.Min(low, d), Math.Max(high, d));
        }

        return (low, high);
    }

    // The shortest way from the other's line between its ends to this one's, at the start or the end; nothing where they cross
    private (double X, double Y, double Distance) Nearest(SweepWallPatch other, bool end)
    {
        int k = end ? _columns - 1 : 0, l = end ? other._columns - 1 : 0;
        int m = (_rows - 1) * _columns + k, n = (other._rows - 1) * other._columns + l;
        var (ax, ay, bx, by) = (_x[k], _y[k], _x[m], _y[m]);
        var (cx, cy, dx, dy) = (other._x[l], other._y[l], other._x[n], other._y[n]);
        double abc = Cross(bx - ax, by - ay, cx - ax, cy - ay), abd = Cross(bx - ax, by - ay, dx - ax, dy - ay);
        double cda = Cross(dx - cx, dy - cy, ax - cx, ay - cy), cdb = Cross(dx - cx, dy - cy, bx - cx, by - cy);
        if (((abc > 0 && abd < 0) || (abc < 0 && abd > 0)) && ((cda > 0 && cdb < 0) || (cda < 0 && cdb > 0)))
        {
            return (0, 0, 0);
        }

        var best = ToSegment(ax, ay, cx, cy, dx, dy);
        var next = ToSegment(bx, by, cx, cy, dx, dy);
        best = next.Distance < best.Distance ? next : best;
        next = ToSegment(cx, cy, ax, ay, bx, by);
        best = next.Distance < best.Distance ? (-next.X, -next.Y, next.Distance) : best;
        next = ToSegment(dx, dy, ax, ay, bx, by);
        return next.Distance < best.Distance ? (-next.X, -next.Y, next.Distance) : best;
    }

    // From the segment's nearest point to the point
    internal static (double X, double Y, double Distance) ToSegment(double x, double y, double ax, double ay, double bx, double by)
    {
        double dx = bx - ax, dy = by - ay, square = dx * dx + dy * dy;
        double t = square > 0 ? Math.Clamp(((x - ax) * dx + (y - ay) * dy) / square, 0, 1) : 0;
        double ox = x - ax - t * dx, oy = y - ay - t * dy;
        return (ox, oy, Length(ox, oy));
    }

    private static double Cross(double ax, double ay, double bx, double by) => ax * by - ay * bx;

    private static double Length(double x, double y) => Math.Sqrt(x * x + y * y);

    private (SweepWallPatch, SweepWallPatch) Halved(bool across)
    {
        // Half and half again, from either end
        int lines = across ? _columns : _rows, n = across ? _rows : _columns, step = across ? _columns : 1, line = across ? 1 : _columns;
        (double[], double[]) Half(double[] poles)
        {
            var (first, second) = (new double[poles.Length], (double[])poles.Clone());
            for (int j = 0; j < lines; j++)
            {
                int start = j * line;
                for (int i = 0; i < n; i++)
                {
                    first[start + i * step] = second[start];
                    for (int k = 0; k + 1 < n - i; k++)
                    {
                        second[start + k * step] = (second[start + k * step] + second[start + (k + 1) * step]) / 2;
                    }
                }
            }

            return (first, second);
        }

        var (x, y) = (Half(_hx), Half(_hy));
        (double[], double[])? w = _w is null ? null : Half(_w);
        double middle = across ? To : (From + To) / 2;
        return (new SweepWallPatch(_rows, _columns, x.Item1, y.Item1, w?.Item1, From, middle),
                new SweepWallPatch(_rows, _columns, x.Item2, y.Item2, w?.Item2, across ? From : middle, To));
    }

    /// <summary>The pieces of a surface over each of its spans along the spine, with the plane its outlines lie in.</summary>
    internal static SweepWallTrack? Pieces(BSplineSurface given)
    {
        var surface = (BSplineSurface)given.Copy();
        surface.ParameterBounds(out double u1, out double u2, out double v1, out double v2);
        surface.Segment(u1, u2, v1, v2);
        surface.IncreaseUMultiplicity(surface.FirstUKnotIndex(), surface.LastUKnotIndex(), surface.UDegree);
        surface.IncreaseVMultiplicity(surface.FirstVKnotIndex(), surface.LastVKnotIndex(), surface.VDegree);
        var (poles, p, q) = (surface.ControlPoints, surface.UDegree, surface.VDegree);
        var (rows, columns) = (surface.UControlPointCount, surface.VControlPointCount);
        Grid<double>? weights = surface.IsURational || surface.IsVRational ? surface.Weights : null;
        var first = new Vector3D(Point3D.Origin, poles[0, 0]);
        Vector3D normal = default;
        for (int i = 1; i + 1 < rows; i++)
        {
            normal += new Vector3D(poles[0, 0], poles[i, 0]).Cross(new Vector3D(poles[0, 0], poles[i + 1, 0]));
        }

        if (!(normal.Magnitude > 0))
        {
            return null;
        }

        normal = normal.Normalized();
        normal = normal.Z < 0 || (normal.Z == 0 && (normal.X < 0 || (normal.X == 0 && normal.Y < 0))) ? -normal : normal;
        if (normal.X * normal.X + normal.Y * normal.Y < 1e-24)
        {
            normal = new Vector3D(0, 0, 1);
        }

        Vector3D x = Math.Abs(normal.X) < 0.9 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0);
        x = (x - normal * x.Dot(normal)).Normalized();
        Vector3D y = normal.Cross(x);
        double level = first.Dot(normal), off = 0, extent = 0;
        foreach (Point3D pole in poles.Values.Span)
        {
            var at = new Vector3D(Point3D.Origin, pole);
            off = Math.Max(off, Math.Abs(at.Dot(normal) - level));
            extent = Math.Max(extent, at.Magnitude);
        }

        double[] knots = [.. surface.VKnots];
        var pieces = new SweepWallPatch[knots.Length - 1][];
        for (int j = 0; j < pieces.Length; j++)
        {
            pieces[j] = new SweepWallPatch[(rows - 1) / p];
            for (int i = 0; i < pieces[j].Length; i++)
            {
                int size = (p + 1) * (q + 1);
                var (hx, hy, w) = (new double[size], new double[size], weights is null ? null : new double[size]);
                for (int r = 0; r <= p; r++)
                {
                    for (int c = 0; c <= q; c++)
                    {
                        var at = new Vector3D(Point3D.Origin, poles[i * p + r, j * q + c]);
                        double weight = weights?[i * p + r, j * q + c] ?? 1;
                        int k = r * (q + 1) + c;
                        (hx[k], hy[k]) = (weight * at.Dot(x), weight * at.Dot(y));
                        if (w is not null)
                        {
                            w[k] = weight;
                        }
                    }
                }

                pieces[j][i] = new SweepWallPatch(p + 1, q + 1, hx, hy, w, knots[j], knots[j + 1]);
            }
        }

        return new SweepWallTrack(pieces, knots, normal, x, y, level, off, extent);
    }
}
