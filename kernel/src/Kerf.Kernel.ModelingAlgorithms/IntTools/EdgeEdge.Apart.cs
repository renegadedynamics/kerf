// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Topology.Adaptors;
using Kerf.Geometry;
using static Kerf.Geometry.CurveKind;

namespace Kerf.Engine.Intersection.Tools;

// Kerf: two curves that run beside one another just past the tolerance (decision 95853)
internal partial class EdgeEdge
{
    // The pairs of ranges looked at by boxes alone. Of 245,000 pairs of edges of ordinary parts none asked for more than 512, so all of them are as they were
    private const int ByBoxesAlone = 1_024;

    // From here on any curve is asked, and what keeps just inside the tolerance counts as past it: by a thousandth of it, from twice as many a
    // hundredth, and from four times as many a tenth. Two circles whose distance is the tolerance to the last digits are past it here and within it there
    private const int NearEnough = 4_096;

    // A piece this many tolerances long is short enough to be measured by points along it
    private const double Short = 1_000;

    // What rounding a distance carries for each unit of the coordinates: half a spacing for each of three coordinates of two points, and as much again
    private const double Rounding = 6 * 2.2204460492503131e-16;

    // Pieces this many tolerances apart are joined when they're merged
    private const double Joined = 20;

    // What a construction with a work budget is told: how many pairs this intersection has looked at, every 256 past ByBoxesAlone (decision 95857);
    // null where none runs
    internal static readonly AsyncLocal<Action<int>?> Counted = new();

    // How many pairs of ranges this intersection has looked at
    private int _pairs;

    // How many the last one looked at, for tests
    internal int PairsForTests => _pairs;

    /// <summary>
    /// Whether the curves are further apart on these ranges than the tolerance, once their boxes have been halved this often without saying so. The boxes of
    /// two pieces stand off by the tolerance along each axis, so of two curves side by side at a slant they overlap up to 1.7 times it, however short the
    /// pieces: each was cut down to the tolerance, a hundred million of them to a rim 100 mm long. Here each piece is its chord and how far the curve
    /// strays from it, which is known for a line, a circle and an ellipse, and that falls with the square of the length.
    /// </summary>
    private bool AreApart(double t11, double t12, double t21, double t22)
    {
        if ((_pairs & 255) == 0)
        {
            if (_pairs > ByBoxesAlone)
            {
                Counted.Value?.Invoke(_pairs);
            }
            Cancellation.ThrowIfRequested();
        }
        if (++_pairs <= ByBoxesAlone)
        {
            return false;
        }
        bool any = _pairs > NearEnough;
        if (Strays(_curve1, t11, t12, any, Short * _tol) is not { } off1 || Strays(_curve2, t21, t22, any, Short * _tol) is not { } off2)
        {
            return false;
        }
        double near = Between(_curve1.Value(t11), _curve1.Value(t12), _curve2.Value(t21), _curve2.Value(t22)) - off1 - off2;
        return near > _tol * (_pairs <= NearEnough ? 1 : _pairs <= 2 * NearEnough ? 0.999 : _pairs <= 4 * NearEnough ? 0.99 : 0.9);
    }

    /// <summary>
    /// Joins the pieces found that are one part. Where the curves' distance crosses the tolerance it is the tolerance to its last digits for a while, and a
    /// piece there is dropped or kept by the rounding of the coordinates: a part broke into many, micrometres apart. Two pieces are one where the curves are
    /// nowhere further apart between them than the tolerance and that rounding, by the check that says a whole piece is within it.
    /// </summary>
    private void Rejoin(NCollection_Sequence<ParameterRange> ranges1, NCollection_Sequence<ParameterRange> ranges2)
    {
        if (_pairs <= ByBoxesAlone || ranges1.Length() < 2)
        {
            return;
        }
        (double From1, double To1, double From2, double To2)[] found = [.. Enumerable.Range(1, ranges1.Length()).Select(i =>
            (ranges1.Value(i).First(), ranges1.Value(i).Last(), ranges2.Value(i).First(), ranges2.Value(i).Last())).OrderBy(p => p.Item1)];
        ranges1.Clear();
        ranges2.Clear();
        var (a, b, c, d) = found[0];
        foreach (var (from1, to1, from2, to2) in found.AsSpan(1))
        {
            Cancellation.ThrowIfRequested();
            Point3D here = _curve1.Value(b);
            double within = _tol + Rounding * Math.Max(Math.Abs(here.X), Math.Max(Math.Abs(here.Y), Math.Abs(here.Z)));
            // Between them on the second curve, which may run the other way, and where the two pieces may overlap
            double one = Math.Min(d, to2), other = Math.Max(c, from2), low = Math.Min(one, other), high = Math.Max(one, other);
            if (from1 > b && high > low && Beside(b, from1, low, high) && CheckCoincidence(b, from1, low, high, within, _res1) == 0)
            {
                (b, c, d) = (Math.Max(b, to1), Math.Min(c, from2), Math.Max(d, to2));
                continue;
            }
            Add();
            (a, b, c, d) = (from1, to1, from2, to2);
        }
        Add();

        void Add()
        {
            ranges1.Append(new ParameterRange(a, b));
            ranges2.Append(new ParameterRange(c, d));
        }
    }

    // Whether the way between two pieces on the second curve is the way between them on the first, and not the rest of a closed curve, round its seam
    private bool Beside(double t11, double t12, double t21, double t22) =>
        _curve1.Value((t11 + t12) / 2).DistanceTo(_curve2.Value((t21 + t22) / 2)) <= _curve1.Value(t11).DistanceTo(_curve1.Value(t12)) + Joined * _tol;

    // The furthest a curve comes from its chord on a range; null where it isn't known. any: worked out from points along it, twice the most found
    private static double? Strays(EdgeCurveAdaptor curve, double t1, double t2, bool any, double shortest)
    {
        switch (curve.GetType())
        {
            case Line:
                return 0;
            case Circle when t2 - t1 < 1:
                return Sagitta(curve.Circle().Radius);
            case Ellipse when t2 - t1 < 1:
                return Sagitta(curve.Ellipse().MajorRadius);
            default:
                break;
        }
        if (!any)
        {
            return null;
        }
        // On a piece too short for a curve to do more between the points than twice what it does at them: another's shape has no such detail
        Point3D a = curve.Value(t1), b = curve.Value(t2);
        if (a.DistanceTo(b) > shortest)
        {
            return null;
        }
        double most = 0;
        const int points = 8;
        for (int i = 1; i < points; i++)
        {
            most = Math.Max(most, ToSegment(curve.Value(t1 + (t2 - t1) * i / points), a, b));
        }
        return 2 * most;

        // 1 - cos, without the loss of digits
        double Sagitta(double radius) => Math.Sin((t2 - t1) / 4) is var s ? 2 * radius * s * s : 0;
    }

    // The least distance between two segments: at an end of one, or where the two lines pass one another
    private static double Between(in Point3D a, in Point3D b, in Point3D c, in Point3D d)
    {
        double least = Math.Min(Math.Min(ToSegment(a, c, d), ToSegment(b, c, d)), Math.Min(ToSegment(c, a, b), ToSegment(d, a, b)));
        Vector3D u = b - a, v = d - c, across = u.Cross(v), w = c - a;
        double size = across.Magnitude;
        if (size <= 1e-12 * u.Magnitude * v.Magnitude)
        {
            return least;
        }
        double square = size * size, s = w.Cross(v).Dot(across) / square, t = w.Cross(u).Dot(across) / square;
        return s is >= -0.01 and <= 1.01 && t is >= -0.01 and <= 1.01 ? Math.Min(least, Math.Abs(w.Dot(across)) / size) : least;
    }

    private static double ToSegment(in Point3D p, in Point3D a, in Point3D b)
    {
        Vector3D way = b - a, from = p - a;
        double square = way.MagnitudeSquared;
        return (from - way * (square > 0 ? Math.Clamp(from.Dot(way) / square, 0, 1) : 0)).Magnitude;
    }
}
