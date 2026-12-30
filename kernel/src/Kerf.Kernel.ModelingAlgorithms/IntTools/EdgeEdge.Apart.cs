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
