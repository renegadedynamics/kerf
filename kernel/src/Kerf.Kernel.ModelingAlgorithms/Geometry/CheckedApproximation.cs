// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Engine;
using Kerf.Engine.Geometry.Adaptors;
using Kerf.Engine.Geometry.Conversion;

namespace Kerf.Geometry;

/// <summary>
/// A curve approximated with a B-spline (OCCT's <c>GeomConvert_ApproxCurve</c>) and checked against it densely, piece by
/// piece where the whole won't come within the tolerance: what <see cref="GeometryOperations.ToBSpline(Curve3D, ConversionOptions?)"/>
/// returns, so an approximation further off than asked is a failure, never a result.
/// </summary>
/// <remarks>
/// OCCT's approximation reports whether it reached its tolerance (<c>IsDone</c>) apart from whether it has a result
/// (<c>HasResult</c>), and the conversion returned any result. Of the bumped circle of radius 50 (one B-spline of 31 spans)
/// offset by 0.7, it returned a curve 0.2 mm off, and 4.7 mm for the sharper bump of 63 spans, when asked for 1e-7: it
/// ran out of its 100 segments. Approximated span by span, each within 1e-7, the same offsets are right.
/// </remarks>
internal static class CheckedApproximation
{
    // Points checked between each two breaks of the curve's or the approximation's spans, besides the breaks
    private const int PointsEachSpan = 8;
    // How many times each of the curve's own pieces may be halved before the conversion gives up
    private const int MostHalvings = 4;
    // The most pieces the curve is approximated in, which bounds the cost of a curve that can't be approximated at all
    private const int MostPieces = 1024;

    /// <summary>
    /// <paramref name="curve"/>, bounded, approximated within <paramref name="options"/>: the whole of it if that comes within
    /// the tolerance, else its pieces joined, else <see cref="GeometryOperations.ConversionInexact"/>.
    /// </summary>
    public static Result<BSplineCurve3D> Of(Curve3D curve, ConversionOptions options)
    {
        var tolerance = options.Tolerance;
        var (first, last) = (curve.Range.Min, curve.Range.Max);
        var breaks = Breaks(curve, first, last);
        var whole = Fit(curve, first, last, options);
        var largest = whole is { } fit ? Deviation(curve, fit, breaks) : double.PositiveInfinity;
        if (whole is { } accepted && largest <= tolerance)
        {
            accepted.Freeze();
            return accepted;
        }

        // Piece by piece: between the curve's own breaks of continuity, each halved while it isn't within the tolerance
        var pieces = new List<BSplineCurve3D>();
        var pending = new Stack<(double A, double B, int Halvings)>();
        for (int k = breaks.Count - 2; k >= 0; k--)
            pending.Push((breaks[k], breaks[k + 1], 0));
        double worst = 0;
        while (pending.Count > 0)
        {
            var (a, b, halvings) = pending.Pop();
            var piece = Fit(curve, a, b, options);
            var off = piece is { } p ? Deviation(curve, p, Breaks(curve, a, b)) : double.PositiveInfinity;
            if (piece is { } good && off <= tolerance)
            {
                pieces.Add(good);
                continue;
            }
            if (halvings >= MostHalvings || pieces.Count + pending.Count + 2 > MostPieces)
            {
                worst = Math.Max(worst, off);
                // The rest are tried no further: the conversion has failed
                pending.Clear();
                break;
            }
            var middle = (a + b) / 2;
            pending.Push((middle, b, halvings + 1));
            pending.Push((a, middle, halvings + 1));
        }
        if (worst == 0 && pieces.Count > 0 && Join(pieces, options) is { } joined)
        {
            var joinedOff = Deviation(curve, joined, breaks);
            if (joinedOff <= tolerance)
            {
                joined.Freeze();
                return joined;
            }
            worst = joinedOff;
        }
        var found = Math.Min(largest, worst == 0 ? double.PositiveInfinity : worst);
        var words = double.IsFinite(found)
            ? string.Create(CultureInfo.InvariantCulture, $"The curve couldn't be approximated within {options.Tolerance}: the nearest approximation found strays {found:G3} from it, even approximated piece by piece.")
            : string.Create(CultureInfo.InvariantCulture, $"The curve couldn't be approximated within {options.Tolerance}: no approximation of it was made, even piece by piece.");
        var error = Diagnostic.Error(GeometryOperations.ConversionInexact, words).WithValue("tolerance", options.Tolerance);
        if (double.IsFinite(found))
            error = error.WithValue("largest", found);
        return Result<BSplineCurve3D>.Failure(error);
    }

    /// <summary>
    /// The largest distance found between <paramref name="curve"/> and <paramref name="fit"/> at the same parameter, checked
    /// as an approximation is here (decision 11303: for a routine that keeps one past its tolerance, to say how far).
    /// </summary>
    internal static double Strays(Curve3D curve, BSplineCurve3D fit) => Deviation(curve, fit, Breaks(curve, curve.Range.Min, curve.Range.Max));

    // The curve between a and b approximated, unfrozen, or null where OCCT's approximation made nothing. Whether it is
    // within the tolerance is the dense check's to say, not OCCT's own estimate (IsDone), which is made at other points:
    // a piece the check finds within is kept, so a failure never names a nearest approximation inside the tolerance
    private static BSplineCurve3D? Fit(Curve3D curve, double a, double b, ConversionOptions options)
    {
        Curve3D piece = a == curve.Range.Min && b == curve.Range.Max ? curve : new TrimmedCurve3D(curve, a, b);
        var approx = new ApproxCurve(piece, options.Tolerance, options.Continuity, options.MaxSegments, options.MaxDegree);
        return approx.HasResult ? approx.InternalCurve() : null;
    }

    // Where the curve's continuity breaks between a and b (its own spans, as the approximation's continuity needs them),
    // a and b included
    private static List<double> Breaks(Curve3D curve, double a, double b)
    {
        var adaptor = new CurveAdaptor(curve, a, b);
        var count = adaptor.NbIntervals(Continuity.C2);
        var cuts = new NCollection_Array1<double>(1, count + 1);
        adaptor.Intervals(cuts, Continuity.C2);
        var breaks = new List<double> { a };
        for (int i = 2; i <= count; i++)
            if (cuts[i] > breaks[^1] && cuts[i] < b)
                breaks.Add(cuts[i]);
        breaks.Add(b);
        return breaks;
    }

    // The largest distance between the curve and its approximation at the same parameter, at the ends of the curve's
    // spans and of the approximation's, and at points spread between each two
    private static double Deviation(Curve3D curve, BSplineCurve3D fit, List<double> breaks)
    {
        var (a, b) = (fit.Range.Min, fit.Range.Max);
        var cuts = new SortedSet<double>(breaks.Where(t => t >= a && t <= b));
        foreach (var knot in fit.Knots)
            cuts.Add(knot);
        double largest = 0;
        double? previous = null;
        foreach (var cut in cuts)
        {
            largest = Math.Max(largest, curve.Evaluate(cut).DistanceTo(fit.Evaluate(cut)));
            if (previous is { } p)
                for (int k = 1; k <= PointsEachSpan; k++)
                {
                    var t = p + (cut - p) * k / (PointsEachSpan + 1);
                    largest = Math.Max(largest, curve.Evaluate(t).DistanceTo(fit.Evaluate(t)));
                }
            previous = cut;
        }
        return largest;
    }

    // The pieces, in order end to end, as one B-spline of the highest of their degrees, its parameter theirs. At each join
    // the two meet at the curve's point (each piece's end is fitted to it), so a join is first a knot of full multiplicity
    // with one pole, the two ends' mean; it is then made as smooth as the options' continuity where the curve allows
    // (each piece matches the curve's derivatives at its ends up to that order), and left less smooth where it doesn't
    private static BSplineCurve3D? Join(List<BSplineCurve3D> pieces, ConversionOptions options)
    {
        if (pieces.Any(p => p.IsRational))
            return null;
        var degree = pieces.Max(p => p.Degree);
        var poles = new List<Point3D>();
        var knots = new List<double>();
        var mults = new List<int>();
        var joins = new List<int>();
        foreach (var given in pieces)
        {
            var piece = given.Degree < degree ? given.DegreeIncreased(degree) : given;
            var (piecePoles, pieceKnots, pieceMults) = (piece.Poles, piece.Knots, piece.Multiplicities);
            if (poles.Count == 0)
            {
                poles.AddRange(piecePoles);
                knots.AddRange(pieceKnots);
                mults.AddRange(pieceMults);
                continue;
            }
            var (end, start) = (poles[^1], piecePoles[0]);
            poles[^1] = new Point3D((end.X + start.X) / 2, (end.Y + start.Y) / 2, (end.Z + start.Z) / 2);
            poles.AddRange(piecePoles.Skip(1));
            mults[^1] = degree;
            joins.Add(knots.Count);
            knots.AddRange(pieceKnots.Skip(1));
            mults.AddRange(pieceMults.Skip(1));
        }
        var joined = new BSplineCurve3D(Array1(poles), Array1(knots), Array1(mults), degree);
        var order = options.Continuity switch
        {
            Continuity.C0 or Continuity.G1 => 0,
            Continuity.C1 or Continuity.G2 => 1,
            Continuity.C2 => 2,
            Continuity.C3 => 3,
            _ => degree,
        };
        var smooth = Math.Max(1, degree - order);
        // Each join smoothed only so far as moves the curve by a hundredth of the tolerance
        foreach (var index in joins)
            for (int m = smooth; m < degree; m++)
                if (joined.RemoveKnot(index, m, options.Tolerance / 100))
                    break;
        return joined;
    }

    private static NCollection_Array1<T> Array1<T>(List<T> values)
    {
        var array = new NCollection_Array1<T>(1, values.Count);
        for (int i = 0; i < values.Count; i++)
            array[i + 1] = values[i];
        return array;
    }
}
