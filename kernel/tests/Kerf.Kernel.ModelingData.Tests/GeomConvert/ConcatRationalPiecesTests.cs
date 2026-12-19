// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry;
using Kerf.Engine.Geometry.Api;
using Kerf.Geometry;

namespace Kerf.Kernel.ModelingData.Tests;

/// <summary>
/// GeomConvert's concatenations of rational pieces whose weights don't meet at the joint are the pieces (decision 96701's
/// search, lane CCR): an ellipse whose weights are scaled by c^i (each quarter reparametrised, the curve the same, end
/// weights 1 and c^8) split at a parameter, made C1 as UnifySameDomain makes each piece (C0BSplineToC1BSplineCurve,
/// Hermit's multipliers where the end weights aren't 1), and joined by ConcatC1, ConcatG1 and CompCurveToBSplineCurve.Add
/// (which scales the next piece's weights to meet the last's). Measured both ways, the pieces on every knot span of the
/// joined curve and the joined curve on every knot span of the pieces, 16 points a span, each peak refined.
/// </summary>
public class ConcatRationalPiecesTests
{
    private static readonly double H = Math.Sqrt(0.5);
    private static readonly double[] CX = [1, 1, 0, -1, -1, -1, 0, 1, 1], CY = [0, 1, 1, 1, 0, -1, -1, -1, 0], CW = [1, H, 1, H, 1, H, 1, H, 1];

    private static BSplineCurve3D Ellipse(double c, double scale)
    {
        var poles = new Point3D[9];
        var w = new double[9];
        for (int i = 0; i < 9; i++)
        {
            poles[i] = new Point3D(4 * scale * CX[i] + 1000 * scale, 2.8 * scale * CY[i], 10 * scale);
            w[i] = CW[i] * Math.Pow(c, i);
        }
        return new BSplineCurve3D(NCollection_Array1<Point3D>.From(poles), NCollection_Array1<double>.From(w),
                                  NCollection_Array1<double>.From([0.0, 1, 2, 3, 4]), NCollection_Array1<int>.From([3, 2, 2, 2, 3]), 2);
    }

    private static double ToCurves(Point3D p, IEnumerable<BSplineCurve3D> curves) => curves.Min(c =>
    {
        var projection = new ProjectPointOnCurve(p, c, c.FirstParameter, c.LastParameter);
        double d = projection.NbPoints() > 0 ? projection.LowerDistance() : double.MaxValue;
        return Math.Min(d, Math.Min(p.DistanceTo(c.StartPoint), p.DistanceTo(c.EndPoint)));
    });

    // The largest distance from a's points to the curves: 16 points on every knot span of a, every peak refined
    private static double Off(BSplineCurve3D a, BSplineCurve3D[] curves)
    {
        double D(double u) => ToCurves(a.Value(u), curves);
        double max = 0;
        for (int k = 1; k < a.KnotCount; k++)
        {
            const int n = 16;
            double k0 = a.Knot(k), k1 = a.Knot(k + 1);
            var us = new double[n + 1];
            var ds = new double[n + 1];
            for (int i = 0; i <= n; i++)
            {
                us[i] = k0 + (k1 - k0) * i / n;
                ds[i] = D(us[i]);
                max = Math.Max(max, ds[i]);
            }
            for (int i = 1; i < n; i++)
            {
                if (ds[i] >= ds[i - 1] && ds[i] >= ds[i + 1])
                {
                    double lo = us[i - 1], hi = us[i + 1];
                    for (int it = 0; it < 60; it++)
                    {
                        double m1 = lo + (hi - lo) * 0.381966, m2 = lo + (hi - lo) * 0.618034;
                        if (D(m1) < D(m2))
                        {
                            lo = m1;
                        }
                        else
                        {
                            hi = m2;
                        }
                    }
                    max = Math.Max(max, D(0.5 * (lo + hi)));
                }
            }
        }
        return max;
    }

    private static BSplineCurve3D[] Pieces(double c, double scale, double split, bool asUnify)
    {
        BSplineCurve3D e = Ellipse(c, scale);
        var pieces = new[]
        {
            global::Kerf.Engine.Geometry.Conversion.GeomConvert.SplitBSplineCurve(e, 0.0, split, 1e-12),
            global::Kerf.Engine.Geometry.Conversion.GeomConvert.SplitBSplineCurve(e, split, 4.0, 1e-12),
        };
        if (asUnify)
        {
            for (int i = 0; i < 2; i++)
            {
                BSplineCurve3D p = global::Kerf.Engine.Geometry.Conversion.GeomConvert.CurveToBSplineCurve(
                    new TrimmedCurve3D(pieces[i], pieces[i].FirstParameter, pieces[i].LastParameter));
                global::Kerf.Engine.Geometry.Conversion.GeomConvert.C0BSplineToC1BSplineCurve(ref p, Precision.Confusion());
                pieces[i] = p;
            }
        }
        return pieces;
    }

    private static void AssertSame(BSplineCurve3D joined, BSplineCurve3D[] pieces, double scale, string what)
    {
        double there = pieces.Max(p => Off(p, [joined])), back = Off(joined, pieces);
        Assert.True(there < 1e-13 * 1000 * scale && back < 1e-13 * 1000 * scale, $"{what}: pieces {there} from the joined curve, it {back} from them");
    }

    // c^8 from 9.7e-4 to 1.0e3, 1 + 8e-12 (near-equal weights) and 1 (a polynomial-like quarter circle); splits in a quarter,
    // at a quarter's knot and near the ends; sizes 1e-3 and 1e3, 1000 sizes from the origin
    public static TheoryData<double, double, double> Cases()
    {
        var data = new TheoryData<double, double, double>();
        foreach (double c in new[] { 0.42, 0.7, 1 + 1e-12, 1.0, 1.15, 2.37 })
        {
            foreach (double split in new[] { 1.3, 2.0, 1e-3, 4 - 1e-3 })
            {
                data.Add(c, split, 1.0);
            }
        }
        data.Add(0.7, 1.3, 1e-3);
        data.Add(0.7, 1.3, 1e3);
        return data;
    }

    // A join either refuses loudly (Hermit's multiplier can't always be made and throws; ConcatC1 leaves pieces apart
    // that its G1 test doesn't join) or is the pieces
    private static void AssertSameOrRefused(Func<IEnumerable<BSplineCurve3D>> join, BSplineCurve3D[] pieces, double scale, string what,
                                            List<string> refused)
    {
        BSplineCurve3D[] joined;
        try
        {
            joined = join().ToArray();
        }
        catch (Exception e) when (e is ConstructionErrorException or KernelArgumentException or DimensionErrorException)
        {
            refused.Add(what);
            return;
        }
        double there = pieces.Max(p => Off(p, joined)), back = joined.Max(j => Off(j, pieces));
        Assert.True(there < 1e-13 * 1000 * scale && back < 1e-13 * 1000 * scale, $"{what}: pieces {there} from the joined curve, it {back} from them");
    }

    [Theory]
    [MemberData(nameof(Cases))]
    public void Rational_pieces_concatenated_are_the_pieces(double c, double split, double scale)
    {
        var refused = new List<string>();
        foreach (bool asUnify in new[] { false, true })
        {
            BSplineCurve3D[] pieces;
            try
            {
                pieces = Pieces(c, scale, split, asUnify);
            }
            catch (Exception e) when (e is ConstructionErrorException or KernelArgumentException or DimensionErrorException)
            {
                refused.Add($"C0BSplineToC1BSplineCurve unify {asUnify}");
                continue;
            }
            string at = $"c {c} split {split} unify {asUnify}";
            AssertSameOrRefused(() =>
            {
                var array = new NCollection_Array1<BSplineCurve3D>(0, 1);
                array[0] = pieces[0];
                array[1] = pieces[1];
                bool closed = false;
                global::Kerf.Engine.Geometry.Conversion.GeomConvert.ConcatC1(array, NCollection_Array1<double>.From([1e-7], 0), out _,
                    out NCollection_HArray1<BSplineCurve3D> c1, ref closed, Precision.Confusion());
                return Enumerable.Range(c1.Lower(), c1.Length()).Select(i => c1[i]);
            }, pieces, scale, $"ConcatC1 {at}", refused);
            AssertSameOrRefused(() =>
            {
                var array = new NCollection_Array1<BSplineCurve3D>(0, 1);
                array[0] = pieces[0];
                array[1] = pieces[1];
                bool closed = false;
                global::Kerf.Engine.Geometry.Conversion.GeomConvert.ConcatG1(array, NCollection_Array1<double>.From([1e-7], 0),
                    out NCollection_HArray1<BSplineCurve3D> g1, ref closed, Precision.Confusion());
                return Enumerable.Range(g1.Lower(), g1.Length()).Select(i => g1[i]);
            }, pieces, scale, $"ConcatG1 {at}", refused);
            // both orders, the second piece reversed
            AssertSameOrRefused(() =>
            {
                var forward = new Kerf.Engine.Geometry.Conversion.CompCurveToBSplineCurve(pieces[0]);
                Assert.True(forward.Add(pieces[1], 1e-7 * scale, true));
                return [forward.BSplineCurve()!];
            }, pieces, scale, $"Add {at}", refused);
            AssertSameOrRefused(() =>
            {
                var reversed = (BSplineCurve3D)pieces[0].Copy();
                reversed.Reverse();
                var backward = new Kerf.Engine.Geometry.Conversion.CompCurveToBSplineCurve(pieces[1]);
                Assert.True(backward.Add(reversed, 1e-7 * scale, false));
                return [backward.BSplineCurve()!];
            }, pieces, scale, $"Add before, reversed, {at}", refused);
        }
        // only the joins through Hermit's multiplier refuse (a piece 1e-3 long, or end weights near 1e-3 at c = 0.42, its
        // tolerances unmet); Add, which only scales weights, never does
        Assert.DoesNotContain(refused, r => r.StartsWith("Add", StringComparison.Ordinal));
        Assert.True(refused.Count == 0 || split is 1e-3 or 4 - 1e-3 || c == 0.42, string.Join("; ", refused));
    }
}
