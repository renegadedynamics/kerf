using System.Globalization;
using Kerf.Engine.Construction.Surfaces;
using Kerf.Engine.Geometry;
using Kerf.Geometry;
using Kerf.Construction;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// Gordon networks whose two families' weights disagree at the contacts (decision 96101): polynomial profiles with
/// rational guides and the reverse, of one degree and of mixed degrees, and two rational families of mismatched weights.
/// Each is measured against both families densely: every knot span of the curve and of the surface, several points a
/// span, every local peak refined. And the facade's measure (decision 96102): its figure against an independent one,
/// refusals and the near misses it must accept.
/// </summary>
public class GordonMixedNetworkTests(ITestOutputHelper output)
{
    private const double Size = 10;

    private static (NCollection_Array1<double> Flat, double[] Knots, int[] Mults) Averaged(double[] t, int p)
    {
        int n = t.Length;
        var flat = new List<double>();
        for (int k = 0; k <= p; ++k) flat.Add(t[0]);
        for (int k = 1; k < n - p; ++k)
        {
            double s = 0;
            for (int o = 0; o < p; ++o) s += t[k + o];
            flat.Add(s / p);
        }
        for (int k = 0; k <= p; ++k) flat.Add(t[n - 1]);
        var arr = new NCollection_Array1<double>(1, flat.Count);
        for (int i = 0; i < flat.Count; ++i) arr[i + 1] = flat[i];
        var ks = new List<double>();
        var ms = new List<int>();
        foreach (double x in flat)
        {
            if (ks.Count > 0 && ks[^1] == x) ms[^1]++;
            else { ks.Add(x); ms.Add(1); }
        }
        return (arr, ks.ToArray(), ms.ToArray());
    }

    // A curve through the points at the parameters; rational where weights are given (interpolated homogeneously)
    private static BSplineCurve3D Interp(int p, double[] t, Point3D[] pts, double[]? w)
    {
        var (flat, ks, ms) = Averaged(t, p);
        int n = t.Length;
        var par = new NCollection_Array1<double>(1, n);
        var co = new NCollection_Array1<int>(1, n);
        var poles = new NCollection_Array1<Point3D>(1, n);
        for (int i = 1; i <= n; ++i) { par[i] = t[i - 1]; co[i] = 0; poles[i] = pts[i - 1]; }
        int inv;
        if (w is null)
        {
            global::Kerf.Engine.Geometry.Splines.BSplCLib.Interpolate(p, flat, par, co, poles, out inv);
            Assert.Equal(0, inv);
            return new BSplineCurve3D(poles.ToArray(), ks, ms, p);
        }
        var wa = new NCollection_Array1<double>(1, n);
        for (int i = 1; i <= n; ++i) wa[i] = w[i - 1];
        global::Kerf.Engine.Geometry.Splines.BSplCLib.Interpolate(p, flat, par, co, poles, wa, out inv);
        Assert.Equal(0, inv);
        var wr = new double[n];
        for (int i = 0; i < n; ++i) wr[i] = wa[i + 1];
        return new BSplineCurve3D(poles.ToArray(), ks, ms, p, false, wr);
    }

    private static double[] Params(Random r, int n, double unev)
    {
        var a = new double[n];
        for (int i = 0; i < n; ++i) a[i] = Math.Pow((double)i / (n - 1), unev);
        for (int i = 1; i < n - 1; ++i) a[i] += (r.NextDouble() - 0.5) * 0.3 / (n - 1);
        return a;
    }

    // The crossings plus `extra` random parameters, apart from each other
    private static (double[] T, int[] Crossing) WithExtra(Random r, double[] cross, int extra)
    {
        var all = new List<(double, int)>();
        for (int i = 0; i < cross.Length; ++i) all.Add((cross[i], i));
        int tries = 0;
        while (all.Count < cross.Length + extra && tries++ < 100000)
        {
            double x = r.NextDouble();
            if (all.All(a => Math.Abs(a.Item1 - x) > 0.25 / (cross.Length + extra))) all.Add((x, -1));
        }
        all.Sort((a, b) => a.Item1.CompareTo(b.Item1));
        return (all.Select(a => a.Item1).ToArray(), all.Select(a => a.Item2).ToArray());
    }

    internal sealed record Net(BSplineCurve3D[] Profiles, BSplineCurve3D[] Guides, double[] V, double[] U, Point3D[,] X);

    /// <summary>Which family is rational, and the weights' amplitude about 1 (weights 1 + a sin, or a's powers).</summary>
    internal enum Kind { RationalGuides, RationalProfiles, BothMismatched, Polynomial, BothMatched }

    // nP profiles (along u, at v_i) and nG guides (along v, at u_j) of size 10, each through its crossings and
    // `extra` further points; a rational family shares its knots (the engine needs that of a rational family)
    private static Net Make(int seed, int nP, int nG, Func<int, int> pDeg, Func<int, int> gDeg, int extra, Kind kind,
                            Func<double, int, double>? weight = null)
    {
        weight ??= (x, k) => 1.0 + 0.2 * Math.Sin(3 * x + k);
        var r = new Random(seed);
        double[] v = Params(r, nP, 1.3), u = Params(r, nG, 0.8);
        var X = new Point3D[nG, nP];
        for (int j = 0; j < nG; ++j)
            for (int i = 0; i < nP; ++i)
                X[j, i] = new Point3D(u[j] * Size, v[i] * Size, Math.Sin(3 * u[j]) * Math.Cos(2 * v[i]) + 0.3 * r.NextDouble());
        bool rationalProfiles = kind is Kind.RationalProfiles or Kind.BothMismatched or Kind.BothMatched;
        bool rationalGuides = kind is Kind.RationalGuides or Kind.BothMismatched or Kind.BothMatched;
        var profiles = new BSplineCurve3D[nP];
        var pShared = WithExtra(r, u, extra);
        for (int i = 0; i < nP; ++i)
        {
            var (t, ci) = rationalProfiles ? pShared : WithExtra(r, u, extra);
            var pts = t.Select((x, k) => ci[k] >= 0 ? X[ci[k], i] : new Point3D(x * Size, v[i] * Size + r.NextDouble() - 0.5, r.NextDouble() * 2 - 1)).ToArray();
            double[]? w = rationalProfiles ? t.Select(x => kind == Kind.BothMismatched ? 1.0 + 0.3 * Math.Cos(2 * x + 1.7 * i) : weight(x, i)).ToArray() : null;
            profiles[i] = Interp(pDeg(i), t, pts, w);
        }
        var guides = new BSplineCurve3D[nG];
        var gShared = WithExtra(r, v, extra);
        for (int j = 0; j < nG; ++j)
        {
            var (t, ci) = rationalGuides ? gShared : WithExtra(r, v, extra);
            var pts = t.Select((x, k) => ci[k] >= 0 ? X[j, ci[k]] : new Point3D(u[j] * Size + r.NextDouble() - 0.5, x * Size, r.NextDouble() * 2 - 1)).ToArray();
            double[]? w = rationalGuides ? t.Select(x => weight(x, j)).ToArray() : null;
            guides[j] = Interp(gDeg(j), t, pts, w);
        }
        return new Net(profiles, guides, v, u, X);
    }

    private static NCollection_Array1<BSplineCurve3D?> Arr(BSplineCurve3D[] c)
    {
        var a = new NCollection_Array1<BSplineCurve3D?>(1, c.Length);
        for (int i = 0; i < c.Length; ++i) a[i + 1] = new BSplineCurve3D(c[i]);
        return a;
    }

    // The largest of f between the breaks: 24 points a span and every local peak refined (golden section)
    internal static double MaxOver(Func<double, double> f, IEnumerable<double> breaks)
    {
        var b = breaks.Distinct().OrderBy(x => x).ToArray();
        double best = 0;
        const int N = 24;
        var vals = new double[N + 1];
        for (int s = 0; s + 1 < b.Length; ++s)
        {
            double a0 = b[s], a1 = b[s + 1];
            if (a1 - a0 < 1e-15) continue;
            for (int k = 0; k <= N; ++k) best = Math.Max(best, vals[k] = f(a0 + (a1 - a0) * k / N));
            for (int k = 0; k <= N; ++k)
            {
                if ((k > 0 && vals[k - 1] > vals[k]) || (k < N && vals[k + 1] > vals[k])) continue;
                double lo = a0 + (a1 - a0) * Math.Max(0, k - 1) / N, hi = a0 + (a1 - a0) * Math.Min(N, k + 1) / N;
                const double g = 0.6180339887498949;
                for (int it = 0; it < 60; ++it)
                {
                    double m1 = hi - g * (hi - lo), m2 = lo + g * (hi - lo);
                    if (f(m1) > f(m2)) hi = m2; else lo = m1;
                }
                best = Math.Max(best, f(0.5 * (lo + hi)));
            }
        }
        return best;
    }

    // The engine's surface measured at the same parameter against each family: (profiles, guides)
    private static (BSplineSurface Surface, double Profiles, double Guides) Engine(Net n)
    {
        var vp = new NCollection_Array1<double>(1, n.V.Length);
        for (int i = 0; i < n.V.Length; ++i) vp[i + 1] = n.V[i];
        var up = new NCollection_Array1<double>(1, n.U.Length);
        for (int j = 0; j < n.U.Length; ++j) up[j + 1] = n.U[j];
        var grid = new NCollection_Array2<Point3D>(1, n.U.Length, 1, n.V.Length);
        var weights = new NCollection_Array2<double>(1, n.U.Length, 1, n.V.Length);
        for (int j = 0; j < n.U.Length; ++j)
            for (int i = 0; i < n.V.Length; ++i)
            {
                grid[j + 1, i + 1] = n.X[j, i];
                weights[j + 1, i + 1] = GordonUtilities.CurveWeightAt(n.Profiles[i], n.U[j]);
            }
        NetworkSurface net = new();
        net.Init(Arr(n.Profiles), Arr(n.Guides), vp, up, grid, weights, global::Kerf.Engine.Foundation.Precision.Confusion(), false, false);
        net.Perform();
        Assert.True(net.IsDone, $"{net.Status()}");
        BSplineSurface s = net.Surface();
        double dp = 0, dg = 0;
        for (int i = 0; i < n.Profiles.Length; ++i)
        {
            var c = n.Profiles[i];
            dp = Math.Max(dp, MaxOver(t => s.Value(t, n.V[i]).DistanceTo(c.Value(t)), c.Knots.Concat(s.UKnots)));
        }
        for (int j = 0; j < n.Guides.Length; ++j)
        {
            var c = n.Guides[j];
            dg = Math.Max(dg, MaxOver(t => s.Value(n.U[j], t).DistanceTo(c.Value(t)), c.Knots.Concat(s.VKnots)));
        }
        return (s, dp, dg);
    }

    // The distance from q to the iso line iso(t), t in [0, 1]: 8 points on every span of the surface's knots, the five
    // nearest each refined by golden section between its neighbouring samples
    private static double IsoDistance(Func<double, Point3D> iso, IReadOnlyList<double> unitBreaks, Point3D q)
    {
        var ts = new List<double>();
        for (int s = 0; s + 1 < unitBreaks.Count; ++s)
            for (int k = 0; k < 8; ++k)
                ts.Add(unitBreaks[s] + (unitBreaks[s + 1] - unitBreaks[s]) * k / 8);
        ts.Add(1);
        var ds = ts.Select(t => iso(t).DistanceTo(q)).ToArray();
        double best = ds.Min();
        foreach (int i in Enumerable.Range(0, ts.Count).OrderBy(i => ds[i]).Take(5))
        {
            double lo = ts[Math.Max(0, i - 1)], hi = ts[Math.Min(ts.Count - 1, i + 1)];
            const double g = 0.6180339887498949;
            for (int it = 0; it < 80; ++it)
            {
                double m1 = hi - g * (hi - lo), m2 = lo + g * (hi - lo);
                if (iso(m1).DistanceTo(q) < iso(m2).DistanceTo(q)) hi = m2; else lo = m1;
            }
            best = Math.Min(best, iso(0.5 * (lo + hi)).DistanceTo(q));
        }
        return best;
    }

    // The facade's surface measured independently: each curve given, 6 points on every knot span, to the nearest iso line
    // where the facade says its family lies (geometric, no parameters shared with the engine)
    internal static double Independent(GordonSurface g, IEnumerable<BSplineCurve3D> profiles, IEnumerable<BSplineCurve3D> guides) =>
        Independent(g.Surface, g.ProfileParameters, g.GuideParameters, profiles, guides);

    // The same, for a surface and where its profiles (v) and guides (u) lie on it
    internal static double Independent(BSplineSurface s, IReadOnlyList<double> profileParameters, IReadOnlyList<double> guideParameters,
                                       IEnumerable<BSplineCurve3D> profiles, IEnumerable<BSplineCurve3D> guides)
    {
        double u0 = s.UKnots[0], u1 = s.UKnots[^1], v0 = s.VKnots[0], v1 = s.VKnots[^1];
        var ub = s.UKnots.Select(k => (k - u0) / (u1 - u0)).ToList();
        var vb = s.VKnots.Select(k => (k - v0) / (v1 - v0)).ToList();
        double d = 0;
        foreach (var (curves, isProfile) in new[] { (profiles, true), (guides, false) })
            foreach (var c in curves)
            {
                var ks = c.Knots.ToArray();
                for (int k = 0; k + 1 < ks.Length; ++k)
                    for (int m = 0; m < 6; ++m)
                    {
                        var q = c.Value(ks[k] + (ks[k + 1] - ks[k]) * (m + 0.37) / 6);
                        d = Math.Max(d, isProfile
                            ? profileParameters.Min(vp => IsoDistance(t => s.Value(u0 + (u1 - u0) * t, vp), ub, q))
                            : guideParameters.Min(up => IsoDistance(t => s.Value(up, v0 + (v1 - v0) * t), vb, q)));
                    }
            }
        return d;
    }

    private static Result<GordonSurface> Public(Net n, double tolerance = 1e-7, bool allowApproximate = false) =>
        global::Kerf.Construction.Surfaces.Gordon([.. n.Profiles.Select(c => (Curve3D)new BSplineCurve3D(c))],
                                                  [.. n.Guides.Select(c => (Curve3D)new BSplineCurve3D(c))], tolerance, allowApproximate);

    private void Say(string name, string text) => output.WriteLine(string.Create(CultureInfo.InvariantCulture, $"{name}: {text}"));

    public static TheoryData<string> Networks() => [.. Cases.Keys];

    private static readonly Dictionary<string, Func<Net>> Cases = new()
    {
        // Lane NDG's review networks F and F2: polynomial cubic profiles (and of degrees 2 to 5) with rational cubic
        // guides; on the base they missed their profiles by 1.93e-2 and 1.51e-2 of the size
        ["F polynomial profiles, rational guides"] = () => Make(9, 5, 4, _ => 3, _ => 3, 6, Kind.RationalGuides),
        ["F2 profiles of degrees 2 to 5, rational guides"] = () => Make(10, 4, 5, i => 2 + i, _ => 3, 5, Kind.RationalGuides),
        ["rational profiles, polynomial guides of degrees 1 to 4"] = () => Make(11, 5, 4, _ => 3, j => 1 + j, 5, Kind.RationalProfiles),
        ["rational quintic profiles, polynomial guides"] = () => Make(12, 4, 6, _ => 5, _ => 3, 7, Kind.RationalProfiles),
        ["both rational, mismatched weights"] = () => Make(13, 5, 5, _ => 3, _ => 2, 6, Kind.BothMismatched),
        ["two by two"] = () => Make(14, 2, 2, _ => 3, _ => 3, 4, Kind.RationalGuides),
        ["many spans, 6 x 6, 20 extra points"] = () => Make(15, 6, 6, _ => 3, _ => 3, 20, Kind.RationalGuides),
        // The review's further shapes: few profiles or guides, degree-1 families
        ["3 x 5, rational guides"] = () => Make(25, 3, 5, _ => 3, _ => 3, 4, Kind.RationalGuides),
        ["5 x 3, rational guides"] = () => Make(26, 5, 3, _ => 3, _ => 3, 4, Kind.RationalGuides),
        ["5 x 3, both rational, mismatched"] = () => Make(28, 5, 3, _ => 2, _ => 3, 4, Kind.BothMismatched),
        ["degree-1 profiles, rational guides"] = () => Make(29, 4, 4, _ => 1, _ => 3, 4, Kind.RationalGuides),
        ["degree-1 guides, rational profiles"] = () => Make(30, 4, 4, _ => 3, _ => 1, 4, Kind.RationalProfiles),
    };

    [Theory]
    [MemberData(nameof(Networks))]
    public void A_mixed_network_is_exact_on_both_families(string name)
    {
        var n = Cases[name]();
        var (s, dp, dg) = Engine(n);
        Say(name, $"engine deg {s.UDegree}x{s.VDegree} poles {s.UControlPointCount}x{s.VControlPointCount}, profiles {dp / Size:E2}, guides {dg / Size:E2} of the size");
        Assert.True(dp <= 1e-12 * Size, $"profiles {dp}");
        Assert.True(dg <= 1e-12 * Size, $"guides {dg}");

        // Through the facade: exact, said so, its figure tiny and no smaller than an independent measure
        var g = Public(n).Value;
        double independent = Independent(g, n.Profiles, n.Guides);
        Say(name, $"facade approximate {g.IsApproximate}, deviation {g.Deviation.Value:E2}, independently {independent:E2}");
        Assert.False(g.IsApproximate);
        Assert.True(g.Deviation.Value <= 1e-12 * Size, $"{g.Deviation.Value}");
        // Densely measured, not proved (decision 97601)
        Assert.Equal(FigureBasis.Measured, g.Deviation.Basis);
        Assert.True(independent <= 1e-11 * Size, $"{independent}");
    }

    [Fact]
    public void A_network_lifted_past_the_highest_degree_is_refused_loudly_or_fitted_and_said_so()
    {
        // F with every curve raised to degree 23: lifting either family would take it past 25
        var n = Make(9, 5, 4, _ => 3, _ => 3, 6, Kind.RationalGuides);
        foreach (var c in n.Profiles.Concat(n.Guides)) c.IncreaseDegree(23);
        var exact = Public(n);
        Assert.False(exact.IsSuccess);
        Say("degree 23", exact.Error!.Message);
        Assert.Contains("RationalDegreeOverflow", exact.Error!.Message);
        Assert.True(exact.Error!.TryGetValue("approximate", out var a) && a == 1);

        var fitted = Public(n, 1e-7, allowApproximate: true).Value;
        double independent = Independent(fitted, n.Profiles, n.Guides);
        Say("degree 23, fitted", $"approximate {fitted.IsApproximate}, deviation {fitted.Deviation.Value:E2}, independently {independent:E2}");
        Assert.True(fitted.IsApproximate);
        // The figure is no smaller than what an independent measure finds (to its own rounding)
        Assert.True(fitted.Deviation.Value >= independent * (1 - 1e-6) - 1e-12, $"{fitted.Deviation.Value} said, {independent} found");
    }

    [Theory]
    [InlineData(1e-3)]
    [InlineData(1e-1)]
    [InlineData(10.0)]
    [InlineData(1e3)]
    public void Extreme_weights_are_exact_or_refused_never_wrong(double spread)
    {
        // Guide weights from 1/sqrt(spread) to sqrt(spread) along each guide, each guide's a little different
        double Weight(double x, int k) => Math.Pow(spread, x - 0.5) * (1 + 0.1 * Math.Sin(3 * x + k));
        var n = Make(16, 4, 4, _ => 3, _ => 3, 5, Kind.RationalGuides, Weight);
        var made = Public(n);
        if (made.TryGetValue(out var g))
        {
            double independent = Independent(g, n.Profiles, n.Guides);
            Say($"spread {spread}", $"deg {g.Surface.UDegree}x{g.Surface.VDegree} approximate {g.IsApproximate} deviation {g.Deviation.Value:E2} independently {independent:E2}");
            Assert.False(g.IsApproximate);
            Assert.True(g.Deviation.Value <= 1e-7, $"{g.Deviation.Value}");
            Assert.True(independent <= 1e-7, $"{independent}");
        }
        else
        {
            Say($"spread {spread}", made.Error!.Message);
            Assert.Equal(ConstructionDiagnostics.GordonFailed, made.Error!.Code);
        }
    }

    // A polynomial network whose profiles are lifted off the guides by a fraction of the tolerance: taken to meet
    // (alternately up and down where asked)
    private static (Net Net, BSplineCurve3D[] Shifted) Missing(double fraction, double tolerance, bool alternate = false)
    {
        var n = Make(9, 5, 4, _ => 3, _ => 3, 6, Kind.Polynomial);
        var shifted = n.Profiles.Select((c, i) =>
        {
            var d = new BSplineCurve3D(c);
            d.Translate(new Vector3D(0, 0, (alternate && i % 2 == 1 ? -1 : 1) * fraction * tolerance));
            return d;
        }).ToArray();
        return (n with { Profiles = shifted }, shifted);
    }

    [Fact]
    public void Curves_that_miss_well_within_the_tolerance_are_built_exact_and_measured()
    {
        // The near miss decision 96102's check must accept: a gap of 0.3 of the tolerance, the surface within it
        const double tolerance = 1e-3;
        var (n, shifted) = Missing(0.3, tolerance);
        var g = Public(n, tolerance).Value;
        double independent = Independent(g, shifted, n.Guides);
        Say("miss 0.3 of the tolerance", $"gap {g.ContactGap:E3} approximate {g.IsApproximate} deviation {g.Deviation.Value:E3} independently {independent:E3}");
        Assert.False(g.IsApproximate);
        Assert.True(g.Deviation.Value <= tolerance);
        Assert.True(g.Deviation.Value >= independent * (1 - 1e-6) - 1e-12, $"{g.Deviation.Value} said, {independent} found");
    }

    [Fact]
    public void A_surface_farther_from_its_curves_than_the_tolerance_is_refused_or_said_approximate()
    {
        const double tolerance = 1e-13;
        // The engine refuses curves that miss by more than about half the tolerance before building, and a surface
        // built through them stays within twice the gap (0.3 of the tolerance gives 0.6 above): the check is a safety
        // net no gap reaches. Asked a tolerance tighter than the construction's own rounding (the rational quintic
        // network is 2e-13 from its curves), the surface is past it: refused exactly, approximate where allowed
        var n = Cases["rational quintic profiles, polynomial guides"]();
        var exact = Public(n, tolerance);
        Say($"tolerance {tolerance}", exact.IsSuccess ? $"built, deviation {exact.Value.Deviation.Value:E3}" : exact.Error!.Message);
        Assert.False(exact.IsSuccess);
        Assert.Contains("ExactDeviationExceeded at Validation", exact.Error!.Message);
        Assert.True(exact.Error!.TryGetValue("approximate", out var a) && a == 1);

        var g = Public(n, tolerance, allowApproximate: true).Value;
        double independent = Independent(g, n.Profiles, n.Guides);
        Say($"tolerance {tolerance}, allowed", $"approximate {g.IsApproximate} deviation {g.Deviation.Value:E3} independently {independent:E3}");
        Assert.True(g.IsApproximate);
        Assert.True(g.Deviation.Value > tolerance);
        Assert.True(g.Deviation.Value <= 1e-12 * Size);
    }

    // Degree-1 polylines crossing single-span circular arcs of different angles (the review's case), either way round
    private static (BSplineCurve3D[] Profiles, BSplineCurve3D[] Guides) PolylinesAndArcs(int nP, int nG, bool swapped)
    {
        var arcs = new BSplineCurve3D[nG];
        for (int j = 0; j < nG; ++j)
        {
            double x = 2.0 * j, half = 0.2 + 0.25 * j + 0.1 * Math.Sin(j);
            arcs[j] = new BSplineCurve3D([new Point3D(x, 0, 0), new Point3D(x, 2, 2 * Math.Tan(half)), new Point3D(x, 4, 0)],
                                         [0, 1], [3, 3], 2, false, [1, Math.Cos(half), 1]);
        }
        double[] vs = [.. Enumerable.Range(0, nP).Select(i => (double)i / (nP - 1))];
        double[] us = [.. Enumerable.Range(0, nG).Select(j => (double)j / (nG - 1))];
        var lines = new BSplineCurve3D[nP];
        for (int i = 0; i < nP; ++i)
            lines[i] = new BSplineCurve3D([.. arcs.Select(g => g.Value(vs[i]))], us,
                                          [.. Enumerable.Range(0, nG).Select(j => j == 0 || j == nG - 1 ? 2 : 1)], 1);
        return swapped ? (arcs, lines) : (lines, arcs);
    }

    // A vase: closed polynomial cubic profiles (bulged between the guides) at heights, crossed by rational guides
    private static (BSplineCurve3D[] Profiles, BSplineCurve3D[] Guides) Vase(int nP, int nG)
    {
        double R(int i) => 3 + Math.Sin(1.3 * i);
        double Z(int i) => 2.0 * i;
        var profiles = new BSplineCurve3D[nP];
        for (int i = 0; i < nP; ++i)
        {
            int m = 2 * nG;
            double[] t = [.. Enumerable.Range(0, m + 1).Select(k => (double)k / m)];
            var pts = t.Select((x, k) =>
            {
                double rr = R(i) * (k % 2 == 1 ? 1.15 : 1);
                return new Point3D(rr * Math.Cos(2 * Math.PI * x), rr * Math.Sin(2 * Math.PI * x), Z(i));
            }).ToArray();
            pts[m] = pts[0];
            profiles[i] = Interp(3, t, pts, null);
        }
        var guides = new BSplineCurve3D[nG];
        for (int j = 0; j < nG; ++j)
        {
            double th = 2 * Math.PI * j / nG;
            double[] t = [.. Enumerable.Range(0, nP).Select(i => (double)i / (nP - 1))];
            var pts = Enumerable.Range(0, nP).Select(i => new Point3D(R(i) * Math.Cos(th), R(i) * Math.Sin(th), Z(i))).ToArray();
            guides[j] = Interp(Math.Min(3, nP - 1), t, pts, [.. t.Select(x => 1.0 + 0.4 * Math.Sin(3 * x + 1.1 * j))]);
        }
        return (profiles, guides);
    }

    // F moved and scaled: each curve scaled about the origin, then translated
    private static (BSplineCurve3D[] Profiles, BSplineCurve3D[] Guides) Moved(double scale, Vector3D offset)
    {
        var n = Cases["F polynomial profiles, rational guides"]();
        BSplineCurve3D Move(BSplineCurve3D c)
        {
            var d = new BSplineCurve3D(c);
            d.Scale(new Point3D(0, 0, 0), scale);
            d.Translate(offset);
            return d;
        }
        return ([.. n.Profiles.Select(Move)], [.. n.Guides.Select(Move)]);
    }

    public static TheoryData<string> FacadeNetworks() => [.. FacadeCases.Keys];

    // name: the curves, the tolerance asked, and the largest figure allowed (rounding at the network's size and place)
    private static readonly Dictionary<string, Func<(BSplineCurve3D[] Profiles, BSplineCurve3D[] Guides, double Tolerance, double Allowed)>> FacadeCases = new()
    {
        ["polylines x arcs 4 x 4"] = () => { var (p, g) = PolylinesAndArcs(4, 4, false); return (p, g, 1e-7, 1e-13); },
        ["polylines x arcs 5 x 3"] = () => { var (p, g) = PolylinesAndArcs(5, 3, false); return (p, g, 1e-7, 1e-13); },
        ["arcs x polylines 3 x 5"] = () => { var (p, g) = PolylinesAndArcs(5, 3, true); return (p, g, 1e-7, 1e-13); },
        ["closed polynomial vase x rational guides 3 x 6"] = () => { var (p, g) = Vase(3, 6); return (p, g, 1e-7, 1e-13); },
        // (2e-16: the rounding, 1e-16, plus the measured figure's own allowance, 32 eps of its poles' magnitude, about 1e-2)
        ["F scaled 1e-3"] = () => { var (p, g) = Moved(1e-3, new Vector3D(0, 0, 0)); return (p, g, 1e-9, 2e-16); },
        ["F scaled 1e4"] = () => { var (p, g) = Moved(1e4, new Vector3D(0, 0, 0)); return (p, g, 1e-5, 1e-9); },
        ["F 1e5 from the origin"] = () => { var (p, g) = Moved(1, new Vector3D(1e5, -2e5, 3e5)); return (p, g, 1e-7, 1e-8); },
    };

    [Theory]
    [MemberData(nameof(FacadeNetworks))]
    public void Further_mixed_networks_are_exact_through_the_facade(string name)
    {
        var (profiles, guides, tolerance, allowed) = FacadeCases[name]();
        var g = global::Kerf.Construction.Surfaces.Gordon([.. profiles.Select(c => (Curve3D)new BSplineCurve3D(c))],
                                                          [.. guides.Select(c => (Curve3D)new BSplineCurve3D(c))], tolerance).Value;
        double independent = Independent(g, profiles, guides);
        Say(name, $"deg {g.Surface.UDegree}x{g.Surface.VDegree} poles {g.Surface.UControlPointCount}x{g.Surface.VControlPointCount} approximate {g.IsApproximate} deviation {g.Deviation.Value:E2} independently {independent:E2}");
        Assert.False(g.IsApproximate);
        Assert.True(g.Deviation.Value <= allowed, $"{g.Deviation.Value}");
        Assert.True(independent <= allowed, $"{independent}");
    }

    // ---- Consistently weighted rational networks (decision 98001) ----

    // A circular arc as a rational quadratic of nSpans equal spans on [0, 1]: centre c, in-plane axes e1, e2, radius r,
    // angles a0 to a1
    private static BSplineCurve3D Arc(Point3D c, Vector3D e1, Vector3D e2, double r, double a0, double a1, int nSpans)
    {
        double d = (a1 - a0) / nSpans, wm = Math.Cos(d / 2);
        Point3D At(double a, double rr) => new(c.X + rr * (Math.Cos(a) * e1.X + Math.Sin(a) * e2.X),
                                               c.Y + rr * (Math.Cos(a) * e1.Y + Math.Sin(a) * e2.Y),
                                               c.Z + rr * (Math.Cos(a) * e1.Z + Math.Sin(a) * e2.Z));
        var pts = new List<Point3D>();
        var ws = new List<double>();
        for (int k = 0; k < nSpans; ++k)
        {
            double a = a0 + k * d;
            pts.Add(At(a, r)); ws.Add(1);
            pts.Add(At(a + d / 2, r / wm)); ws.Add(wm);
        }
        pts.Add(At(a1, r)); ws.Add(1);
        double[] knots = [.. Enumerable.Range(0, nSpans + 1).Select(k => (double)k / nSpans)];
        int[] mults = [.. Enumerable.Range(0, nSpans + 1).Select(k => k == 0 || k == nSpans ? 3 : 2)];
        return new BSplineCurve3D([.. pts], knots, mults, 2, false, [.. ws]);
    }

    // The angle an arc of nSpans spans from a0 to a1 reaches at parameter t (the same map for every such arc)
    private static double AngleAt(double a0, double a1, int nSpans, double t)
    {
        var unit = Arc(new Point3D(0, 0, 0), new Vector3D(1, 0, 0), new Vector3D(0, 1, 0), 1, a0, a1, nSpans);
        Point3D p = unit.Value(t);
        double a = Math.Atan2(p.Y, p.X);
        while (a < a0 - 1e-9) a += 2 * Math.PI;
        return a;
    }

    // A torus patch (major radius R, tube r): profiles are tube arcs (theta0 to theta1, pSpans spans) at major angles,
    // guides major arcs (phi0 to phi1, gSpans spans) at tube angles; they cross at v[i] along the guides and u[j] along
    // the profiles. Every curve's weights, at each contact, are its arc's: the ratios are a product, consistent
    private static Net TorusPatch(int nP, int nG, double R, double r, double phi0, double phi1, double th0, double th1,
                                  int pSpans, int gSpans, double scale = 1, Vector3D? offset = null)
    {
        Vector3D o = offset ?? new Vector3D(0, 0, 0);
        Point3D M(double x, double y, double z) => new(x * scale + o.X, y * scale + o.Y, z * scale + o.Z);
        double[] v = [.. Enumerable.Range(0, nP).Select(i => (double)i / (nP - 1))];
        double[] u = [.. Enumerable.Range(0, nG).Select(j => (double)j / (nG - 1))];
        var profiles = new BSplineCurve3D[nP];
        for (int i = 0; i < nP; ++i)
        {
            double phi = AngleAt(phi0, phi1, gSpans, v[i]);
            profiles[i] = Arc(M(R * Math.Cos(phi), R * Math.Sin(phi), 0), new Vector3D(Math.Cos(phi), Math.Sin(phi), 0),
                              new Vector3D(0, 0, 1), r * scale, th0, th1, pSpans);
        }
        var guides = new BSplineCurve3D[nG];
        for (int j = 0; j < nG; ++j)
        {
            double th = AngleAt(th0, th1, pSpans, u[j]);
            guides[j] = Arc(M(0, 0, r * Math.Sin(th)), new Vector3D(1, 0, 0), new Vector3D(0, 1, 0),
                            (R + r * Math.Cos(th)) * scale, phi0, phi1, gSpans);
        }
        var X = new Point3D[nG, nP];
        for (int j = 0; j < nG; ++j)
            for (int i = 0; i < nP; ++i)
                X[j, i] = profiles[i].Value(u[j]);
        return new Net(profiles, guides, v, u, X);
    }

    // A sphere patch (radius rho): meridian arcs (lat0 to lat1) at longitudes, crossed by parallels (lon0 to lon1)
    private static Net SpherePatch(int nP, int nG, double rho, double lon0, double lon1, double lat0, double lat1,
                                   int pSpans, int gSpans)
    {
        double[] v = [.. Enumerable.Range(0, nP).Select(i => (double)i / (nP - 1))];
        double[] u = [.. Enumerable.Range(0, nG).Select(j => (double)j / (nG - 1))];
        var profiles = new BSplineCurve3D[nP];
        for (int i = 0; i < nP; ++i)
        {
            double lon = AngleAt(lon0, lon1, gSpans, v[i]);
            profiles[i] = Arc(new Point3D(0, 0, 0), new Vector3D(Math.Cos(lon), Math.Sin(lon), 0), new Vector3D(0, 0, 1), rho,
                              lat0, lat1, pSpans);
        }
        var guides = new BSplineCurve3D[nG];
        for (int j = 0; j < nG; ++j)
        {
            double lat = AngleAt(lat0, lat1, pSpans, u[j]);
            guides[j] = Arc(new Point3D(0, 0, rho * Math.Sin(lat)), new Vector3D(1, 0, 0), new Vector3D(0, 1, 0),
                            rho * Math.Cos(lat), lon0, lon1, gSpans);
        }
        var X = new Point3D[nG, nP];
        for (int j = 0; j < nG; ++j)
            for (int i = 0; i < nP; ++i)
                X[j, i] = profiles[i].Value(u[j]);
        return new Net(profiles, guides, v, u, X);
    }

    // A cylinder patch: circular arcs (2 spans, half a turn) at heights, crossed by straight lines: rational profiles,
    // polynomial guides, the weights' ratios a product (every arc's weights are the same)
    private static Net CylinderPatch(int nP, int nG)
    {
        double[] v = [.. Enumerable.Range(0, nP).Select(i => (double)i / (nP - 1))];
        double[] u = [.. Enumerable.Range(0, nG).Select(j => (double)j / (nG - 1))];
        var profiles = new BSplineCurve3D[nP];
        for (int i = 0; i < nP; ++i)
            profiles[i] = Arc(new Point3D(0, 0, 8 * v[i]), new Vector3D(1, 0, 0), new Vector3D(0, 1, 0), 3, 0, Math.PI, 2);
        var guides = new BSplineCurve3D[nG];
        for (int j = 0; j < nG; ++j)
        {
            Point3D bottom = profiles[0].Value(u[j]), top = profiles[nP - 1].Value(u[j]);
            guides[j] = new BSplineCurve3D([bottom, top], [0, 1], [2, 2], 1);
        }
        var X = new Point3D[nG, nP];
        for (int j = 0; j < nG; ++j)
            for (int i = 0; i < nP; ++i)
                X[j, i] = profiles[i].Value(u[j]);
        return new Net(profiles, guides, v, u, X);
    }

    public static TheoryData<string> ConsistentNetworks() => [.. ConsistentCases.Keys];

    // name: the network, and the degrees (u, v) the engine builds it at; summed in 3D as before, each was three times
    // its skins' degree
    private static readonly Dictionary<string, (Func<Net> Make, int UDegree, int VDegree)> ConsistentCases = new()
    {
        ["torus quarter, single-span arcs, 4 x 4"] = (() => TorusPatch(4, 4, 5, 1.5, 0, Math.PI / 2, 0, Math.PI / 2, 1, 1), 3, 3),
        ["torus half, two-span arcs, 5 x 6"] = (() => TorusPatch(5, 6, 5, 1.5, 0, Math.PI, -Math.PI / 2, Math.PI / 2, 2, 2), 3, 3),
        ["torus 270 degrees, 4 by 3 spans, 7 x 5"] = (() => TorusPatch(7, 5, 5, 2, 0, 1.5 * Math.PI, -0.7, 2.4, 4, 3), 3, 3),
        ["torus two by two"] = (() => TorusPatch(2, 2, 5, 1.5, 0, Math.PI / 2, 0, Math.PI / 2, 1, 1), 2, 2),
        ["sphere patch, 5 x 5"] = (() => SpherePatch(5, 5, 4, 0, Math.PI / 2, -0.6, 0.8, 1, 1), 3, 3),
        ["sphere patch, 2 by 3 spans, 6 x 4"] = (() => SpherePatch(6, 4, 4, -1, 2, -1.2, 1.1, 2, 3), 3, 3),
        ["cylinder: arcs and lines, 4 x 5"] = (() => CylinderPatch(4, 5), 3, 3),
        ["matched rational cubics, 5 x 5"] = (() => Make(41, 5, 5, _ => 3, _ => 3, 6, Kind.BothMatched, (x, _) => 1.0 + 0.3 * Math.Sin(3 * x)), 3, 3),
        ["matched rational, degrees 2 and 4, 4 x 6"] = (() => Make(42, 4, 6, _ => 2, _ => 4, 5, Kind.BothMatched, (x, _) => 1.0 + 0.5 * Math.Cos(2 * x + 0.3)), 3, 4),
        // A polynomial family crossing a rational one whose curves share one weight function: consistent, the polynomial
        // family's scales differ curve to curve, so its skin is rational with each curve's constant
        ["polynomial profiles, rational guides of one weight function"] = (() => Make(44, 5, 4, _ => 3, _ => 3, 6, Kind.RationalGuides, (x, _) => 1.0 + 0.3 * Math.Sin(3 * x)), 3, 3),
        ["rational profiles of one weight function, polynomial guides"] = (() => Make(45, 4, 5, _ => 3, _ => 3, 6, Kind.RationalProfiles, (x, _) => 1.0 + 0.3 * Math.Cos(2 * x)), 3, 3),
        ["matched rational, weights 0.1 to 10"] = (() => Make(43, 4, 5, _ => 3, _ => 3, 5, Kind.BothMatched, (x, _) => Math.Pow(10, Math.Sin(3 * x))), 3, 3),
    };

    [Theory]
    [MemberData(nameof(ConsistentNetworks))]
    public void A_consistently_weighted_network_is_summed_homogeneously_at_its_skins_degree(string name)
    {
        var (make, uDegree, vDegree) = ConsistentCases[name];
        var n = make();
        var (s, dp, dg) = Engine(n);
        Say(name, $"engine deg {s.UDegree}x{s.VDegree} poles {s.UControlPointCount}x{s.VControlPointCount}, profiles {dp / Size:E2}, guides {dg / Size:E2} of the size");
        Assert.Equal((uDegree, vDegree), (s.UDegree, s.VDegree));
        Assert.True(dp <= 1e-12 * Size, $"profiles {dp}");
        Assert.True(dg <= 1e-12 * Size, $"guides {dg}");

        var g = Public(n).Value;
        double independent = Independent(g, n.Profiles, n.Guides);
        Say(name, $"facade deg {g.Surface.UDegree}x{g.Surface.VDegree} poles {g.Surface.UControlPointCount}x{g.Surface.VControlPointCount} approximate {g.IsApproximate}, deviation {g.Deviation.Value:E2}, independently {independent:E2}");
        Assert.False(g.IsApproximate);
        Assert.True(Math.Max(g.Surface.UDegree, g.Surface.VDegree) <= 4, "summed in 3D");
        Assert.True(g.Deviation.Value <= 1e-12 * Size, $"{g.Deviation.Value}");
        Assert.Equal(FigureBasis.Measured, g.Deviation.Basis);
        Assert.True(independent <= 1e-11 * Size, $"{independent}");
    }

    [Fact]
    public void A_consistent_network_whose_homogeneous_sum_fails_is_built_as_before()
    {
        // Matched rational quadratics with weights 1/3 to 3: consistent, but the scaled skins' or the sum's weights leave
        // the allowed range, so the network is summed in 3D as before (decision 98001's fallback): degree 6, exact
        double a = 2 + 104 % 5, b = 104 * 0.37;
        var n = Make(104, 3, 3, _ => 2, _ => 2, 7, Kind.BothMatched, (x, _) => Math.Pow(3, Math.Sin(a * x + b)));
        var g = Public(n).Value;
        double independent = Independent(g, n.Profiles, n.Guides);
        Say("fallback", $"deg {g.Surface.UDegree}x{g.Surface.VDegree} poles {g.Surface.UControlPointCount}x{g.Surface.VControlPointCount} approximate {g.IsApproximate} deviation {g.Deviation.Value:E2} independently {independent:E2}");
        Assert.False(g.IsApproximate);
        Assert.Equal((6, 6), (g.Surface.UDegree, g.Surface.VDegree));
        Assert.True(g.Deviation.Value <= 1e-12 * Size, $"{g.Deviation.Value}");
        Assert.True(independent <= 1e-11 * Size, $"{independent}");
    }
}
