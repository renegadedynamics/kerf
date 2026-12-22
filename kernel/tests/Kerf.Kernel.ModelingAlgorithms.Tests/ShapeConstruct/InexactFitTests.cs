// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Geometry.Conversion;
using Kerf.Engine.Healing.Construct;
using Kerf.Geometry;
using static Kerf.Geometry.Continuity;

namespace Kerf.Kernel.ModelingAlgorithms.Tests;

/// <summary>
/// The ported routines that kept OCCT's approximation whenever it had one, within its tolerance or not (decision 2793):
/// where an exact form exists the approximation is kept only within its tolerance; an offset curve, which has none, is
/// approximated piece by piece, and only where that misses too is OCCT's approximation kept, and reported for the
/// operation to warn of.
/// </summary>
public class InexactFitTests
{
    // The K3d spike's bumped circle (decision 2700): a closed cubic through n points round a circle of radius r, one
    // pushed out by `bump`, one curve of n − 1 spans
    private static BSplineCurve3D BumpedCircle(double r, int n, double bump)
    {
        var points = new List<Point3D>();
        for (int k = 0; k < n; k++)
        {
            double a = 2 * Math.PI * (k + 0.5) / n, rr = r + (k == 0 ? bump : 0);
            points.Add(new Point3D(rr * Math.Cos(a), rr * Math.Sin(a), 0));
        }
        var middle = new Point3D((points[0].X + points[^1].X) / 2, (points[0].Y + points[^1].Y) / 2, 0);
        List<Point3D> poles = [middle, .. points, middle];
        int spans = poles.Count - 3;
        double[] knots = [.. Enumerable.Range(0, spans + 1).Select(i => (double)i)];
        int[] mults = [.. knots.Select((_, i) => i == 0 || i == spans ? 4 : 1)];
        return new BSplineCurve3D([.. poles], knots, mults, 3);
    }

    private static OffsetCurve3D Offset() => new(BumpedCircle(50, 32, 6), 0.7, Direction3D.UnitZ);

    // The largest distance between the curve and its approximation at the same parameter, at 20000 points
    private static double Densely(Curve3D curve, Curve3D fit, double a, double b)
    {
        double largest = 0;
        for (int k = 0; k <= 20000; k++)
        {
            double u = a + (b - a) * k / 20000;
            largest = Math.Max(largest, curve.Evaluate(u).DistanceTo(fit.Evaluate(u)));
        }
        return largest;
    }

    [Fact]
    public void An_offset_curve_OCCTs_approximation_misses_is_approximated_piece_by_piece()
    {
        // In 100 segments OCCT's approximation of the offset was 0.2 mm off, asked for 1e-7, and was kept. AdvApprox calls
        // it done: done is that it stopped cutting, not that it's within its tolerance, which its own error says it isn't
        OffsetCurve3D curve = Offset();
        var (a, b) = (curve.FirstParameter, curve.LastParameter);
        var occt = new ApproxCurve(new TrimmedCurve3D(curve, a, b), 1e-7, C2, 100, 9);
        Assert.True(occt.Occt.Done);
        Assert.False(occt.IsWithin);
        Assert.InRange(occt.Occt.Error, 0.1, 0.3);
        // the proved bound, no less than the fit's distance anywhere (AdvApprox's own figure, at its points, isn't read)
        Assert.True(occt.Deviation >= Densely(curve, occt.Curve()!, a, b));
        using InexactFits.Scope fits = InexactFits.Watch();
        BSplineCurve3D fit = ShapeConstruct.InternalConvertCurveToBSpline(curve, a, b, 1e-7, C2, 100, 9)!;
        Assert.True(Densely(curve, fit, a, b) <= 1e-7, $"{Densely(curve, fit, a, b)} off");
        Assert.Equal(0, fits.Recorded.Count);
    }

    [Fact]
    public void An_offset_curve_that_cant_be_approximated_keeps_OCCTs_and_says_how_far_it_strays()
    {
        // Degree 2 in one segment can't come within 1e-9 of the offset, whole or piece by piece: OCCT's approximation is
        // kept, as there's no exact form, and reported with how far it is from the curve
        OffsetCurve3D curve = Offset();
        var (a, b) = (curve.FirstParameter, curve.LastParameter);
        using InexactFits.Scope fits = InexactFits.Watch();
        BSplineCurve3D fit = ShapeConstruct.InternalConvertCurveToBSpline(curve, a, b, 1e-9, C1, 1, 2)!;
        Assert.Equal(1, fits.Recorded.Count);
        Assert.Equal(1e-9, fits.Recorded.Tolerance);
        Assert.Equal("an offset curve", fits.Recorded.What);
        // Never understated: at least the dense measure's figure
        double dense = Densely(curve, fit, a, b);
        Assert.True(dense > 1e-9);
        Assert.True(fits.Recorded.Largest >= dense * (1 - 1e-9), $"{fits.Recorded.Largest} for {dense}");
    }

    [Fact]
    public void A_Bezier_is_converted_within_its_tolerance()
    {
        // A Bezier of degree 5 in one segment of at most degree 2, within 1e-9: OCCT's approximation where it is within
        // that, the exact B-spline where it isn't; either way within it, and nothing reported
        Point3D[] poles = [new(0, 0, 0), new(1, 3, 0), new(2, -3, 1), new(3, 3, -1), new(4, -3, 0), new(5, 0, 0)];
        var bezier = new BezierCurve3D(poles);
        using InexactFits.Scope fits = InexactFits.Watch();
        BSplineCurve3D fit = ShapeConstruct.InternalConvertCurveToBSpline(bezier, 0, 1, 1e-9, C1, 1, 2)!;
        Assert.True(Densely(bezier, fit, 0, 1) <= 1e-9, $"{Densely(bezier, fit, 0, 1)} off");
        Assert.Equal(0, fits.Recorded.Count);
    }

    [Fact]
    public void A_report_reaches_every_scope_open_and_none_after()
    {
        using (InexactFits.Scope outer = InexactFits.Watch())
        {
            using (InexactFits.Scope inner = InexactFits.Watch())
            {
                InexactFits.Report(0.002, 0.001, "a surface");
                InexactFits.Report(0.5, 0.1, "an offset curve");
                Assert.Equal(2, inner.Recorded.Count);
                // The worst is the one furthest past its tolerance, as a share of it: 5 times, not 2
                Assert.Equal(0.5, inner.Recorded.Largest);
                Assert.Equal("an offset curve", inner.Recorded.What);
            }

            Assert.Equal(2, outer.Recorded.Count);
            InexactFits.Report(1, 0.1, "an offset curve");
            Assert.Equal(3, outer.Recorded.Count);
        }

        // Outside every scope a report is a public entry point left unwatched (decision 2797), and the fit is refused with
        // its code (decision 2990): never a failure an operation could catch and carry on from, nor an
        // InvalidOperationException thrown at a user
        Assert.False(InexactFits.IsWatched);
        var thrown = Assert.Throws<Kerf.Engine.Foundation.UnwatchedFitException>(() => InexactFits.Report(1, 0.1, "an offset curve"));
        Assert.False(Kerf.Engine.Foundation.Refusal.IsFailure(thrown));
        Assert.IsAssignableFrom<ArithmeticException>(thrown);
        Assert.True(ExpectedFailures.Is(thrown));
        Diagnostic refused = Kerf.Engine.Foundation.FailureDiagnostics.ToDiagnostic(thrown);
        Assert.True(refused.IsError);
        Assert.Equal("geometry.conversion-inexact", refused.Code.Value);
        Assert.True(refused.TryGetValue("largest", out double largest) && largest == 1);
        Assert.True(refused.TryGetValue("tolerance", out double tolerance) && tolerance == 0.1);
        Assert.Equal("An approximation of an offset curve was kept up to 1 from it, past its tolerance of 0.1, where nothing could warn of it: "
                     + "the result can't be trusted to its tolerance, so it is refused.", refused.Message);

        // A fit whose distance couldn't be bounded says so plainly (review 1 of fix/windows-drift)
        Diagnostic unbounded = Kerf.Engine.Foundation.FailureDiagnostics.ToDiagnostic(Assert.Throws<Kerf.Engine.Foundation.UnwatchedFitException>(
            () => InexactFits.Report(double.PositiveInfinity, 1e-6, "an offset curve")));
        Assert.Equal("An approximation of an offset curve was kept by an amount that couldn't be bounded within its tolerance of 1E-06, "
                     + "where nothing could warn of it: the result can't be trusted to its tolerance, so it is refused.", unbounded.Message);
        Assert.False(unbounded.TryGetValue("largest", out double _));
    }

    [Fact]
    public void A_watched_operation_carries_the_warning_once()
    {
        // The boundary every public operation wraps its work in: what was reported becomes the result's warning, once,
        // however many boundaries it passes through
        Result<int> result = InexactFits.Watched(() => InexactFits.Watched(() =>
        {
            InexactFits.Report(0.02, 0.01, "a curve");
            return Result<int>.Success(7);
        }));
        Assert.True(result.IsSuccess);
        Diagnostic warning = Assert.Single(result.Diagnostics);
        Assert.Equal("geometry.conversion-inexact", warning.Code.Value);
        Assert.True(warning.TryGetValue("largest", out double largest) && largest == 0.02);

        // A fit no bound could be proved for says so, without a figure
        Result<int> unproved = InexactFits.Watched(() =>
        {
            InexactFits.Report(double.PositiveInfinity, 0.01, "a curve");
            return Result<int>.Success(7);
        });
        Diagnostic said = Assert.Single(unproved.Diagnostics);
        Assert.Contains("couldn't be proved within its tolerance", said.Message, StringComparison.Ordinal);
        Assert.False(said.TryGetValue("largest", out _));
    }

    [Fact]
    public void Of_two_warnings_of_one_code_the_worse_is_kept()
    {
        // The review of f476fc251: an inner operation's warning came first and an outer one's worse figure was dropped
        Result<int> result = InexactFits.Watched(() =>
        {
            Result<int> inner = InexactFits.Watched(() =>
            {
                InexactFits.Report(0.02, 0.01, "a curve");
                return Result<int>.Success(1);
            });
            InexactFits.Report(0.5, 0.01, "a surface");
            return inner;
        });
        Diagnostic warning = Assert.Single(result.Diagnostics);
        Assert.True(warning.TryGetValue("largest", out double largest) && largest == 0.5, $"{largest}");

        // and one that couldn't be proved within is the worst of all
        Result<int> unproved = InexactFits.Watched(() =>
        {
            Result<int> inner = InexactFits.Watched(() =>
            {
                InexactFits.Report(double.PositiveInfinity, 0.01, "a curve");
                return Result<int>.Success(1);
            });
            return inner.WithWarning(Diagnostic.Warning(inner.Diagnostics[0].Code, "x").WithValue("largest", 5.0).WithValue("tolerance", 0.01));
        });
        Assert.False(Assert.Single(unproved.Diagnostics).TryGetValue("largest", out _));
    }

    [Fact]
    public void A_report_made_on_a_parallel_loop_reaches_the_scope()
    {
        using InexactFits.Scope fits = InexactFits.Watch();
        Parallel.For(0, 64, i => InexactFits.Report(0.002 + i * 1e-6, 0.001, "a surface"));
        Assert.Equal(64, fits.Recorded.Count);
        Assert.Equal(0.002 + 63 * 1e-6, fits.Recorded.Largest, 15);
    }
    // The review of f7c483590's narrow bump: a cubic B-spline along x, `length` long, with a bump `height` high and `width`
    // (as a share of its parameter) wide at a parameter of 0.53, its poles at the Greville abscissae
    private static BSplineCurve3D Bumped(double width, double length, double height)
    {
        var knots = Enumerable.Range(0, 41).Select(i => i / 40.0)
            .Concat([0.53 - width, 0.53 - width / 2, 0.53, 0.53 + width / 2, 0.53 + width]).Distinct().Order().ToList();
        int spans = knots.Count - 1;
        int[] mults = [.. knots.Select((_, i) => i == 0 || i == spans ? 4 : 1)];
        var full = new List<double>();
        for (int i = 0; i < knots.Count; i++)
        {
            full.AddRange(Enumerable.Repeat(knots[i], mults[i]));
        }
        var poles = new List<Point3D>();
        for (int i = 0; i < spans + 3; i++)
        {
            double g = (full[i + 1] + full[i + 2] + full[i + 3]) / 3;
            poles.Add(new Point3D(length * g, Math.Abs(g - 0.53) < width * 0.6 ? height : 0, 0));
        }
        return new BSplineCurve3D([.. poles], [.. knots], mults, 3);
    }

    [Theory]
    [InlineData(0.002)]
    [InlineData(0.0005)]
    public void A_narrow_bump_between_the_fits_knots_is_measured(double width)
    {
        // One span of the fit over the whole curve: its knots and eight points between them missed the bump, so the
        // deviation said 7.15e-5, within 1e-3, of a fit 0.01 off. The source's own breaks are measured too now
        BSplineCurve3D curve = Bumped(width, 1, 0.01);
        var approx = new ApproxCurve(curve, 1e-3, C2, 10, 9);
        Assert.True(approx.HasResult);
        Assert.False(approx.IsWithin);
        Assert.InRange(approx.Deviation, 0.009, 0.011);
    }

    // The scopes' recorders are reused (unit A1b-K), one scope at a time each: nested scopes have their own, a scope that
    // ends gives its recorder back empty, reading it after is loud, and a report of an ended use is dropped
    [Fact]
    public void Nested_scopes_have_their_own_recorders_and_a_reused_one_starts_empty()
    {
        InexactFits.Recorder inner;
        using (InexactFits.Scope outer = InexactFits.Watch())
        {
            InexactFits.Scope first = InexactFits.Watch();
            inner = first.Recorded;
            Assert.NotSame(outer.Recorded, inner);
            InexactFits.Report(1, 0.1, "a test's fit");
            Assert.Equal(1, inner.Count);
            Assert.Equal(1, outer.Recorded.Count);
            int ended = inner.Generation;
            first.Dispose();
            Assert.Throws<InvalidOperationException>(() => first.Recorded);
            first.Dispose();   // twice: the recorder is given back once
            inner.Add(ended, 5, 0.1, "a report of the ended use");
            Assert.Equal(0, inner.Count);

            using InexactFits.Scope second = InexactFits.Watch();
            using InexactFits.Scope third = InexactFits.Watch();
            Assert.Same(inner, second.Recorded);
            Assert.NotSame(second.Recorded, third.Recorded);
            Assert.Equal(0, second.Recorded.Count);
            InexactFits.Report(2, 0.1, "another fit");
            Assert.Equal(1, second.Recorded.Count);
            Assert.Equal(1, third.Recorded.Count);
            Assert.Equal(2, outer.Recorded.Count);
        }
    }

    [Fact]
    public void Scopes_on_many_threads_each_hear_their_own_reports()
    {
        int[] wrong = new int[1];
        Parallel.For(0, 64, new ParallelOptions { MaxDegreeOfParallelism = 8 }, k =>
        {
            for (int round = 0; round < 200; round++)
            {
                using InexactFits.Scope outer = InexactFits.Watch();
                int reports = 1 + ((k + round) % 3);
                using (InexactFits.Scope inner = InexactFits.Watch())
                {
                    for (int r = 0; r < reports; r++)
                    {
                        InexactFits.Report(1 + r, 0.1, "a fit");
                    }
                    if (inner.Recorded.Count != reports)
                    {
                        Interlocked.Increment(ref wrong[0]);
                    }
                }
                InexactFits.Report(1, 0.1, "a fit");
                if (outer.Recorded.Count != reports + 1)
                {
                    Interlocked.Increment(ref wrong[0]);
                }
            }
        });
        Assert.Equal(0, wrong[0]);
    }
}
