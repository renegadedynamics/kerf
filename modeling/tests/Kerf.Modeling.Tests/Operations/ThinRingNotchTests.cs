// Lane RH1 (0.13.0): the hang SolidCore's rig found (its case 23062, repro B2). The upper half of a torus R500 r0.5, its
// two edges rounded 0.05, less a notch of radius 0.05 cut 0.25 deep at its rim: the cut was still running at 330 s and
// didn't hear a cancellation. The cause was the walking's step on the rim's round, a face 3,145 long and 0.08 across,
// against the notch's cylinder (the kernel's decisions 89401 and 89402): a section 0.11 long took 1.2 million points,
// and removing its confused points one at a time took time as the square of that.
//
// Every volume here is held against the ring's own closed form, integrated in this file with no kernel code: the ring
// is a solid of revolution whose height above z = 0 at a distance d from the tube's centre circle is known in closed
// form (the tube's circle, and the round's ball where it leaves the flat and meets the tube), and a notch takes, at each
// radius, the arc of that radius inside its circle times that height.
using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Operations;

using Kerf.Modeling;
using static Kerf.Modeling.Operations;

public class ThinRingNotchTests
{
    private const double Major = 500, Tube = 0.5, Round = 0.05;

    private static readonly Alignment Low = new(Align.Minimum, Align.Minimum, Align.Minimum), Standing = new(Align.Center, Align.Center, Align.Minimum);

    // The rounded half ring at s times the size, moved by `at`
    private static Part Ring(double s, Vector3D at)
    {
        Placement move = Placement.Translation(at);
        Part box = Placement.Translation(new Vector3D(-502 * s, -502 * s, -2 * s)) * (Part)new Box(1004 * s, 1004 * s, 2 * s, align: Low);
        Part half = ((Part)new Torus(Major * s, Tube * s)).Subtract(box).Value;
        var rims = half.Edges().Where(e => e.GeometryKind == GeometryKind.Circle && Math.Abs(e.PositionAt(0.3).Z) < 1e-6 * s).ToList();
        Assert.Equal(2, rims.Count);
        return move * Fillet(half, rims, Round * s).Value;
    }

    // A notch of radius n and depth h, standing on z = 0 with its axis dc outside the tube's centre circle (on the y axis)
    private static Part Notch(double s, Vector3D at, double dc, double n, double h) =>
        Placement.Translation(at + new Vector3D(0, (Major + dc) * s, 0)) * (Part)new Cylinder(n * s, h * s, align: Standing);

    // ---- The closed form (lengths as at s = 1) ----

    // The ring's material at a distance d from the tube's centre circle: from Lo to Hi above z = 0 (none where Hi <= Lo).
    // The ball of the round sits on the flat at d0 and touches the tube at dt, a little past its own equator
    private static (double Lo, double Hi) Column(double d)
    {
        double a = Tube, f = Round, d0 = Math.Sqrt((a - f) * (a - f) - f * f), dt = a * d0 / (a - f);
        d = Math.Abs(d);
        if (d <= d0)
        {
            return (0, Math.Sqrt(a * a - d * d));
        }
        if (d > d0 + f)
        {
            return (0, 0);
        }
        double w = Math.Sqrt(Math.Max(0, f * f - (d - d0) * (d - d0)));
        return d <= dt ? (f - w, Math.Sqrt(a * a - d * d)) : (f - w, f + w);
    }

    private static readonly double[] GaussX =
    [
        -0.9894009349916499, -0.9445750230732326, -0.8656312023878318, -0.7554044083550030, -0.6178762444026438, -0.4580167776572274,
        -0.2816035507792589, -0.0950125098376374, 0.0950125098376374, 0.2816035507792589, 0.4580167776572274, 0.6178762444026438,
        0.7554044083550030, 0.8656312023878318, 0.9445750230732326, 0.9894009349916499,
    ];

    private static readonly double[] GaussW =
    [
        0.0271524594117541, 0.0622535239386479, 0.0951585116824928, 0.1246289712555339, 0.1495959888165767, 0.1691565193950025,
        0.1826034150449236, 0.1894506104550685, 0.1894506104550685, 0.1826034150449236, 0.1691565193950025, 0.1495959888165767,
        0.1246289712555339, 0.0951585116824928, 0.0622535239386479, 0.0271524594117541,
    ];

    // The integral of g over [x0, x1] with x = mid + half·sin(πt/2), so that a square root at either end is smooth in t:
    // 64 panels of 16 Gauss points
    private static double Integral(Func<double, double> g, double x0, double x1)
    {
        if (x1 <= x0)
        {
            return 0;
        }
        const int panels = 64;
        double mid = (x0 + x1) / 2, half = (x1 - x0) / 2, sum = 0;
        for (int p = 0; p < panels; p++)
        {
            double t0 = -1 + 2.0 * p / panels, t1 = -1 + 2.0 * (p + 1) / panels;
            for (int k = 0; k < 16; k++)
            {
                double t = (t0 + t1) / 2 + (t1 - t0) / 2 * GaussX[k];
                sum += GaussW[k] * (t1 - t0) / 2 * g(mid + half * Math.Sin(Math.PI * t / 2)) * half * Math.PI / 2 * Math.Cos(Math.PI * t / 2);
            }
        }
        return sum;
    }

    // [from, to] cut where the column's formula changes
    private static double[] Pieces(double from, double to)
    {
        double a = Tube, f = Round, d0 = Math.Sqrt((a - f) * (a - f) - f * f), dt = a * d0 / (a - f);
        var cuts = new List<double> { from, to };
        foreach (double d in new[] { 0.0, d0, dt, d0 + f })
        {
            foreach (int side in new[] { -1, 1 })
            {
                double x = Major + side * d;
                if (x > from && x < to)
                {
                    cuts.Add(x);
                }
            }
        }
        cuts.Sort();
        return [.. cuts];
    }

    private static double Sum(double from, double to, Func<double, double> g)
    {
        double[] pieces = Pieces(from, to);
        double sum = 0;
        for (int i = 1; i < pieces.Length; i++)
        {
            sum += Integral(g, pieces[i - 1], pieces[i]);
        }
        return sum;
    }

    // The rounded half ring: each radius's circle times its height
    private static double RingVolume() => Sum(Major - Tube, Major + Tube, rho =>
    {
        (double lo, double hi) = Column(rho - Major);
        return 2 * Math.PI * rho * Math.Max(0, hi - lo);
    });

    // What the notch holds of it: at each radius, the arc inside the notch's circle times the height below the notch's top
    private static double NotchVolume(double dc, double n, double h)
    {
        double c = Major + dc;
        return Sum(c - n, c + n, rho =>
        {
            (double lo, double hi) = Column(rho - Major);
            double half = Math.Acos(Math.Clamp((rho * rho + c * c - n * n) / (2 * rho * c), -1, 1));
            return 2 * half * rho * Math.Max(0, Math.Min(hi, h) - lo);
        });
    }

    // The closed form against the figures the rig's own references give for its case (SolidCore's `expected`), which were
    // worked out apart from this file: the ring 1229.7131450557, the ring less the notch 1229.7126763654
    [Fact]
    public void The_closed_form_is_the_rigs()
    {
        Assert.Equal(1229.7131450557, RingVolume(), 1e-9);
        // The rig's notch is 3.2e-5 of itself larger than this file's, 1.5e-8 of volume (the cut made here is within 2.5e-6
        // of this file's)
        Assert.Equal(1229.7126763654, RingVolume() - NotchVolume(0.5, 0.05, 0.25), 2e-8);
    }

    // The notches: the rig's own, and its near misses on every side. Radius a little less and more, and twice; the axis
    // inside and outside the rim, on the inner rim, and on the tube's crest, clear of both rounds; a notch lower than the
    // round's top, and one just over and just under the height of the tube there
    public static TheoryData<double, double, double> Notches => new()
    {
        { 0.5, 0.05, 0.25 },
        { 0.5, 0.049, 0.25 },
        { 0.5, 0.051, 0.25 },
        { 0.5, 0.1, 0.25 },
        { 0.45, 0.05, 0.25 },
        { 0.55, 0.05, 0.25 },
        { 0.47, 0.05, 0.25 },
        { -0.5, 0.05, 0.25 },
        { 0.0, 0.05, 0.75 },
        { 0.5, 0.05, 0.03 },
        { 0.5, 0.05, 0.2 },
        { 0.5, 0.05, 0.23 },
    };

    private static void Cut(double s, Vector3D at, double dc, double n, double h, double notchWithin = 1e-3)
    {
        Part ring = Ring(s, at);
        double cube = s * s * s, ringWant = RingVolume() * cube, notchWant = NotchVolume(dc, n, h) * cube;
        Assert.Equal(ringWant, ring.Volume, 1e-9 * ringWant);

        // A guard against the hang, not a measure of the cost: the cut never ended before (still running at 330 s). The
        // slowest case here, the notch of radius 0.049, takes 46 to 93 s with the machine busy, and the load factor, a
        // short piece of arithmetic timed as the cut starts, doesn't see that load: a bound of 60 s failed on it
        TimeSpan bound = LoadFactor.Stretched(TimeSpan.FromSeconds(300));
        var watch = System.Diagnostics.Stopwatch.StartNew();
        Result<Part> cut = ring.Subtract(Notch(s, at, dc, n, h));
        Assert.True(watch.Elapsed < bound, $"the cut took {watch.Elapsed.TotalSeconds:F1} s against {bound.TotalSeconds:F1} s");
        Assert.True(cut.IsSuccess, cut.Error?.Message);
        Assert.True(cut.Value.IsValid);
        Assert.Single(cut.Value.Solids());

        // The whole to 1e-9 of itself, and what was taken to a thousandth of the notch: the notch is 4e-7 of the ring
        // (measured: within 2.8e-4 of the notch in every case at the rig's size and place)
        Assert.Equal(ringWant - notchWant, cut.Value.Volume, 1e-9 * ringWant);
        Assert.Equal(notchWant, ring.Volume - cut.Value.Volume, notchWithin * notchWant);
    }

    [Theory]
    [MemberData(nameof(Notches))]
    public void A_notch_in_the_rims_round_is_cut(double dc, double n, double h) => Cut(1, default, dc, n, h);

    // A thousand times the size, and far from the origin. There the ring's own measured volume is off its closed form by
    // 1.2e-10 of itself, a third of a thousandth of the notch, so the notch is held to five thousandths (measured: 1.1e-3).
    // A thousandth of the size is not here: there the notch's cylinder, of radius 5e-5, against the tube's torus gives
    // section lines 4.8e-5 off the faces, on this lane's base as after it, and the cut comes back with nothing taken (the
    // lane's hand-over has it as an open finding; the walking this lane changed is tested at that size in the kernel)
    [Theory]
    [InlineData(1e3, 0, 0, 0)]
    [InlineData(1, 12345, -6789, 4321)]
    [InlineData(1e3, 1.2e6, -3.4e6, 5.6e5)]
    public void The_rigs_notch_is_cut_at_other_sizes_and_places(double s, double x, double y, double z) =>
        Cut(s, new Vector3D(x, y, z), 0.5, 0.05, 0.25, 5e-3);

    // Never hang Swarf: the cut stops when asked. A limit of a tick has passed as its scope opens (the kernel's decision
    // 97501), so the first check the cut reaches ends it; the checks in the loops it sat in are the kernel's tests'
    [Fact]
    public void The_cut_hears_a_time_limit()
    {
        Part ring = Ring(1, default), notch = Notch(1, default, 0.5, 0.05, 0.25);
        using (Cancellation.Within(TimeSpan.FromTicks(1)))
        {
            Assert.Throws<TimeLimitExceededException>(() => ring.Subtract(notch));
        }
    }
}
