// Derived from build123d (Apache-2.0), changed: see NOTICE.md in this folder.
namespace Kerf.Modeling.Tests.Examples.Build123d;

/// <summary>
/// The ported models' volumes worked out without Kerf or OCCT: from the drawings' and scripts' dimensions, by
/// decomposing each model into pieces whose volumes are known exactly (prisms, cylinders, Pappus's theorem for
/// anything turned about an axis), and, where a piece has no closed form, by Gauss–Legendre integration of an exact
/// integrand written here. Each figure names the pieces it adds and takes away, so a reader can check it by hand.
/// </summary>
internal static class Independent
{
    private const double Pi = Math.PI;

    /// <summary>The area of a fillet's spandrel: the square of side r less the quarter disc inside it.</summary>
    public static double Spandrel(double r) => r * r * (1 - Pi / 4);

    /// <summary>How far a spandrel's centroid lies from the corner along each leg: r(10 − 3π)/(12 − 3π).</summary>
    public static double SpandrelCentroid(double r) => r * (10 - 3 * Pi) / (12 - 3 * Pi);

    /// <summary>
    /// The area a fillet of radius r adds to (or takes from) a corner whose two sides meet at <paramref name="angle"/>
    /// degrees (90 for a square corner): the kite between the corner and the circle's centre less the sector inside it.
    /// </summary>
    public static double CornerFillet(double r, double angle)
    {
        double half = angle * Pi / 360, t = r / Math.Tan(half);
        return r * t - r * r * (Pi - 2 * half) / 2;
    }

    // 30-point Gauss–Legendre nodes and weights, found by Newton's method on the Legendre polynomial
    private static readonly (double[] X, double[] W) Rule = Legendre(30);

    private static (double[] X, double[] W) Legendre(int n)
    {
        var xs = new double[n];
        var ws = new double[n];
        for (int i = 0; i < n; i++)
        {
            double x = Math.Cos(Pi * (i + 0.75) / (n + 0.5)), dp = 0;
            for (int iteration = 0; iteration < 100; iteration++)
            {
                double p0 = 1, p1 = x;
                for (int k = 2; k <= n; k++)
                    (p0, p1) = (p1, ((2 * k - 1) * x * p1 - (k - 1) * p0) / k);
                dp = n * (x * p1 - p0) / (x * x - 1);
                double dx = p1 / dp;
                x -= dx;
                if (Math.Abs(dx) < 1e-16)
                    break;
            }
            xs[i] = x;
            ws[i] = 2 / ((1 - x * x) * dp * dp);
        }
        return (xs, ws);
    }

    /// <summary>∫ f from a to b: 30-point Gauss–Legendre on each of <paramref name="panels"/> equal panels.</summary>
    public static double Integrate(Func<double, double> f, double a, double b, int panels = 64)
    {
        double h = (b - a) / panels, sum = 0;
        for (int j = 0; j < panels; j++)
        {
            double c = a + (j + 0.5) * h;
            for (int i = 0; i < Rule.X.Length; i++)
                sum += Rule.W[i] * f(c + 0.5 * h * Rule.X[i]);
        }
        return sum * 0.5 * h;
    }

    /// <summary>
    /// ∫ f from a to b where f behaves as √(x − a) near a: substituting x = a + t² makes the integrand smooth.
    /// </summary>
    public static double IntegrateSqrtStart(Func<double, double> f, double a, double b, int panels = 64) =>
        Integrate(t => 2 * t * f(a + t * t), 0, Math.Sqrt(b - a), panels);

    /// <summary>∫ f from a to b where f behaves as √(b − x) near b: substituting x = b − t².</summary>
    public static double IntegrateSqrtEnd(Func<double, double> f, double a, double b, int panels = 64) =>
        Integrate(t => 2 * t * f(b - t * t), 0, Math.Sqrt(b - a), panels);

    /// <summary>The root of a continuous g in [a, b] where it changes sign, by bisection to the last bit.</summary>
    public static double Root(Func<double, double> g, double a, double b)
    {
        double ga = g(a);
        for (int i = 0; i < 200 && b - a > 1e-15 * Math.Max(1, Math.Abs(a)); i++)
        {
            double m = (a + b) / 2, gm = g(m);
            if (Math.Sign(gm) == Math.Sign(ga)) (a, ga) = (m, gm);
            else b = m;
        }
        return (a + b) / 2;
    }

    /// <summary>Party Pack 01-01, the bearing bracket.</summary>
    public static double BearingBracket()
    {
        double slot = 78 * 12 + Pi * 6 * 6;                         // the 90 by 12 slot through the plate
        double plate = 115 * 50 * 15 - slot * 15;
        double tab = 12 * (52 * 27 + Pi * 26 * 26 / 2);              // each upright, above the plate: 52 wide to 42, then R26
        double foot = 12 * Spandrel(9);                              // the R9 at each upright's foot, 12 long
        double hole = Pi * 12 * 12 * (12 - 4) + Pi * 17 * 17 * 4;    // ⌀24 through each upright, ⌀34 counterbore 4 deep
        double rightCorners = 2 * 15 * Spandrel(6);                  // the plan's R6 corners at x = 57.5, through the plate
        // The R6 corners at x = -57.5 cut the uprights too, whose top there is 42 + √(26² − (x + 31.5)²); u is the
        // distance in from the end, and the corner's spandrel is 6 − √(u(12 − u)) long at u
        double leftCorner = IntegrateSqrtStart(u => (6 - Math.Sqrt(u * (12 - u))) * (42 + Math.Sqrt(u * (52 - u))), 0, 6);
        // The channel underneath: 18 wide at the bottom, sides at 60 degrees, 8 high, the whole length, less where the
        // slot already is
        double channel = 115 * (18 + 8 / Math.Tan(Pi / 3)) * 8 - 8 * slot;
        return plate + 2 * (tab + foot - hole) - rightCorners - 2 * leftCorner - channel;
    }

    /// <summary>Party Pack 01-03, the C clamp base.</summary>
    public static double CClampBase()
    {
        // Half of the R18-cornered 68 by 95 plan, less half of the R7-cornered 36 by 63 inside it, 16 thick
        double plan = (68 * 95 - 4 * Spandrel(18) - (36 * 63 - 4 * Spandrel(7))) / 2;
        double r2 = 8 * 8;
        // Each boss's half on x < 0 where it lies along the plate (18 and 14 long), and the longer boss's 9 beyond the plate
        double bosses = Pi * r2 * 18 / 2 + Pi * r2 * 14 / 2 + Pi * r2 * 9;
        // The ⌀5.5 hole through both bosses (23 and 18 of material), and the 90-degree countersink from ⌀11.2 at its start
        double rh = 5.5 / 2, rc = 11.2 / 2, sink = rc - rh;
        double hole = Pi * rh * rh * (23 + 18) + (Pi * sink / 3 * (rc * rc + rc * rh + rh * rh) - Pi * rh * rh * sink);
        return plan * 16 + bosses - hole;
    }

    /// <summary>Party Pack 01-04, the angle bracket.</summary>
    public static double AngleBracket()
    {
        double column = Pi * 19 * 19 * 20 + Pi * 13 * 13 * 8 - Pi * 8 * 8 * 28;
        double arm = 61 * 38 * 7 - Pi * 19 * 19 / 2 * 7;               // the arm, 38 wide once cut back, less where it is in the column
        double block = 10 * 38 * 23;
        // The R4 round the column's foot on the arm, kept where |y| ≤ 19: at radius ρ the spandrel is 4 − √(16 − (ρ − 23)²)
        // high and spans the angle 2 asin(19/ρ)
        double foot = IntegrateSqrtStart(rho => 2 * rho * Math.Asin(Math.Min(1, 19 / rho)) * (4 - Math.Sqrt(Math.Max(0, (rho - 19) * (27 - rho)))), 19, 23);
        double outerRound = 38 * Spandrel(10), innerRound = 38 * Spandrel(5);
        // The two slots in the end, within the block (z from -23 to 0): their straight part to the upper centre at -15, and
        // the half circle above it
        double slot1 = 18 * 8 + Pi * 9 * 9 / 2, slot2 = 12 * 8 + Pi * 6 * 6 / 2;
        return column + arm + block + foot - outerRound + innerRound - slot1 * 5 - slot2 * (10 - 5);
    }

    /// <summary>
    /// Party Pack 01-05, the paste sleeve. Each loft joins two slots edge for edge, so at a fraction s of its height its
    /// section is again a slot, with the centres' half-spacing c and radius r taken linearly from s; the ring between the
    /// outer and the inner slot then has area 4c(ro − ri) + π(ro² − ri²), linear in s, and its mean is its value halfway.
    /// </summary>
    public static double PasteSleeve()
    {
        static double Ring(double c, double ri, double t) => 4 * c * t + Pi * ((ri + t) * (ri + t) - ri * ri);
        double loft = 103 * Ring((3.5 + 28) / 2, (19 + 2) / 2.0, 3);
        return loft + 30 * Ring(3.5, 19, 3);
    }

    /// <summary>Party Pack 01-08, the tie plate.</summary>
    public static double TiePlate()
    {
        // The plan: a 122 by 162 rectangle and a 66 by 190 slot at each side, centred 61 out; each slot overlaps the
        // rectangle for x from 28 to 61, fully up to the end circles' centres at y = ±62 and inside them beyond
        static double Quarter(double t, double r) => t / 2 * Math.Sqrt(r * r - t * t) + r * r / 2 * Math.Asin(t / r);
        double slot = 66 * 124 + Pi * 33 * 33;
        double overlap = 33 * 124 + 2 * Quarter(19, 33);
        double plan = 122 * 162 + 2 * (slot - overlap) - 4 * Pi * 14.5 * 14.5 - Pi * 42 * 42;
        // Each lug: 8 wide over the sloping part of its profile (x from 45 to 85) and 20 over the rest, less the ⌀11 hole,
        // and less the 11 high part of it inside the plate (x from 45 to 94)
        double lug = 8 * (40 * 11 + 19 * 20) + 20 * (40 * 30 - Pi * 5.5 * 5.5) - 11 * (8 * 40 + 20 * 9);
        return plan * 16 + 2 * lug;
    }

    /// <summary>Party Pack 01-09, the corner tie.</summary>
    public static double CornerTie()
    {
        double baseplate = (69 * 75 - 2 * Spandrel(17)) * 13 - 2 * (Pi * 4 * 4 * (13 - 4) + Pi * 7.5 * 7.5 * 4);
        // The upright's profile: the polygon from the base out to the tangent points and in to the boss's centre, and the
        // boss's 105-degree sector above the two radii (its tangents touch it at 37.5 degrees from the vertical)
        double a = 37.5 * Pi / 180;
        double tx = 15 * Math.Cos(a), ty = 45 + 15 * Math.Sin(a);
        double down = (37.5 - tx) / Math.Sin(a) * Math.Cos(a);          // the tangent line falls this far to x = 37.5
        double yi = ty - down;
        Point2[] polygon = [new(0, 0), new(37.5, 0), new(37.5, yi), new(tx, ty), new(0, 45), new(-tx, ty), new(-37.5, yi), new(-37.5, 0)];
        double upright = (Shoelace(polygon) + 105.0 / 360 * Pi * 15 * 15 - Pi * 6 * 6) * 13 - 13 * 13 * 75;
        // The 45-degree flange: 45√2 − 37.5 straight and a half circle of R37.5, less its ⌀33 hole, 6 thick; the
        // triangle joining its end to the upright (area 18); and the R16 in the 135-degree corner above it
        double flange = ((45 * Math.Sqrt(2) - 37.5) * 75 + Pi * 37.5 * 37.5 / 2 - Pi * 16.5 * 16.5) * 6;
        return baseplate + upright + flange + 18 * 75 + CornerFillet(16, 135) * 75;
    }

    public readonly record struct Point2(double X, double Y);

    /// <summary>The area of a simple polygon, counter-clockwise positive.</summary>
    public static double Shoelace(IReadOnlyList<Point2> p)
    {
        double sum = 0;
        for (int i = 0; i < p.Count; i++)
        {
            Point2 a = p[i], b = p[(i + 1) % p.Count];
            sum += a.X * b.Y - b.X * a.Y;
        }
        return sum / 2;
    }

    /// <summary>Boxes on faces: a 3 cube with a 1 by 2 by 0.1 box on each face, each wholly on its face.</summary>
    public static double BoxesOnFaces() => 27 + 6 * (1 * 2 * 0.1);

    /// <summary>
    /// Multiple workplanes: a 5 by 5 by 1 plate less the two R1.8 spheres centred on its faces. Inside the plate each
    /// sphere fills π(R²h − h³/3) with h = 1, and the two overlap in 2π∫₀^½ (R² − (z + ½)²) dz.
    /// </summary>
    public static double MultipleWorkplanes()
    {
        const double r2 = 1.8 * 1.8;
        double one = Pi * (r2 - 1.0 / 3), both = 2 * Pi * (r2 * 0.5 - (1 - 0.125) / 3);
        return 25 - (2 * one - both);
    }

    /// <summary>
    /// The Lego brick: the walls' frame (48 by 16 less 45 by 13), the ribs left on the walls' insides by the bars (two
    /// across the ends, six along the sides, each 0.6 by 0.3), the five hollow posts, 8.4 high; the 1.2 top; twelve pips.
    /// </summary>
    public static double Lego()
    {
        double band = 45.6 * 13.6 - 45 * 13, ribs = 2 * 2 * 0.3 * 0.6 + 6 * 2 * 0.6 * 0.3;
        double plan = 48 * 16 - 45 * 13 - (band - ribs) + 5 * Pi * (3.25 * 3.25 - 2.4 * 2.4);
        return plan * 8.4 + 48 * 16 * 1.2 + 12 * Pi * 2.4 * 2.4 * 1.8;
    }

    /// <summary>
    /// The circuit board: 70 by 30 by 3, less 25 whole ⌀2 holes and 31 halves on its edges (the ones under the four ⌀4
    /// holes counted once, in those), and the four ⌀4 holes.
    /// </summary>
    public static double CircuitBoard() => 3 * (70 * 30 - Pi * (25 + 31 / 2.0) - 4 * Pi * 4);

    /// <summary>
    /// The DIN rail: the top-hat section (48 mm² as drawn), four inside corners filled with R0.8 and four outside ones
    /// cut with R1.8, a metre long, less 39 slots 15 by 6.2 through the 1 thick top.
    /// </summary>
    public static double DinRail() => (48 + 4 * Spandrel(0.8) - 4 * Spandrel(1.8)) * 1000 - 39 * ((15 - 6.2) * 6.2 + Pi * 3.1 * 3.1);

    /// <summary>The pillow block: the R5-cornered 80 by 60 plate, 10 thick, less the bearing's counterbore and four screws'.</summary>
    public static double PillowBlock() =>
        (80 * 60 - 4 * Spandrel(5)) * 10 - (Pi * 4 * 4 * (10 - 7) + Pi * 11 * 11 * 7) - 4 * (Pi * 1.5 * 1.5 * (10 - 3) + Pi * 3 * 3 * 3);

    /// <summary>The spring: a ⌀0.6 circle swept square to ten turns of a helix of radius 2 and pitch 1 (Pappus: area times length).</summary>
    public static double Spring() => Pi * 0.3 * 0.3 * 10 * Math.Sqrt(16 * Pi * Pi + 1);

    /// <summary>The platonic solids with circumradius ½, by edge length a: in build123d's order 4, 6, 8, 12 and 20 faces.</summary>
    public static double Platonic(int index)
    {
        const double r = 0.5;
        double s5 = Math.Sqrt(5);
        return index switch
        {
            0 => Math.Pow(r * 4 / Math.Sqrt(6), 3) / (6 * Math.Sqrt(2)),
            1 => Math.Pow(2 * r / Math.Sqrt(3), 3),
            2 => 4.0 / 3 * r * r * r,
            3 => (15 + 7 * s5) / 4 * Math.Pow(4 * r / (Math.Sqrt(3) * (1 + s5)), 3),
            _ => 5 * (3 + s5) / 12 * Math.Pow(4 * r / Math.Sqrt(10 + 2 * s5), 3),
        };
    }

    /// <summary>
    /// The heat exchanger's tubes: build123d's HexLocations(3.5, 20, 20) (columns 3d/4 apart, rows d√3/2, d the
    /// hexagon's diagonal 4r/√3, odd columns half a row up, the whole centred), kept within 45 of the axis.
    /// </summary>
    public static int HeatExchangerTubes()
    {
        double d = 4 * 3.5 / Math.Sqrt(3), xs = 3 * d / 4, ys = d * Math.Sqrt(3) / 2;
        var points = new List<(double X, double Y)>();
        for (int x = 0; x < 20; x++)
            for (int y = 0; y < 20; y++)
                points.Add((xs * x, ys * y + (x % 2 == 0 ? ys / 2 : ys)));
        double cx = (points.Min(p => p.X) + points.Max(p => p.X)) / 2, cy = (points.Min(p => p.Y) + points.Max(p => p.Y)) / 2;
        return points.Count(p => Math.Sqrt((p.X - cx) * (p.X - cx) + (p.Y - cy) * (p.Y - cy)) < 45);
    }

    /// <summary>
    /// The heat exchanger's fillets, both halves: on each tube, an R⅔ ring round its ⌀5 outside where it leaves the tube
    /// plate, whose volume by Pappus is 2π(2.5 + x̄) times the spandrel's area.
    /// </summary>
    public static double HeatExchangerFillets(int tubes)
    {
        const double r = 2.0 / 3;
        return 2 * tubes * 2 * Pi * (2.5 + SpandrelCentroid(r)) * Spandrel(r);
    }

    /// <summary>
    /// Intersecting pipes: a 10 cube bored ⌀8 from each face to its centre, which removes the union of three square
    /// cylinders within the cube (3 cylinders − 3 bicylinders 16r³/3 + the tricylinder 8(2 − √2)r³); six pipes ⌀9/⌀8 10
    /// long; and on each pipe R0.2 rounds by Pappus: added at its foot (radius 4.5 + x̄), taken off its outer (4.5 − x̄)
    /// and inner (4 + x̄) rims.
    /// </summary>
    public static double IntersectingPipes()
    {
        const double r = 4;
        double bores = 3 * Pi * r * r * 10 - 3 * 16 * r * r * r / 3 + 8 * (2 - Math.Sqrt(2)) * r * r * r;
        double pipes = 6 * Pi * (4.5 * 4.5 - 4 * 4) * 10;
        double x = SpandrelCentroid(0.2), a = Spandrel(0.2);
        double rounds = 6 * 2 * Pi * a * ((4.5 + x) - (4.5 - x) - (4 + x));
        return 1000 - bores + pipes + rounds;
    }

    /// <summary>
    /// Party Pack 01-06, the bearing jig, as build123d's script builds it (<paramref name="r12"/> false: its R12 lands on a
    /// vertex where a side runs smoothly into an arc, and is skipped) or as the drawing shows it, with the R12 in the
    /// 135-degree corners where the 45-degree sides meet the straight ones.
    /// </summary>
    public static double BearingJig(bool r12)
    {
        // The outline's right half, in the sketch's own coordinates (the boss's centre at (0, 15)): a polygon through
        // the top, the R10 arc's ends, the corner, the straight side and the bottom, plus the two arcs' segments
        double e = 10 / Math.Sqrt(2), corner = 59 - e - (22 + e - 15);
        Point2[] half = [new(0, 69), new(22, 69), new(22 + e, 59 - e), new(15, corner), new(15, 15), new(0, 0)];
        double outline = 2 * (Math.Abs(Shoelace(half)) + 50 * (3 * Pi / 4 - Math.Sin(3 * Pi / 4)) + 112.5 * (Pi / 2 - 1));
        if (r12)
            outline += 2 * CornerFillet(12, 135);
        // The keyway: 4 wide up to 9 above the boss's centre, beyond the ⌀12 bore
        double keyway = 36 - 2 * (Math.Sqrt(32) + 18 * Math.Asin(1.0 / 3));
        double bore = Pi * 6 * 6 + keyway;
        double plate = (outline - 2 * Pi * 6.5 * 6.5 - bore) * 22;
        double boss = (Pi * 15 * 15 - bore) * 14;
        // The R6 round where the boss leaves the plate, kept only where the outline is (|x| ≤ 15, above the boss's
        // centre): at radius ρ the spandrel is 6 − √(36 − (ρ − 21)²) deep and spans π − 2 acos(15/ρ)
        double round = IntegrateSqrtStart(rho => rho * (Pi - 2 * Math.Acos(Math.Min(1, 15 / rho))) * (6 - Math.Sqrt(Math.Max(0, (rho - 15) * (27 - rho)))), 15, 21);
        // The 42 deep slot, 10 wide, takes the outline above y = 27 (the top 42) out of the plate's middle
        double top = 2 * (Math.Abs(Shoelace([new Point2(0, 69), new(22, 69), new(22 + e, 59 - e), new(15, corner), new(15, 27), new(0, 27)]))
                          + 50 * (3 * Pi / 4 - Math.Sin(3 * Pi / 4)));
        if (r12)
            top += 2 * CornerFillet(12, 135);
        double slot = (top - 2 * Pi * 6.5 * 6.5) * 10;
        return plate + boss + round - slot;
    }

    /// <summary>
    /// The region a fillet of radius r cuts from a corner C whose sides leave along d1 and d2: its area and its first
    /// moment ∫x dA, from the kite C, T1, O, T2 less the sector at the circle's centre O.
    /// </summary>
    public static (double Area, double MomentX) CornerRegion(Point2 c, Point2 d1, Point2 d2, double r)
    {
        static Point2 Unit(Point2 v) { double l = Math.Sqrt(v.X * v.X + v.Y * v.Y); return new(v.X / l, v.Y / l); }
        d1 = Unit(d1);
        d2 = Unit(d2);
        double half = Math.Acos(d1.X * d2.X + d1.Y * d2.Y) / 2, t = r / Math.Tan(half), h = r / Math.Sin(half);
        Point2 b = Unit(new(d1.X + d2.X, d1.Y + d2.Y));
        Point2 t1 = new(c.X + t * d1.X, c.Y + t * d1.Y), t2 = new(c.X + t * d2.X, c.Y + t * d2.Y), o = new(c.X + h * b.X, c.Y + h * b.Y);
        Point2[] kite = [c, t1, o, t2];
        double kiteArea = Math.Abs(Shoelace(kite)), kiteMoment = Math.Abs(MomentX(kite));
        double beta = Pi - 2 * half, sectorArea = r * r * beta / 2, reach = 4 * r * Math.Sin(beta / 2) / (3 * beta);
        double sectorX = o.X - reach * b.X;
        return (kiteArea - sectorArea, kiteMoment - sectorArea * sectorX);
    }

    /// <summary>∫x dA over a simple polygon, counter-clockwise positive.</summary>
    public static double MomentX(IReadOnlyList<Point2> p)
    {
        double sum = 0;
        for (int i = 0; i < p.Count; i++)
        {
            Point2 a = p[i], b = p[(i + 1) % p.Count];
            sum += (a.X + b.X) * (a.X * b.Y - b.X * a.Y);
        }
        return sum / 6;
    }

    /// <summary>
    /// Party Pack 01-02, the post cap, but for the two R1 blends where the handle meets the body: the revolved body
    /// (a 24.5 cylinder to 40, an elliptical crown to 48 and a ⌀9 stem), less the revolved cavity (a trapezoid with an R3
    /// corner), and the handle where it lies outside the body. The handle is an elliptical tube (semi-axes 2 in its
    /// plane, 5 across) half way round an R17 circle centred at x = −15, z = 20; its volume outside the cylinder ρ = 24.5
    /// is integrated over the tube's angle θ and its section's in-plane coordinate a, the coordinate b across it in
    /// closed form.
    /// </summary>
    public static double PostCapWithoutBlends()
    {
        // ∫₀^24.5 x·top(x) dx: 48 over the stem, then 40 + 8√(1 − u²) with x = 4.5 + 20u
        double moment = 48 * 4.5 * 4.5 / 2 + 20 * (24.5 * 24.5 - 4.5 * 4.5) + 8 * 20 * (4.5 * Pi / 4 + 20.0 / 3);
        double body = 2 * Pi * moment;

        double topX = 21 + 37 * Math.Cos(94 * Pi / 180) / Math.Sin(94 * Pi / 180);
        Point2[] trapezoid = [new(0, 0), new(21, 0), new(topX, 37), new(0, 37)];
        var corner = CornerRegion(new(topX, 37), new(-1, 0), new(21 - topX, -37), 3);
        double cavity = 2 * Pi * (MomentX(trapezoid) - corner.MomentX);

        double handle = Integrate(theta => Integrate(a =>
        {
            double x = -15 + (17 + 2 * a) * Math.Cos(theta), across = Math.Sqrt(Math.Max(0, 1 - a * a));
            double inside = x * x >= 24.5 * 24.5 ? 0 : Math.Sqrt(24.5 * 24.5 - x * x) / 5;
            return 10 * (17 + 2 * a) * 2 * Math.Max(0, across - inside);
        }, -1, 1, 60), Pi / 2, 3 * Pi / 2, 60);
        return body - cavity + handle;
    }

    /// <summary>
    /// Party Pack 01-07, the flanged hub. Turned: the flange, hub and boss less the cavity and the bore, and five R3 rounds
    /// by Pappus (two taken off convex rims, three added in corners). Six counterbored holes. Three ribs: each is the
    /// slab under its 45-degree top, widening at 10 degrees a side with depth d below it, cut at z = 25 and x = 16.5,
    /// less the part of it inside the boss and the boss's round.
    /// </summary>
    public static double FlangedHub()
    {
        double turned = Pi * (65 * 65 * 8 + 42 * 42 * 17 + 17.5 * 17.5 * 27 - 36.5 * 36.5 * 18 - 10 * 10 * (52 - 18));
        double a = Spandrel(3), x = SpandrelCentroid(3);
        double rounds = 2 * Pi * a * (-(65 - x) + (42 + x) + (36.5 - x) - (42 - x) + (17.5 + x));
        double holes = 6 * (Pi * 3 * 3 * (8 - 4) + Pi * 6.5 * 6.5 * 4);

        // The rib's frame: its top plane passes through (x0, z0) with the slope 45 degrees, u along it (inwards and up),
        // d square to it (inwards and down); x = x0 − (u + d)/√2, z = z0 + (u − d)/√2
        double s2 = Math.Sqrt(2), x0 = 10 + 21.9 / s2, z0 = 18 + 21.9 / s2, tan10 = Math.Tan(10 * Pi / 180);
        double uLow(double d) => d - (z0 - 25) * s2;       // z ≥ 25
        double uHigh(double d) => (x0 - 16.5) * s2 - d;    // x ≥ 16.5
        double deepest = ((x0 - 16.5) * s2 + (z0 - 25) * s2) / 2;
        double rib = Integrate(d => (uHigh(d) - uLow(d)) * (3 + 2 * d * tan10), 0, deepest);
        // What of it the boss and its round already fill: at height z the material reaches out to R(z)
        double reach(double z) => z >= 28 ? 17.5 : 20.5 - Math.Sqrt(Math.Max(0, 9 - (28 - z) * (28 - z)));
        // At height z the overlap's half-width across the rib is min(w, √(r² − x²)): the rib's, w, growing with depth,
        // or the material's. Each inner integral is split where the two are equal, and runs to x = r with t² from it
        // where the material's circle bounds it; the outer one is split at z = 28 (the round's top) and where the
        // rib's top crosses x = 17.5, and starts with t² from z = 25, where the round's profile is square to the hub
        double across(double z)
        {
            double r = reach(z), top = Math.Min(r, x0 + z0 - z);
            if (top <= 16.5)
                return 0;
            double w(double xx) => 1.5 + ((x0 - xx) - (z - z0)) / s2 * tan10;
            double m(double xx) => Math.Sqrt(Math.Max(0, r * r - xx * xx));
            Func<double, double> f = xx => 2 * Math.Min(w(xx), m(xx));
            double kink = w(16.5) < m(16.5) && w(top) > m(top) ? Root(xx => w(xx) - m(xx), 16.5, top) : top;
            double first = Integrate(f, 16.5, kink, 8);
            if (kink >= top)
                return first;
            return first + (top == r ? IntegrateSqrtEnd(f, kink, top, 8) : Integrate(f, kink, top, 8));
        }
        double bend = x0 + z0 - 17.5, apex = x0 + z0 - 16.5;
        double inside = IntegrateSqrtStart(across, 25, 28, 64) + Integrate(across, 28, bend, 64) + Integrate(across, bend, apex, 64);
        return turned + rounds - holes + 3 * (rib - inside);
    }

    /// <summary>A piece of a closed plane boundary: a line, or an arc about a centre from one angle to another (radians).</summary>
    public abstract record Piece
    {
        public sealed record Segment(Point2 From, Point2 To) : Piece;
        public sealed record Arc(Point2 Centre, double Radius, double From, double To) : Piece;
    }

    /// <summary>
    /// The area and the first moment ∫x dA of the region a closed boundary of lines and arcs encloses, by Green's
    /// theorem (area ½∮(x dy − y dx), moment ∮ x²/2 dy), counter-clockwise positive.
    /// </summary>
    public static (double Area, double MomentX) Region(IEnumerable<Piece> boundary)
    {
        double area = 0, moment = 0;
        foreach (Piece piece in boundary)
        {
            switch (piece)
            {
                case Piece.Segment(var a, var b):
                    area += (a.X * b.Y - b.X * a.Y) / 2;
                    moment += (b.Y - a.Y) / 6 * (a.X * a.X + a.X * b.X + b.X * b.X);
                    break;
                case Piece.Arc(var c, var r, var t0, var t1):
                    area += (r * (c.X * (Math.Sin(t1) - Math.Sin(t0)) - c.Y * (Math.Cos(t1) - Math.Cos(t0))) + r * r * (t1 - t0)) / 2;
                    moment += Integrate(t => 0.5 * Math.Pow(c.X + r * Math.Cos(t), 2) * r * Math.Cos(t), t0, t1, 8);
                    break;
            }
        }
        return (area, moment);
    }

    /// <summary>
    /// Challenge 23-T-24, the curved support, from its sections: below z = 11 the hull of the two bases; above it the
    /// ⌀55 post to 60, the ⌀30 foot to 32, and the 11 wide bridge's profile where it lies outside them; less the two holes.
    /// </summary>
    public static double CurvedSupport()
    {
        double sin8 = Math.Sin(8 * Pi / 180), cos8 = Math.Cos(8 * Pi / 180), tan8 = Math.Tan(8 * Pi / 180);
        double x30 = 49.5, xl8 = x30 + 30 * sin8, yl8 = 50 + tan8 * (27.5 - xl8), y30 = yl8 - 30 * cos8;
        double x66 = x30 + Math.Sqrt(96.0 * 96 - (98 - y30) * (98 - y30));
        Point2 c30 = new(x30, y30), c66 = new(x66, 98);
        Point2 meet = new(c30.X + (c66.X - c30.X) * 30 / 96, c30.Y + (c66.Y - c30.Y) * 30 / 96);
        double Angle(Point2 c, Point2 p) => Math.Atan2(p.Y - c.Y, p.X - c.X);
        // The profile, counter-clockwise: along the bottom, up the far end, back along y = 32, up the R66 (centre above),
        // the R30 (centre below) and the 8-degree line, then the top and down the axis
        Piece[] profile =
        [
            new Piece.Segment(new(0, 0), new(125, 0)),
            new Piece.Segment(new(125, 0), new(125, 32)),
            new Piece.Segment(new(125, 32), new(x66, 32)),
            new Piece.Arc(c66, 66, -Pi / 2, Angle(c66, meet)),
            new Piece.Arc(c30, 30, Angle(c30, meet), Angle(c30, new(xl8, yl8))),
            new Piece.Segment(new(xl8, yl8), new(27.5, 50)),
            new Piece.Segment(new(27.5, 50), new(0, 50)),
            new Piece.Segment(new(0, 50), new(0, 0)),
        ];
        double area = Region(profile).Area;

        // The hull of circles R27.5 and R15, 125 apart: the two trapezoids to the tangent points and the sectors beyond
        double r1 = 27.5, r2 = 15, alpha = Math.Asin((r1 - r2) / 125), tangent = Math.Sqrt(125 * 125 - (r1 - r2) * (r1 - r2));
        double hull = (r1 + r2) * tangent + r1 * r1 * (Pi / 2 + alpha) + r2 * r2 * (Pi / 2 - alpha);
        // The bridge's 11 wide strip inside each circle, on the bridge's side of its centre: ∫ √(r² − x²) dx, |x| ≤ 5.5
        static double Strip(double r) => 2 * (5.5 / 2 * Math.Sqrt(r * r - 5.5 * 5.5) + r * r / 2 * Math.Asin(5.5 / r));
        return 11 * hull + Pi * r1 * r1 * (60 - 11) + Pi * r2 * r2 * (32 - 11) + 11 * (area - 125 * 11)
               - Strip(r1) * (50 - 11) - Strip(r2) * (32 - 11) - Pi * 17.5 * 17.5 * 60 - Pi * 10 * 10 * 32;
    }

    /// <summary>
    /// Party Pack 01-10, the light cap: its half section Q (x ≤ 0, z ≥ 0) between the outer line and R40 and the inner
    /// ones 8 in, with the inside's top filled flat at z = 30, extruded 100 and turned a whole turn (the two half domes);
    /// and the R8 round where that flat top meets the inner R32, extruded and turned the same way.
    /// </summary>
    public static double LightCap()
    {
        double op = Math.Sqrt(42.0 * 42 + 36), tp = Math.Sqrt(op * op - 1600), alpha = Math.Asin(40 / op) + Math.Asin(6 / op);
        Point2 dir = new(Math.Cos(alpha), Math.Sin(alpha)), inward = new(Math.Sin(alpha), -Math.Cos(alpha));
        Point2 start = new(-42, 0), t = new(start.X + tp * dir.X, start.Y + tp * dir.Y);
        Point2 ti = new(t.X + 8 * inward.X, t.Y + 8 * inward.Y), si = new(start.X + 8 * inward.X, start.Y + 8 * inward.Y);
        Point2 bottom = new(si.X + (0 - si.Y) / dir.Y * dir.X, 0);       // where the inner line crosses z = 0
        Point2 centre = new(0, 6), ceiling = new(-Math.Sqrt(32.0 * 32 - 24 * 24), 30);
        double Angle(Point2 c, Point2 p) => Math.Atan2(p.Y - c.Y, p.X - c.X);
        Piece[] q =
        [
            new Piece.Segment(bottom, start),
            new Piece.Segment(start, t),
            new Piece.Arc(centre, 40, Angle(centre, t), Pi / 2),
            new Piece.Segment(new(0, 46), new(0, 30)),
            new Piece.Segment(new(0, 30), ceiling),
            new Piece.Arc(centre, 32, Angle(centre, ceiling), Angle(centre, ti)),
            new Piece.Segment(ti, bottom),
        ];
        var section = Region(q);
        // The R8: tangent to z = 30 and inside the R32, so centred 22 high and 24 from the R32's centre
        Point2 fc = new(-Math.Sqrt(24.0 * 24 - 16 * 16), 22), p1 = new(fc.X, 30);
        Point2 p2 = new(fc.X * 32 / 24, centre.Y + (fc.Y - centre.Y) * 32 / 24);
        Piece[] round =
        [
            new Piece.Segment(ceiling, p1),
            new Piece.Arc(fc, 8, Pi / 2, Angle(fc, p2)),
            new Piece.Arc(centre, 32, Angle(centre, p2), Angle(centre, ceiling)),
        ];
        var fillet = Region(round);
        return 2 * Math.Abs(section.Area) * 100 + 2 * Pi * Math.Abs(section.MomentX)
               + 2 * Math.Abs(fillet.Area) * 100 + 2 * Pi * Math.Abs(fillet.MomentX);
    }

    /// <summary>
    /// The pegboard J hook: a ⌀(0.82 × 6.45) bar swept along a smooth path of lines and arcs in the XY plane (each arc's
    /// radius larger than the bar's), and a ⌀6.45 peg along Y from the origin, both cut to |z| ≤ s. At height z the bar's
    /// section is a band of half-width w(z) along the path, so has area 2wL, and the peg a strip 2w_b(z) wide, 10.64 long,
    /// overlapping the band by 2w_b·w at the origin.
    /// </summary>
    public static double PegboardHook()
    {
        const double pegd = 6.45, a = 0.82 * pegd / 2, b = pegd / 2, s = a - 0.1, stub = 8 + a;
        double length = (10 + 25.4 - 7.2 / 2 - 0.5) + 2 * 3.6 * 70 * Pi / 180 + 2 * 6 + 11.5 * 170 * Pi / 180 + 10;
        double w(double z) => Math.Sqrt(a * a - z * z);
        double wb(double z) => Math.Sqrt(b * b - z * z);
        return Integrate(z => 2 * w(z) * length + 2 * wb(z) * stub - 2 * wb(z) * w(z), -s, s, 32);
    }

    /// <summary>
    /// A trapezoid on the line z = z0, <paramref name="width"/> wide there, its sides leaning in at
    /// <paramref name="angle"/> degrees, its top replaced by build123d's full round: the circle touching both sides and the
    /// top at <paramref name="top"/>. Gives the circle's radius and centre height, and the height where it meets the sides.
    /// </summary>
    public static (double Radius, double Centre, double Tangent) FullRound(double width, double z0, double top, double angle)
    {
        double s = Math.Sin(angle * Pi / 180), c = Math.Cos(angle * Pi / 180);
        // The side through (width/2, z0) has outward normal (sin, cos); the centre (0, top − r) is r from it
        double r = (width / 2 * s - (top - z0) * c) / (1 - c);
        double centre = top - r;
        return (r, centre, centre + r * c);
    }

    /// <summary>
    /// Challenge 24-SPO-06, the buffer stand, in cubic inches. Each half (x ≥ 0) is the profile P (a trapezoid 2.5 wide,
    /// sides at 84 degrees, with a full round on top) carried out to the R3.25 end; hollowed above a 0.25 floor, to
    /// x = 1.75 wholly and to 2.125 outside the round's circle, but for the R0.5 corner of the cutter at (2.125, 0.25);
    /// a rib along the floor; a counterbored hole through the end on the round's centre.
    /// </summary>
    public static double BufferStand()
    {
        const double endRadius = 3.25, tanSide = 0.25;  // the end's arc is centred at x = -0.5
        double cot84 = 1 / Math.Tan(84 * Pi / 180), cot82 = 1 / Math.Tan(82 * Pi / 180);
        var (r, zc, zt) = FullRound(2.5, 0, 4, 84);
        double halfWidth(double z) => z <= zt ? 1.25 - z * cot84 : Math.Sqrt(Math.Max(0, r * r - (z - zc) * (z - zc)));
        double end(double y) => -0.5 + Math.Sqrt(endRadius * endRadius - y * y);
        // ∫ end(y) dy from −h to h
        double endIntegral(double h) => 2 * (-0.5 * h + h / 2 * Math.Sqrt(endRadius * endRadius - h * h) + endRadius * endRadius / 2 * Math.Asin(h / endRadius));
        double body = Integrate(z => endIntegral(halfWidth(z)), 0, zt) + IntegrateSqrtStart(t => endIntegral(halfWidth(4 - t)), 0, 4 - zt);
        double profile = Integrate(z => 2 * halfWidth(z), 0, zt) + IntegrateSqrtStart(t => 2 * halfWidth(4 - t), 0, 4 - zt);
        double aboveFloor = profile - Integrate(z => 2 * halfWidth(z), 0, 0.25);
        // The cutter's R0.5 corner leaves a spandrel of material in x from 1.625 to 2.125 and z from 0.25 to 0.75,
        // across the profile's width there. The corner's circle, centred at (1.625, 0.75), meets the floor at
        // x = 1.625 and the wall at x = 2.125, where it is square to the wall; t² is the distance in from the wall
        double spandrel(Func<double, double> width) => IntegrateSqrtStart(t =>
        {
            double x = 2.125 - t, high = 0.75 - Math.Sqrt(Math.Max(0, 0.25 - (x - 1.625) * (x - 1.625)));
            return Integrate(width, 0.25, high, 4);
        }, 0, 0.5);
        double inside = 1.75 * aboveFloor + 0.375 * (aboveFloor - Pi * r * r) - spandrel(z => 2 * halfWidth(z));
        // The rib: 0.5 wide on the floor, 1 high, sides at 82 degrees, a full round on top, 2.125 long, less where it
        // runs into the spandrel
        var (r2, zc2, zt2) = FullRound(0.5, 0.25, 1.25, 82);
        double ribHalf(double z) => z <= zt2 ? tanSide - (z - 0.25) * cot82 : Math.Sqrt(Math.Max(0, r2 * r2 - (z - zc2) * (z - zc2)));
        double ribArea = Integrate(z => 2 * ribHalf(z), 0.25, zt2) + IntegrateSqrtStart(t => 2 * ribHalf(1.25 - t), 0, 1.25 - zt2);
        double rib = ribArea * 2.125 - spandrel(z => 2 * ribHalf(z));
        // The hole: ⌀0.625 from x = 1.75 to the end, with a ⌀1.25 counterbore 0.5 deep; y = rh sin φ takes away the
        // square-root ends of its chord
        const double rh = 0.3125, rc = 0.625;
        double hole = Integrate(phi => 2 * rh * rh * Math.Cos(phi) * Math.Cos(phi) * (end(rh * Math.Sin(phi)) - 1.75), -Pi / 2, Pi / 2)
                      + Pi * (rc * rc - rh * rh) * 0.5;
        return 2 * (body - inside + rib - hole);
    }
    /// <summary>
    /// A cubic Bézier meridian of a turned solid, in (r, z), r from the axis: its point, first and second derivatives, and
    /// the point <paramref name="t"/> to its left (into the solid, the profile running anticlockwise) along its unit normal,
    /// with that point's derivative. The inner wall of a shell of a solid turned from it lies on the offset curve, as a
    /// surface of revolution's normal lies in its meridian plane.
    /// </summary>
    public sealed class Meridian(Point2 b0, Point2 b1, Point2 b2, Point2 b3)
    {
        public IReadOnlyList<Point2> Poles => [b0, b1, b2, b3];

        public Point2 At(double u)
        {
            double a = (1 - u) * (1 - u) * (1 - u), b = 3 * u * (1 - u) * (1 - u), c = 3 * u * u * (1 - u), d = u * u * u;
            return new(a * b0.X + b * b1.X + c * b2.X + d * b3.X, a * b0.Y + b * b1.Y + c * b2.Y + d * b3.Y);
        }

        public Point2 D1(double u)
        {
            double a = 3 * (1 - u) * (1 - u), b = 6 * u * (1 - u), c = 3 * u * u;
            return new(a * (b1.X - b0.X) + b * (b2.X - b1.X) + c * (b3.X - b2.X), a * (b1.Y - b0.Y) + b * (b2.Y - b1.Y) + c * (b3.Y - b2.Y));
        }

        public Point2 D2(double u) =>
            new(6 * (1 - u) * (b2.X - 2 * b1.X + b0.X) + 6 * u * (b3.X - 2 * b2.X + b1.X),
                6 * (1 - u) * (b2.Y - 2 * b1.Y + b0.Y) + 6 * u * (b3.Y - 2 * b2.Y + b1.Y));

        /// <summary>The unit normal to the left of the direction of travel.</summary>
        public Point2 Normal(double u)
        {
            var d = D1(u);
            double m = Math.Sqrt(d.X * d.X + d.Y * d.Y);
            return new(-d.Y / m, d.X / m);
        }

        /// <summary>The signed curvature, positive turning left (towards the solid).</summary>
        public double Curvature(double u)
        {
            var (d, e) = (D1(u), D2(u));
            return (d.X * e.Y - d.Y * e.X) / Math.Pow(d.X * d.X + d.Y * d.Y, 1.5);
        }

        public Point2 Offset(double u, double t)
        {
            var (p, n) = (At(u), Normal(u));
            return new(p.X + t * n.X, p.Y + t * n.Y);
        }

        // d/du of P + t·N, N = J·P'/|P'|: N' = J·P''/|P'| − N (P'·P'')/|P'|²
        public Point2 OffsetD1(double u, double t)
        {
            var (d, e, n) = (D1(u), D2(u), Normal(u));
            double m2 = d.X * d.X + d.Y * d.Y, m = Math.Sqrt(m2), dot = d.X * e.X + d.Y * e.Y;
            return new(d.X + t * (-e.Y / m - n.X * dot / m2), d.Y + t * (e.X / m - n.Y * dot / m2));
        }

        /// <summary>∫ r² dz along the curve offset by t from u0 to u1 (t = 0: the curve itself).</summary>
        public double R2dZ(double t, double u0, double u1) =>
            Integrate(u => { var (q, dq) = (Offset(u, t), OffsetD1(u, t)); return q.X * q.X * dq.Y; }, u0, u1, 256);

        /// <summary>Where the offset curve's z is <paramref name="z"/>, between u0 and u1.</summary>
        public double WhereZ(double t, double z, double u0 = 0, double u1 = 1) => Root(u => Offset(u, t).Y - z, u0, u1);

        /// <summary>The least radius of curvature turning towards the solid, over 4001 points: an offset by less stays clear of itself.</summary>
        public double TightestBend()
        {
            double most = Enumerable.Range(0, 4001).Select(i => Curvature(i / 4000.0)).Max();
            return most > 0 ? 1 / most : double.PositiveInfinity;
        }

        /// <summary>The distance from a point to the curve, its foot found by Newton's method from the nearest of 2001 samples.</summary>
        public double DistanceTo(Point2 p)
        {
            double best = Enumerable.Range(0, 2001).Select(i => i / 2000.0).MinBy(u => Sq(At(u), p));
            for (int i = 0; i < 50; i++)
            {
                var (c, d, e) = (At(best), D1(best), D2(best));
                double g = (c.X - p.X) * d.X + (c.Y - p.Y) * d.Y, h = d.X * d.X + d.Y * d.Y + (c.X - p.X) * e.X + (c.Y - p.Y) * e.Y;
                best = Math.Clamp(best - g / h, 0, 1);
            }
            return Math.Sqrt(Sq(At(best), p));
        }

        private static double Sq(Point2 a, Point2 b) => (a.X - b.X) * (a.X - b.X) + (a.Y - b.Y) * (a.Y - b.Y);

        /// <summary>
        /// The Bézier form of OCCT's (and Kerf's) interpolation through two points with end tangents and no scaling: a cubic
        /// on a parameter running the chord's length, so its poles are a third of the chord along each tangent.
        /// </summary>
        public static Meridian Hermite(Point2 a, Point2 b, Point2 ta, Point2 tb)
        {
            double chord = Math.Sqrt((b.X - a.X) * (b.X - a.X) + (b.Y - a.Y) * (b.Y - a.Y)) / 3;
            return new(a, new(a.X + chord * ta.X, a.Y + chord * ta.Y), new(b.X - chord * tb.X, b.Y - chord * tb.Y), b);
        }
    }

    /// <summary>The tea cup's spline (tea_cup_algebra.py): from (30, 10) to (69, 105), tangents (1, 0.5) by 1.75 and (0.7, 1) by 1.</summary>
    public static Meridian TeaCupSpline()
    {
        double m0 = 1.75 / Math.Sqrt(1.25), m1 = 1 / Math.Sqrt(1.49);
        return Meridian.Hermite(new(30, 10), new(69, 105), new(m0, 0.5 * m0), new(0.7 * m1, m1));
    }

    /// <summary>
    /// The tea cup's bowl shelled <paramref name="t"/> inwards, open at its top (z = 105) and bottom (z = 0), by Pappus: π∮r² dz
    /// round the wall's section, anticlockwise. Its outside: the cone from (40, 0) to (30, 10) and the spline. Its inside,
    /// running down: the spline offset by t, from where it crosses the top to its start; the arc of radius t about (30, 10),
    /// where the spline and the cone meet at a corner concave for the solid (the arc join rounds it, a torus); the cone offset
    /// by t, to the bottom. The rims are level, adding nothing.
    /// </summary>
    public static double TeaCupBowlShell(double t)
    {
        var s = TeaCupSpline();
        if (!(s.TightestBend() > t))
            throw new InvalidOperationException("The spline bends tighter than the thickness: its offset would cross itself.");
        double cone = Integrate(u => (40 - 10 * u) * (40 - 10 * u) * 10, 0, 1);
        double outside = cone + s.R2dZ(0, 0, 1);
        double top = s.WhereZ(t, 105);
        double inner = -s.R2dZ(t, 0, top);
        var n0 = s.Normal(0);
        double from = Math.Atan2(n0.Y, n0.X), to = 1.25 * Pi;
        double arc = Integrate(a => (30 + t * Math.Cos(a)) * (30 + t * Math.Cos(a)) * t * Math.Cos(a), from, to);
        // The cone moved in by t along (−1, −1)/√2, from beside the arc's end down to z = 0
        double h = t / Math.Sqrt(2), down = (10 - h) / 10;
        double offsetCone = Integrate(u => (30 - h + 10 * u) * (30 - h + 10 * u) * -10, 0, down);
        return Pi * (outside + inner + arc + offsetCone);
    }

    /// <summary>
    /// A bowl turned from a floor along z = 0 to (r0, 0), a Bézier side up to its rim at height H, and a level top, shelled t
    /// inwards with its top open, and its bottom too if <paramref name="bottomOpen"/>. Inside, the side offset by t runs from
    /// the floor moved up by t (the corner is convex, so the two meet) or, open, from z = 0, up to the rim; by Pappus.
    /// </summary>
    public static double TurnedBowlShell(Meridian side, double height, double t, bool bottomOpen)
    {
        if (!(side.TightestBend() > t))
            throw new InvalidOperationException("The side bends tighter than the thickness: its offset would cross itself.");
        double low = side.WhereZ(t, bottomOpen ? 0 : t), high = side.WhereZ(t, height);
        return Pi * (side.R2dZ(0, 0, 1) - side.R2dZ(t, low, high));
    }
}
