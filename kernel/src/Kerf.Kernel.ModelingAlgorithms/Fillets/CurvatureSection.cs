// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Fillets;

/// <summary>
/// The section of a curvature-continuous round, in the plane square to the edge (<see cref="FilletSection.Curvature"/>; decision 195401).
/// </summary>
/// <remarks>
/// <para>F_i(d) is the foot on side i of the point at distance d from both sides. With T_i(u) = c0 + c1 (u - 1) + c2 (u - 1)², c0 = F_i(r), c1 = r F_i'(r)
/// and c2 the part of (r² / 2) F_i''(r) along the side's normal, the section is S(t) = f T_1(1 - p1) + (1 - f) T_2(p2),
/// f = (1-t)³ / ((1-t)³ + t³), p1 = t / (1 - w (1-t)), p2 = t (1-w) / (1 - w t).</para>
/// <para><b>Why it meets each side with its curvature.</b> Near t = 0, f = 1 - t³ + O(t⁴), so S agrees with T_1(1 - p1(t)) to the second order, and T_1 has
/// F_1's tangent and the normal part of its second derivative at the contact, so the curvature of F_1's path, which is the side itself. At
/// t = 1 the same with the sides changed over.</para>
/// <para><b>It is a rational Bézier curve</b>, with nothing fitted: multiplied by (B d1^a d2^b), B = (1-t)³ + t³, d1 = 1 - w (1-t), d2 = 1 - w t, a power of 1 for a
/// flat side and 2 for a round one, it is a polynomial of degree 3 + a + b (5 between flat sides). Every Bernstein coefficient of the
/// denominator is positive for w &lt; 1: B's are 1, 0, 0, 1, and the others' positive.</para>
/// </remarks>
internal sealed class CurvatureSection
{
    /// <summary>A side of the section: a line, or an arc of a circle.</summary>
    /// <param name="Normal">A line's unit normal, towards the ball.</param>
    /// <param name="Offset">A line's: a point p of it has Normal · p = Offset.</param>
    /// <param name="Centre">A circle's centre.</param>
    /// <param name="Radius">A circle's radius; 0 for a line.</param>
    internal readonly record struct Side(Vector2D Normal, double Offset, Point2D Centre, double Radius)
    {
        public bool IsArc => Radius > 0;

        /// <summary>The distance off the side, positive on the ball's side.</summary>
        public double Off(Point2D p, bool ballInside)
        {
            if (!IsArc)
            {
                return Normal.X * p.X + Normal.Y * p.Y - Offset;
            }
            double from = Math.Sqrt((p.X - Centre.X) * (p.X - Centre.X) + (p.Y - Centre.Y) * (p.Y - Centre.Y));
            return ballInside ? Radius - from : from - Radius;
        }
    }

    private readonly double[] _x, _y, _weight; // the numerators' and the denominator's Bernstein coefficients
    private readonly (Side Side, bool Inside, Point2D C0, Vector2D C1, Vector2D C2)[] _sides;

    private CurvatureSection(double[] x, double[] y, double[] weight, double w, Point2D centre, double radius, double angle,
                             (Side, bool, Point2D, Vector2D, Vector2D)[] sides) =>
        (_x, _y, _weight, W, Centre, Radius, Angle, _sides) = (x, y, weight, w, centre, radius, angle, sides);

    /// <summary>The weight w, from the angle between the sides' tangents at the contacts alone.</summary>
    public double W { get; }

    /// <summary>The ball's centre.</summary>
    public Point2D Centre { get; }

    /// <summary>The ball's radius.</summary>
    public double Radius { get; }

    /// <summary>The angle between the sides' tangents at the contacts, each away from the edge.</summary>
    public double Angle { get; }

    public int Degree => _weight.Length - 1;

    public ReadOnlySpan<double> Weights => _weight;

    /// <summary>The ball's contact on a side, where the section starts (0) or ends (1).</summary>
    public Point2D Contact(int side) => _sides[side].C0;

    /// <summary>The direction of a side at its contact, away from the edge, of unit length.</summary>
    public Vector2D Leaving(int side) => _sides[side].C1.Normalized();

    public Side SideOf(int side) => _sides[side].Side;

    public Point2D[] Poles()
    {
        var poles = new Point2D[_weight.Length];
        for (int i = 0; i < poles.Length; i++)
        {
            poles[i] = new Point2D(_x[i] / _weight[i], _y[i] / _weight[i]);
        }
        (poles[0], poles[^1]) = (_sides[0].C0, _sides[1].C0);
        return poles;
    }

    /// <summary>
    /// The section of the ball of <paramref name="radius"/> between two sides, its centre near <paramref name="near"/>; null where the ball has no such place,
    /// or the sides are too near parallel for a corner.
    /// </summary>
    public static CurvatureSection? Of(Side one, Side other, double radius, Point2D near)
    {
        Side[] sides = [one, other];
        var inside = new bool[2];
        for (int i = 0; i < 2; i++)
        {
            inside[i] = sides[i].IsArc && sides[i].Centre.DistanceTo(near) < sides[i].Radius;
        }

        // The centre, at the radius from both: Newton's method from where the round's own axis is, which it only polishes
        Point2D c = near;
        Vector2D[] away = new Vector2D[2];
        for (int step = 0; step < 6; step++)
        {
            for (int i = 0; i < 2; i++)
            {
                away[i] = Away(sides[i], inside[i], c);
            }
            if (Solve(away[0], away[1], radius - sides[0].Off(c, inside[0]), radius - sides[1].Off(c, inside[1])) is not { } by)
            {
                return null;
            }
            c = new Point2D(c.X + by.X, c.Y + by.Y);
        }
        if (!double.IsFinite(c.X + c.Y) || Enumerable.Range(0, 2).Any(i => Math.Abs(sides[i].Off(c, inside[i]) - radius) > 1e-12 * (radius + sides[i].Radius + Math.Abs(c.X) + Math.Abs(c.Y))))
        {
            return null;
        }

        // The centre's path with d goes at unit speed off both sides. The feet's second derivatives need no more: along the normal a flat
        // side's is 0, and a round one's follows from the first alone
        away = [Away(sides[0], inside[0], c), Away(sides[1], inside[1], c)];
        if (Solve(away[0], away[1], 1, 1) is not { } c1)
        {
            return null;
        }

        var made = new (Side Side, bool Inside, Point2D C0, Vector2D C1, Vector2D C2)[2];
        for (int i = 0; i < 2; i++)
        {
            if (!sides[i].IsArc)
            {
                made[i] = (sides[i], false, new Point2D(c.X - radius * away[i].X, c.Y - radius * away[i].Y), (c1 - away[i]) * radius, new Vector2D(0, 0));
                continue;
            }
            // F = O + R m, m = (C - O) / ρ; m' = (C' - m (m · C')) / ρ, and m'' · m = -|m'|²
            double rho = sides[i].Centre.DistanceTo(c);
            var m = new Vector2D((c.X - sides[i].Centre.X) / rho, (c.Y - sides[i].Centre.Y) / rho);
            Vector2D turn = (c1 - m * m.Dot(c1)) * (1 / rho);
            double r = sides[i].Radius;
            made[i] = (sides[i], inside[i], new Point2D(sides[i].Centre.X + r * m.X, sides[i].Centre.Y + r * m.Y), turn * (r * radius),
                       m * (-0.5 * radius * radius * r * turn.Dot(turn)));
        }
        double size1 = made[0].C1.Magnitude, size2 = made[1].C1.Magnitude;
        if (!(size1 > 1e-6 * radius) || !(size2 > 1e-6 * radius))
        {
            return null;
        }
        Vector2D l1 = made[0].C1 * (1 / size1), l2 = made[1].C1 * (1 / size2);
        double angle = Math.Atan2(Math.Abs(l1.X * l2.Y - l1.Y * l2.X), l1.Dot(l2));
        if (WeightAt(angle) is not { } w)
        {
            return null;
        }

        // B d1^a d2^b times the section, in Bernstein's form
        double[] s = [1, 0], t = [0, 1], d1 = [1 - w, 1], d2 = [1, 1 - w];
        double[] start = [1, 0, 0, 0], end = [0, 0, 0, 1];
        double[] whole1 = sides[0].IsArc ? Times(d1, d1) : d1, whole2 = sides[1].IsArc ? Times(d2, d2) : d2;
        double[] Numerator(Func<Vector2D, double> of)
        {
            double[] Side(int i, double[] d, double[] by, double sign)
            {
                // Side 1: c0 d1 - c1 t; side 2: c0 d2 - c1 (1 - t); squared for a round one, with c2
                double c0 = of(new Vector2D(made[i].C0.X - c.X, made[i].C0.Y - c.Y)), a1 = of(made[i].C1), a2 = of(made[i].C2);
                return sides[i].IsArc
                    ? Sum(Sum(Scale(Times(d, d), c0), Scale(Times(by, d), sign * a1)), Scale(Times(by, by), a2))
                    : Sum(Scale(d, c0), Scale(by, sign * a1));
            }
            return Sum(Times(Times(start, whole2), Side(0, d1, t, -1)), Times(Times(end, whole1), Side(1, d2, s, -1)));
        }
        double[] weight = Times(Times([1, 0, 0, 1], whole1), whole2);
        double[] x = Numerator(static v => v.X), y = Numerator(static v => v.Y);
        for (int i = 0; i < weight.Length; i++)
        {
            x[i] += c.X * weight[i];
            y[i] += c.Y * weight[i];
        }
        return weight.All(static v => v > 0) ? new CurvatureSection(x, y, weight, w, c, radius, angle, made) : null;
    }

    private static Vector2D Away(in Side side, bool inside, in Point2D at)
    {
        if (!side.IsArc)
        {
            return side.Normal;
        }
        double rho = side.Centre.DistanceTo(at), sign = inside ? -1 : 1;
        return new Vector2D(sign * (at.X - side.Centre.X) / rho, sign * (at.Y - side.Centre.Y) / rho);
    }

    // The vector whose products with a and b are p and q; null where a and b are nearly parallel
    private static Vector2D? Solve(in Vector2D a, in Vector2D b, double p, double q)
    {
        double det = a.X * b.Y - a.Y * b.X;
        return Math.Abs(det) > 1e-6 ? new Vector2D((p * b.Y - q * a.Y) / det, (a.X * q - b.X * p) / det) : null;
    }

    /// <summary>Whether these are a section's weights, up to one factor: those of B d1^a d2^b for some w, a and b 1 or 2.</summary>
    internal static bool HasWeights(IReadOnlyList<double> weights)
    {
        for (int a = 1; a <= 2; a++)
        {
            for (int b = 1; b <= 2; b++)
            {
                int degree = 3 + a + b;
                if (weights.Count != degree + 1 || !(weights[0] > 0))
                {
                    continue;
                }
                // The second weight over the first is (a + b + a w / (1 - w) - b w) / degree, which leaves two values of w
                double k = weights[1] / weights[0] * degree - (a + b), p = a - b + k, root = Math.Sqrt(p * p + 4 * b * k);
                foreach (double w in new[] { (-p + root) / (2 * b), (-p - root) / (2 * b) })
                {
                    if (!(w < 1))
                    {
                        continue;
                    }
                    double[] d1 = [1 - w, 1], d2 = [1, 1 - w];
                    double[] own = Times(Times([1, 0, 0, 1], a == 2 ? Times(d1, d1) : d1), b == 2 ? Times(d2, d2) : d2);
                    if (own.Zip(weights, (o, g) => Math.Abs(o / own[0] - g / weights[0]) <= 1e-9 * (o / own[0])).All(static same => same))
                    {
                        return true;
                    }
                }
            }
        }
        return false;
    }

    /// <summary>
    /// The weight at which the section takes off the area the ball's circle does between flat sides at <paramref name="angle"/>, 0 to π; null for sides
    /// folded within about 4° of each other. -0.52521240458744 at a right angle.
    /// </summary>
    internal static double? WeightAt(double angle)
    {
        double half = (Math.PI - angle) / 2;
        if (!(angle > 0.07) || !(half > 1e-4))
        {
            return null;
        }

        // The circle's area over that of the contacts' parallelogram: (r² cot h - r² h) with the contacts r tan h from the edge
        double target = Math.Cos(half) * (Math.Sin(half) - half * Math.Cos(half)) / (Math.Sin(half) * Math.Sin(half)) / Math.Sin(angle);
        double low = -40, high = 0.5;
        for (int i = 0; i < 200 && high - low > 1e-16 * Math.Abs(low); i++)
        {
            double middle = 0.5 * (low + high);
            if (middle == low || middle == high)
            {
                break;
            }
            (low, high) = Share(middle) > target ? (middle, high) : (low, middle);
        }
        return 0.5 * (low + high);
    }

    // The section's area in units of the contacts' parallelogram: ∫ f (1 - p1) d[(1 - f) p2]
    private static double Share(double w) => Quadrature.Over(0, 1, 32, t =>
    {
        double a = (1 - t) * (1 - t) * (1 - t), b = t * t * t, sum = a + b, d2 = 1 - w * t;
        double p1 = t / (1 - w * (1 - t)), p2 = t * (1 - w) / d2;
        double slope = 3 * t * t * (1 - t) * (1 - t) / (sum * sum);
        return a / sum * (1 - p1) * (slope * p2 + b / sum * (1 - w) / (d2 * d2));
    });

    /// <summary>The section's point by its definition, the feet blended, apart from the Bézier form the surface is made of: what a built round is measured
    /// against.</summary>
    public Point2D Defined(double t)
    {
        double a = (1 - t) * (1 - t) * (1 - t), b = t * t * t, f = a / (a + b), g = b / (a + b);
        double u1 = -t / (1 - W * (1 - t)), u2 = t * (1 - W) / (1 - W * t) - 1;
        (_, _, Point2D o1, Vector2D v1, Vector2D q1) = _sides[0];
        (_, _, Point2D o2, Vector2D v2, Vector2D q2) = _sides[1];
        return new Point2D(f * (o1.X + u1 * (v1.X + u1 * q1.X)) + g * (o2.X + u2 * (v2.X + u2 * q2.X)),
                           f * (o1.Y + u1 * (v1.Y + u1 * q1.Y)) + g * (o2.Y + u2 * (v2.Y + u2 * q2.Y)));
    }

    /// <summary>The point and the first two derivatives of the Bézier form.</summary>
    public (Point2D At, Vector2D First, Vector2D Second) At(double t)
    {
        (double x, double x1, double x2) = Evaluated(_x, t);
        (double y, double y1, double y2) = Evaluated(_y, t);
        (double w, double w1, double w2) = Evaluated(_weight, t);
        double px = x / w, py = y / w, dx = (x1 - w1 * px) / w, dy = (y1 - w1 * py) / w;
        return (new Point2D(px, py), new Vector2D(dx, dy), new Vector2D((x2 - 2 * w1 * dx - w2 * px) / w, (y2 - 2 * w1 * dy - w2 * py) / w));
    }

    /// <summary>The same from one of its contacts: how far the point is from it, with the first two derivatives, at <paramref name="u"/> from that end. As exact
    /// close to the contact as the distance is small, where <see cref="At"/> only is as the point's coordinates are large.</summary>
    public (Vector2D Moved, Vector2D First, Vector2D Second) From(int contact, double u)
    {
        double[] Along(ReadOnlySpan<double> of, double at)
        {
            var moved = new double[of.Length];
            for (int i = 1; i < moved.Length; i++)
            {
                int k = contact == 0 ? i : moved.Length - 1 - i;
                moved[i] = of[k] - at * _weight[k];
            }
            return moved;
        }
        (double x, double x1, double x2) = Evaluated(Along(_x, Contact(contact).X), u);
        (double y, double y1, double y2) = Evaluated(Along(_y, Contact(contact).Y), u);
        (double w, double w1, double w2) = Evaluated(contact == 0 ? _weight : [.. _weight.Reverse()], u);
        double px = x / w, py = y / w, dx = (x1 - w1 * px) / w, dy = (y1 - w1 * py) / w, sign = contact == 0 ? 1 : -1;
        return (new Vector2D(px, py), new Vector2D(sign * dx, sign * dy), new Vector2D((x2 - 2 * w1 * dx - w2 * px) / w, (y2 - 2 * w1 * dy - w2 * py) / w));
    }

    private static (double, double, double) Evaluated(double[] of, double t)
    {
        double[] b = [.. of];
        int n = of.Length - 1;
        double first = 0, second = 0;
        for (int left = n; left > 0; left--)
        {
            if (left == 2)
            {
                second = n * (n - 1) * (b[2] - 2 * b[1] + b[0]);
            }
            if (left == 1)
            {
                first = n * (b[1] - b[0]);
            }
            for (int i = 0; i < left; i++)
            {
                b[i] += t * (b[i + 1] - b[i]);
            }
        }
        return (b[0], first, second);
    }

    /// <summary>
    /// Whether the section leaves its sides at the contacts and stays off them, on the ball's side, all the way between, and runs from one to
    /// the other without turning back, so doesn't cross itself: null if both are proved, or which wasn't.
    /// </summary>
    /// <remarks>Between flat sides both follow from the form: the section is the edge plus f (1 - p1) and (1 - f) p2 times the contacts' vectors, one falling
    /// and one rising. For any sides it is read from Bernstein coefficients, all of one sign, halving the range where they aren't.</remarks>
    public string? Problem()
    {
        for (int i = 0; i < 2; i++)
        {
            (Side side, bool inside, _, _, _) = _sides[i];
            double[] off;
            double scale;
            if (side.IsArc)
            {
                double[] dx = Sum(_x, Scale(_weight, -side.Centre.X)), dy = Sum(_y, Scale(_weight, -side.Centre.Y));
                off = Sum(Sum(Times(dx, dx), Times(dy, dy)), Scale(Times(_weight, _weight), -side.Radius * side.Radius));
                off = inside ? Scale(off, -1) : off;
                scale = _weight.Max() * _weight.Max() * side.Radius * side.Radius;
            }
            else
            {
                off = Sum(Sum(Scale(_x, side.Normal.X), Scale(_y, side.Normal.Y)), Scale(_weight, -side.Offset));
                scale = _weight.Max() * (Math.Abs(side.Offset) + Radius);
            }

            // It touches the side to the third order at its own contact: those three coefficients are nought but for rounding
            int first = i == 0 ? 0 : off.Length - 1, into = i == 0 ? 1 : -1;
            for (int k = 0; k < 3; k++)
            {
                if (Math.Abs(off[first + k * into]) > 1e-12 * scale)
                {
                    return "its section couldn't be shown to meet a face with that face's curvature";
                }
                off[first + k * into] = 0;
            }
            if (!Positive(off, 1e-12 * scale, 12))
            {
                return _sides.Any(static s => s.Side.IsArc && s.Inside)
                    ? "with the ball inside a cylinder, as here, this section would pass through a face beside the edge close to its contact"
                    : "its section couldn't be shown to stay clear of the faces beside the edge between its contacts";
            }
        }
        Vector2D chord = new(_sides[0].C0, _sides[1].C0);
        double[] along = Sum(Scale(_x, chord.X), Scale(_y, chord.Y));
        double[] slope = Sum(Times(Derived(along), _weight), Scale(Times(along, Derived(_weight)), -1));
        return Positive(slope, 0, 12) ? null : "its section would turn back on itself";
    }

    // Whether a polynomial with these Bernstein coefficients is above nought inside the range, but for touching it at the ends. A coefficient
    // within the noise of nought counts for nought
    private static bool Positive(double[] c, double noise, int depth)
    {
        if (c.All(v => v >= -noise) && c.Any(v => v > noise))
        {
            return true;
        }
        if (depth == 0 || c.All(v => v <= noise))
        {
            return false;
        }
        int n = c.Length - 1;
        double[] left = new double[n + 1], right = [.. c];
        for (int k = 0; k <= n; k++)
        {
            left[k] = right[0];
            for (int i = 0; i < n - k; i++)
            {
                right[i] = 0.5 * (right[i] + right[i + 1]);
            }
        }
        return Positive(left, noise, depth - 1) && Positive(right, noise, depth - 1);
    }

    // Bernstein's arithmetic: a product's degree is the sum of the two, a sum's is theirs, which must be alike
    internal static double[] Times(double[] a, double[] b)
    {
        int n = a.Length - 1, m = b.Length - 1;
        var product = new double[n + m + 1];
        for (int i = 0; i <= n; i++)
        {
            for (int j = 0; j <= m; j++)
            {
                product[i + j] += Choose(n, i) * Choose(m, j) / Choose(n + m, i + j) * a[i] * b[j];
            }
        }
        return product;
    }

    internal static double[] Sum(double[] a, double[] b)
    {
        var sum = new double[a.Length];
        for (int i = 0; i < sum.Length; i++)
        {
            sum[i] = a[i] + b[i];
        }
        return sum;
    }

    internal static double[] Scale(double[] a, double by) => Array.ConvertAll(a, v => v * by);

    private static double[] Derived(double[] a)
    {
        var slope = new double[a.Length - 1];
        for (int i = 0; i < slope.Length; i++)
        {
            slope[i] = (a.Length - 1) * (a[i + 1] - a[i]);
        }
        return slope;
    }

    private static double Choose(int n, int k)
    {
        double c = 1;
        for (int i = 1; i <= k; i++)
        {
            c = c * (n - k + i) / i;
        }
        return Math.Round(c);
    }

    /// <summary>Gauss–Legendre quadrature of eight points a panel.</summary>
    internal static class Quadrature
    {
        private static readonly double[] Nodes = [0.1834346424956498, 0.5255324099163290, 0.7966664774136267, 0.9602898564975363];
        private static readonly double[] Shares = [0.3626837833783620, 0.3137066458778873, 0.2223810344533745, 0.1012285362903763];

        public static double Over(double from, double to, int panels, Func<double, double> f)
        {
            double half = (to - from) / (2 * panels), sum = 0;
            for (int p = 0; p < panels; p++)
            {
                double middle = from + (2 * p + 1) * half;
                for (int i = 0; i < 4; i++)
                {
                    sum += Shares[i] * (f(middle - half * Nodes[i]) + f(middle + half * Nodes[i]));
                }
            }
            return sum * half;
        }
    }
}
