using Kerf.Sketching.Numerics;

namespace Kerf.Sketching.Solving;

/// <summary>
/// The ellipse's terms (unit 19D1; sketching/docs/equations.md, "Ellipses"), with their first and second derivatives by
/// <see cref="Jet"/>. An ellipse is its centre C, the end M of its major axis and its minor radius b: with m = M − C,
/// a = |m|, a point P is seen in the ellipse's own frame as s = dot(P − C, m) and t = cross(m, P − C), a·X and a·Y for
/// X, Y its coordinates along the axes, and in the frame stretched along the minor axis by a/b, where the ellipse is the
/// circle of radius a about the origin, as (s/a, t/b). No trigonometry: + − × ÷ and √ alone (decision 2482).
/// </summary>
internal static partial class Equations
{
    private static double EllipseTerm(in Term t, ReadOnlySpan<double> x, Span<double> g)
    {
        Span<int> vars = stackalloc int[2 * Jet.Capacity];
        int count = DistinctVariables(t, vars);
        var jet = EllipseJet(t, x, vars[..count], second: false);
        if (!g.IsEmpty)
        {
            for (int i = 0; i < count; i++)
                g[vars[i]] += jet.D(i);
        }

        return jet.Value;
    }

    private static void EllipseHessian<TSink>(in Term t, double weight, ReadOnlySpan<double> x, ref TSink sink) where TSink : struct, IHessianSink
    {
        Span<int> vars = stackalloc int[2 * Jet.Capacity];
        int count = DistinctVariables(t, vars);
        var jet = EllipseJet(t, x, vars[..count], second: true);
        for (int i = 0; i < count; i++)
        {
            for (int j = i; j < count; j++)
            {
                double h = jet.DD(i, j);
                if (h != 0)
                    sink.Add(vars[i], vars[j], weight * h);
            }
        }
    }

    // The variables the term reads, ascending and distinct, into vars; their count
    private static int DistinctVariables(in Term t, Span<int> vars)
    {
        int count = 0;
        Collect(t, vars, ref count);
        var span = vars[..count];
        span.Sort();
        int distinct = 0;
        for (int i = 0; i < count; i++)
        {
            if (distinct == 0 || span[i] != span[distinct - 1])
                span[distinct++] = span[i];
        }

        return distinct;
    }

    private static void CollectEllipse(in Term t, Span<int> into, ref int count)
    {
        switch (t.Kind)
        {
            case TermKind.EllipseOn:
                Pair(t.I0, into, ref count);
                Ellipse(t.I1, t.I2, into, ref count);
                break;
            case TermKind.EllipseLine:
                Pair(t.I0, into, ref count);
                Pair(t.I1, into, ref count);
                Ellipse(t.I2, t.I3, into, ref count);
                break;
            case TermKind.EllipseNormal:
                Pair(t.I0, into, ref count);
                Ellipse(t.I1, Minor(t.I1, t.D0), into, ref count);
                Pair(t.I2, into, ref count);
                Pair(t.I3, into, ref count);
                break;
            case TermKind.EllipseCross:
                Pair(t.I0, into, ref count);
                Ellipse(t.I1, Minor(t.I1, t.D0), into, ref count);
                Pair(t.I2, into, ref count);
                if (t.D1 >= 0)
                {
                    Ellipse(t.I3, Minor(t.I3, t.D1), into, ref count);
                }
                else
                {
                    Pair(t.I3, into, ref count);
                }

                break;
            case TermKind.EllipseBisector:
                Pair(t.I0, into, ref count);
                Pair(t.I1, into, ref count);
                Pair(t.I2, into, ref count);
                Ellipse(t.I3, Minor(t.I3, t.D0), into, ref count);
                break;
        }

        static void Pair(int i, Span<int> into, ref int count)
        {
            into[count++] = i;
            into[count++] = i + 1;
        }

        // The centre at c, the major axis's end at c + 2, the minor radius at b
        static void Ellipse(int c, int b, Span<int> into, ref int count)
        {
            Pair(c, into, ref count);
            Pair(c + 2, into, ref count);
            into[count++] = b;
        }
    }

    // A minor radius's index, from its ellipse's centre's and the offset a term keeps (Term.EllipseNormal)
    internal static int Minor(int center, double offset) => center + (int)offset;

    private static Jet EllipseJet(in Term t, ReadOnlySpan<double> x, ReadOnlySpan<int> vars, bool second)
    {
        var v = new Inputs(x, vars, second);
        switch (t.Kind)
        {
            case TermKind.EllipseOn:
            {
                // |P'| − a, P' the point in the stretched frame: sqrt(s²/a² + t²/b²) − a; for a circle (b = a), |P − C| − a
                var f = v.Frame(t.I1, t.I2);
                if (f.Degenerate)
                    return v.Zero;
                var (s, u) = f.Local(v.X(t.I0), v.Y(t.I0));
                return Jet.Sqrt(s * s / f.A2 + u * u / f.B2) - f.A;
            }

            case TermKind.EllipseLine:
            {
                // In the stretched frame, the centre a from the line A'B', on the side drawn: s·cross(A', B')/|B' − A'| − a
                var f = v.Frame(t.I2, t.I3);
                if (f.Degenerate)
                    return v.Zero;
                var (ax, ay) = f.Stretched(v.X(t.I0), v.Y(t.I0));
                var (bx, by) = f.Stretched(v.X(t.I1), v.Y(t.I1));
                var dx = bx - ax;
                var dy = by - ay;
                var length = Jet.Sqrt(dx * dx + dy * dy);
                if (length.Value == 0)
                    return v.Zero;
                return t.D0 * (ax * by - ay * bx) / length - f.A;
            }

            case TermKind.EllipseNormal:
            {
                // The line along the ellipse's tangent at P: −dot(w, d)/|d|, w the normal (s/a²)·m + (t/b²)·m⊥, which is P − C
                // for a circle; dot(w, d) = s·dot(d, m)/a² + t·cross(m, d)/b²
                var f = v.Frame(t.I1, Minor(t.I1, t.D0));
                if (f.Degenerate)
                    return v.Zero;
                var (s, u) = f.Local(v.X(t.I0), v.Y(t.I0));
                var dx = v.X(t.I3) - v.X(t.I2);
                var dy = v.Y(t.I3) - v.Y(t.I2);
                var length = Jet.Sqrt(dx * dx + dy * dy);
                if (length.Value == 0)
                    return v.Zero;
                var (sd, ud) = f.Vector(dx, dy);
                return -(s * sd / f.A2 + u * ud / f.B2) / length;
            }

            case TermKind.EllipseCross:
            {
                // The normals at the two points in line: cross(w₁, w₂)/|w₂|, w₂ = P₂ − C₂ for a circle or arc
                var f1 = v.Frame(t.I1, Minor(t.I1, t.D0));
                if (f1.Degenerate)
                    return v.Zero;
                var (w1x, w1y) = f1.Normal(v.X(t.I0), v.Y(t.I0));
                Jet w2x, w2y;
                if (t.D1 >= 0)
                {
                    var f2 = v.Frame(t.I3, Minor(t.I3, t.D1));
                    if (f2.Degenerate)
                        return v.Zero;
                    (w2x, w2y) = f2.Normal(v.X(t.I2), v.Y(t.I2));
                }
                else
                {
                    w2x = v.X(t.I2) - v.X(t.I3);
                    w2y = v.Y(t.I2) - v.Y(t.I3);
                }

                var length = Jet.Sqrt(w2x * w2x + w2y * w2y);
                if (length.Value == 0)
                    return v.Zero;
                return (w1x * w2y - w1y * w2x) / length;
            }

            case TermKind.EllipseBisector:
            {
                // In the stretched frame, P's signed distance from the perpendicular bisector of S'E', which passes through
                // the centre: dot(P' − (S' + E')/2, S' − E')/|S' − E'|
                var f = v.Frame(t.I3, Minor(t.I3, t.D0));
                if (f.Degenerate)
                    return v.Zero;
                var (px, py) = f.Stretched(v.X(t.I0), v.Y(t.I0));
                var (sx, sy) = f.Stretched(v.X(t.I1), v.Y(t.I1));
                var (ex, ey) = f.Stretched(v.X(t.I2), v.Y(t.I2));
                var wx = sx - ex;
                var wy = sy - ey;
                var length = Jet.Sqrt(wx * wx + wy * wy);
                if (length.Value == 0)
                    return v.Zero;
                var qx = px - (0.5 * sx + 0.5 * ex);
                var qy = py - (0.5 * sy + 0.5 * ey);
                return (qx * wx + qy * wy) / length;
            }

            default:
                return v.Zero;
        }
    }

    // The term's inputs as jets, each variable in its slot among the distinct variables
    private readonly ref struct Inputs
    {
        private readonly ReadOnlySpan<double> _x;
        private readonly ReadOnlySpan<int> _vars;
        private readonly bool _second;

        public Inputs(ReadOnlySpan<double> x, ReadOnlySpan<int> vars, bool second)
        {
            _x = x;
            _vars = vars;
            _second = second;
        }

        public Jet Zero => Jet.Constant(0, _vars.Length, _second);

        public Jet X(int i) => Jet.Variable(_x[i], _vars.BinarySearch(i), _vars.Length, _second);

        public Jet Y(int i) => X(i + 1);

        public Jet Scalar(int i) => X(i);

        public EllipseFrame Frame(int c, int b) => new(X(c), Y(c), X(c + 2), Y(c + 2), Scalar(b));
    }

    // An ellipse's frame from its centre, major axis's end and minor radius
    private readonly struct EllipseFrame
    {
        public EllipseFrame(in Jet cx, in Jet cy, in Jet mx, in Jet my, in Jet b)
        {
            Cx = cx;
            Cy = cy;
            Mx = mx - cx;
            My = my - cy;
            A2 = Mx * Mx + My * My;
            A = Jet.Sqrt(A2);
            B = b;
            B2 = b * b;
            Degenerate = A2.Value == 0 || B2.Value == 0;
        }

        public Jet Cx { get; }

        public Jet Cy { get; }

        public Jet Mx { get; }   // m = M − C

        public Jet My { get; }

        public Jet A2 { get; }

        public Jet A { get; }

        public Jet B { get; }

        public Jet B2 { get; }

        // No major axis, or no minor radius: the terms are taken as zero, and the solve reports the ellipse degenerate
        public bool Degenerate { get; }

        // (s, t) = (dot(P − C, m), cross(m, P − C))
        public (Jet S, Jet T) Local(in Jet px, in Jet py) => Vector(px - Cx, py - Cy);

        // (dot(v, m), cross(m, v)) of a vector v
        public (Jet S, Jet T) Vector(in Jet vx, in Jet vy) => (vx * Mx + vy * My, Mx * vy - My * vx);

        // (s/a, t/b): the point in the stretched frame, where the ellipse is the circle of radius a
        public (Jet X, Jet Y) Stretched(in Jet px, in Jet py)
        {
            var (s, t) = Local(px, py);
            return (s / A, t / B);
        }

        // w = (s/a²)·m + (t/b²)·m⊥, m⊥ = (−m_y, m_x): the outward normal at P, scaled so that it is P − C for a circle
        public (Jet X, Jet Y) Normal(in Jet px, in Jet py)
        {
            var (s, t) = Local(px, py);
            var p = s / A2;
            var q = t / B2;
            return (p * Mx - q * My, p * My + q * Mx);
        }
    }
}
