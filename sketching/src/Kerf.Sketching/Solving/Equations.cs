namespace Kerf.Sketching.Solving;

/// <summary>The kinds of term a residual is a sum of (sketching/docs/equations.md gives each one's formula).</summary>
internal enum TermKind : byte
{
    /// <summary>No term.</summary>
    None,

    /// <summary>Σ cᵢ·xᵢ over up to three variables: <c>I0..I2</c>, coefficients <c>D0..D2</c> (an index of -1 is unused).</summary>
    Linear,

    /// <summary>c·|Q − P|: P at <c>I0</c>, Q at <c>I1</c>, c in <c>D0</c>.</summary>
    Distance,

    /// <summary>
    /// s·cross(B − A, X − A)/|B − A|, the signed distance of X from the line AB (left positive, for s = 1): X the point at
    /// <c>I0</c>, or the middle of it and <c>I1</c>; A at <c>I2</c>, B at <c>I3</c>; s in <c>D0</c>.
    /// </summary>
    PointLine,

    /// <summary>
    /// (c·cross(u, v) − s·dot(u, v))/|v|, with u = B₁ − A₁ and v = B₂ − A₂: |u|·sin(φ − θ) for φ the angle from u to v
    /// and (c, s) = (cos θ, sin θ). A₁, B₁, A₂, B₂ at <c>I0..I3</c>; c, s in <c>D0</c>, <c>D1</c>.
    /// </summary>
    Angle,

    /// <summary>dot(P − (S + E)/2, S − E)/|S − E|: P's signed distance from the perpendicular bisector of SE. P, S, E at <c>I0..I2</c>.</summary>
    Bisector,

    /// <summary>
    /// c·Σₖ Nₖ(t)·x[I0 + 2k]: one coordinate of a spline's point at the parameter t (unit 19D2). <c>I0</c> the first control
    /// point's x or y, <c>I1</c> the count of control points, <c>I2</c> the degree, <c>I3</c> t's index; c in <c>D0</c>.
    /// </summary>
    SplinePoint,

    /// <summary>
    /// c·dot(w, B − A)/|B − A|: one component of the unit vector from A to B, or of it turned a quarter (an offset's normal
    /// along a line, or its radial direction on an arc; Swarf's request 36). A at <c>I0</c>, B at <c>I1</c>; c in <c>D0</c>,
    /// the fixed unit vector w in <c>D1</c>, <c>D2</c>.
    /// </summary>
    Unit,

    /// <summary>
    /// A point on an ellipse (unit 19D1): |P'| − a, P' the point in the ellipse's frame stretched to a circle of radius a.
    /// P at <c>I0</c>; the ellipse's centre at <c>I1</c> (its major axis's end following), its minor radius at <c>I2</c>.
    /// </summary>
    EllipseOn,

    /// <summary>
    /// A line tangent to an ellipse, in its stretched frame: s·cross(A', B')/|B' − A'| − a. A, B at <c>I0</c>, <c>I1</c>;
    /// the ellipse's centre at <c>I2</c>, its minor radius at <c>I3</c>; s in <c>D0</c>.
    /// </summary>
    EllipseLine,

    /// <summary>
    /// A line along an ellipse's tangent at P: −dot(w, B − A)/|B − A|, w the ellipse's normal there. P at <c>I0</c>; the
    /// ellipse's centre at <c>I1</c>, its minor radius at <c>I1</c> + <c>D0</c>; A, B at <c>I2</c>, <c>I3</c>.
    /// </summary>
    EllipseNormal,

    /// <summary>
    /// Two curves' normals in line at P₁ and P₂: cross(w₁, w₂)/|w₂|. P₁ at <c>I0</c> on the ellipse of centre <c>I1</c>
    /// and minor radius at <c>I1</c> + <c>D0</c>; P₂ at <c>I2</c> on the ellipse of centre <c>I3</c> and minor radius at
    /// <c>I3</c> + <c>D1</c>, or, if <c>D1</c> is -1, the circle or arc of centre <c>I3</c> (w₂ = P₂ − c₂).
    /// </summary>
    EllipseCross,

    /// <summary>
    /// P's signed distance from the bisector of an elliptical arc, in the stretched frame: dot(P' − (S' + E')/2, S' − E')/|S' − E'|.
    /// P, S, E at <c>I0..I2</c>; the ellipse's centre at <c>I3</c>, its minor radius at <c>I3</c> + <c>D0</c>.
    /// </summary>
    EllipseBisector,
}

/// <summary>
/// One term of a residual. Points are given by the index of their x coordinate, their y following it; a scalar (a
/// circle's radius) by its own index.
/// </summary>
internal readonly record struct Term(TermKind Kind, int I0 = -1, int I1 = -1, int I2 = -1, int I3 = -1, double D0 = 0, double D1 = 0, double D2 = 0)
{
    public static Term Linear(int i0, double c0, int i1 = -1, double c1 = 0, int i2 = -1, double c2 = 0) => new(TermKind.Linear, i0, i1, i2, -1, c0, c1, c2);

    public static Term Distance(int p, int q, double c = 1) => new(TermKind.Distance, p, q, D0: c);

    public static Term PointLine(int x, int a, int b, double s = 1, int x2 = -1) => new(TermKind.PointLine, x, x2, a, b, s);

    public static Term Angle(int a1, int b1, int a2, int b2, double cos, double sin) => new(TermKind.Angle, a1, b1, a2, b2, cos, sin);

    public static Term Bisector(int p, int s, int e) => new(TermKind.Bisector, p, s, e);

    public static Term Unit(int a, int b, double c, double wx, double wy) => new(TermKind.Unit, a, b, D0: c, D1: wx, D2: wy);

        public static Term SplinePoint(int first, int count, int degree, int parameter, double c = 1) => new(TermKind.SplinePoint, first, count, degree, parameter, c);

    // An ellipse is given by its centre's index c (its major axis's end at c + 2) and its minor radius's index b; where a
    // term has no index left for b, it keeps b − c, a small whole number, exactly, in a coefficient (so a term stays four
    // indices and three coefficients, and a row the size it was before ellipses)
    public static Term EllipseOn(int p, int c, int b) => new(TermKind.EllipseOn, p, c, b);

    public static Term EllipseLine(int a, int bEnd, int c, int b, double side) => new(TermKind.EllipseLine, a, bEnd, c, b, side);

    public static Term EllipseNormal(int p, int c, int b, int a, int bEnd) => new(TermKind.EllipseNormal, p, c, a, bEnd, b - c);

    public static Term EllipseCross(int p1, int c1, int b1, int p2, int c2, int b2) =>
        new(TermKind.EllipseCross, p1, c1, p2, c2, b1 - c1, b2 < 0 ? -1 : b2 - c2);

    public static Term EllipseBisector(int p, int s, int e, int c, int b) => new(TermKind.EllipseBisector, p, s, e, c, b - c);
}

/// <summary>
/// One residual equation, T₁ + T₂ + T₃ + constant = 0, in millimetres, and whose it is: <see cref="Owner"/> indexes the
/// system's owners (a constraint's id, or an arc's for its equal radii).
/// </summary>
internal readonly record struct Row(int Owner, Term T1, Term T2, Term T3, double Constant)
{
    public Row(int owner, Term t1, double constant = 0) : this(owner, t1, default, default, constant) { }

    public Row(int owner, Term t1, Term t2, double constant = 0) : this(owner, t1, t2, default, constant) { }
}

/// <summary>
/// The residuals and their analytic derivatives (decision 2482: only + − × ÷ and √, each sum in the order written).
/// </summary>
internal static partial class Equations
{
    /// <summary>
    /// The row's residual at <paramref name="x"/>; if <paramref name="gradient"/> isn't empty (one element for each
    /// variable, zero on entry), its derivatives are added into it.
    /// </summary>
    public static double Evaluate(in Row row, ReadOnlySpan<double> x, Span<double> gradient)
    {
        double value = Term(row.T1, x, gradient);
        if (row.T2.Kind != TermKind.None)
            value += Term(row.T2, x, gradient);
        if (row.T3.Kind != TermKind.None)
            value += Term(row.T3, x, gradient);
        return value + row.Constant;
    }

    private static double Term(in Term t, ReadOnlySpan<double> x, Span<double> g)
    {
        bool d = !g.IsEmpty;
        switch (t.Kind)
        {
            case TermKind.Linear:
            {
                double v = t.D0 * x[t.I0];
                if (d)
                    g[t.I0] += t.D0;
                if (t.I1 >= 0)
                {
                    v += t.D1 * x[t.I1];
                    if (d)
                        g[t.I1] += t.D1;
                }

                if (t.I2 >= 0)
                {
                    v += t.D2 * x[t.I2];
                    if (d)
                        g[t.I2] += t.D2;
                }

                return v;
            }

            case TermKind.Distance:
            {
                int p = t.I0, q = t.I1;
                double dx = x[q] - x[p], dy = x[q + 1] - x[p + 1];
                double length = Math.Sqrt(dx * dx + dy * dy);
                if (d && length > 0)
                {
                    // ∂|Q − P|/∂Q = (Q − P)/|Q − P|, and the opposite for P; at Q = P there is no direction, and nothing is added
                    double gx = t.D0 * dx / length, gy = t.D0 * dy / length;
                    g[q] += gx;
                    g[q + 1] += gy;
                    g[p] -= gx;
                    g[p + 1] -= gy;
                }

                return t.D0 * length;
            }

            case TermKind.PointLine:
            {
                int a = t.I2, b = t.I3;
                double px = x[t.I0], py = x[t.I0 + 1];
                if (t.I1 >= 0)
                {
                    px = 0.5 * px + 0.5 * x[t.I1];
                    py = 0.5 * py + 0.5 * x[t.I1 + 1];
                }

                double dx = x[b] - x[a], dy = x[b + 1] - x[a + 1];
                double ex = px - x[a], ey = py - x[a + 1];
                double length = Math.Sqrt(dx * dx + dy * dy);
                if (length == 0)
                    return 0;   // no line: the residual and its derivatives are taken as zero (the solve reports it degenerate)
                double cross = dx * ey - dy * ex;
                double s = t.D0;
                if (d)
                {
                    // value = s·cross(d, e)/L; ∂/∂e = s·(−dy, dx)/L; ∂/∂d = s·((ey, −ex)/L − cross·d/L³)
                    double l3 = length * length * length;
                    double gex = s * -dy / length, gey = s * dx / length;
                    double gdx = s * (ey / length - cross * dx / l3), gdy = s * (-ex / length - cross * dy / l3);
                    if (t.I1 >= 0)
                    {
                        g[t.I0] += 0.5 * gex;
                        g[t.I0 + 1] += 0.5 * gey;
                        g[t.I1] += 0.5 * gex;
                        g[t.I1 + 1] += 0.5 * gey;
                    }
                    else
                    {
                        g[t.I0] += gex;
                        g[t.I0 + 1] += gey;
                    }

                    g[b] += gdx;
                    g[b + 1] += gdy;
                    g[a] -= gex + gdx;
                    g[a + 1] -= gey + gdy;
                }

                return s * cross / length;
            }

            case TermKind.Angle:
            {
                int a1 = t.I0, b1 = t.I1, a2 = t.I2, b2 = t.I3;
                double ux = x[b1] - x[a1], uy = x[b1 + 1] - x[a1 + 1];
                double vx = x[b2] - x[a2], vy = x[b2 + 1] - x[a2 + 1];
                double length = Math.Sqrt(vx * vx + vy * vy);
                if (length == 0)
                    return 0;   // no direction: as for PointLine
                double c = t.D0, s = t.D1;
                double n = c * (ux * vy - uy * vx) - s * (ux * vx + uy * vy);
                if (d)
                {
                    // value = N/|v|; ∂N/∂u = (c·vy − s·vx, −c·vx − s·vy); ∂N/∂v = (−c·uy − s·ux, c·ux − s·uy);
                    // ∂/∂v also has −N·v/|v|³
                    double l3 = length * length * length;
                    double gux = (c * vy - s * vx) / length, guy = (-c * vx - s * vy) / length;
                    double gvx = (-c * uy - s * ux) / length - n * vx / l3, gvy = (c * ux - s * uy) / length - n * vy / l3;
                    g[b1] += gux;
                    g[b1 + 1] += guy;
                    g[a1] -= gux;
                    g[a1 + 1] -= guy;
                    g[b2] += gvx;
                    g[b2 + 1] += gvy;
                    g[a2] -= gvx;
                    g[a2 + 1] -= gvy;
                }

                return n / length;
            }

            case TermKind.Bisector:
            {
                int p = t.I0, sIndex = t.I1, e = t.I2;
                double wx = x[sIndex] - x[e], wy = x[sIndex + 1] - x[e + 1];
                double qx = x[p] - (0.5 * x[sIndex] + 0.5 * x[e]), qy = x[p + 1] - (0.5 * x[sIndex + 1] + 0.5 * x[e + 1]);
                double length = Math.Sqrt(wx * wx + wy * wy);
                if (length == 0)
                    return 0;   // no chord: as for PointLine
                double dot = qx * wx + qy * wy;
                if (d)
                {
                    // value = dot(q, w)/|w|, q = P − (S + E)/2, w = S − E: ∂/∂P = w/|w|; ∂/∂w = q/|w| − dot·w/|w|³;
                    // S gets −½·∂/∂P + ∂/∂w, E gets −½·∂/∂P − ∂/∂w
                    double l3 = length * length * length;
                    double gpx = wx / length, gpy = wy / length;
                    double gwx = qx / length - dot * wx / l3, gwy = qy / length - dot * wy / l3;
                    g[p] += gpx;
                    g[p + 1] += gpy;
                    g[sIndex] += gwx - 0.5 * gpx;
                    g[sIndex + 1] += gwy - 0.5 * gpy;
                    g[e] -= gwx + 0.5 * gpx;
                    g[e + 1] -= gwy + 0.5 * gpy;
                }

                return dot / length;
            }

            case TermKind.SplinePoint:
                return SplineTerm(t, x, g);

            case TermKind.Unit:
            {
                int a = t.I0, b = t.I1;
                double vx = x[b] - x[a], vy = x[b + 1] - x[a + 1];
                double length = Math.Sqrt(vx * vx + vy * vy);
                if (length == 0)
                    return 0;   // no direction: as for PointLine
                double c = t.D0, wx = t.D1, wy = t.D2;
                double dot = wx * vx + wy * vy;
                if (d)
                {
                    // value = c·dot(w, v)/|v|; ∂/∂v = c·(w/|v| − dot·v/|v|³), B gets it and A its opposite
                    double l3 = length * length * length;
                    double gx = c * (wx / length - dot * vx / l3), gy = c * (wy / length - dot * vy / l3);
                    g[b] += gx;
                    g[b + 1] += gy;
                    g[a] -= gx;
                    g[a + 1] -= gy;
                }

                return c * dot / length;
            }

            case >= TermKind.EllipseOn:
                return EllipseTerm(t, x, g);

            default:
                return 0;
        }
    }
}
