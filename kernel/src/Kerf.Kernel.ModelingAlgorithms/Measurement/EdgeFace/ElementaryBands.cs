// Kerf: the distance bands of elementary surfaces, segments, arcs and points as sign conditions on polynomials of a curve
// piece's homogeneous coordinates (decision 89603).
// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Geometry;

namespace Kerf.Engine.Intersection.EdgeFace;

/// <summary>A local frame: an origin and three unit axes.</summary>
internal readonly record struct LocalFrame(Vec Origin, Vec X, Vec Y, Vec Z)
{
    internal static LocalFrame Of(CoordinateSystem cs) =>
        new(Vec.Of(cs.Origin), Vec.Of(cs.XDirection), Vec.Of(cs.YDirection), Vec.Of(cs.ZDirection));

    internal static LocalFrame Of(Frame3D f) => new(Vec.Of(f.Origin), Vec.Of(f.XDirection), Vec.Of(f.YDirection), Vec.Of(f.ZDirection));

    /// <summary>The global axes at a point.</summary>
    internal static LocalFrame At(Vec origin) => new(origin, new Vec(1, 0, 0), new Vec(0, 1, 0), new Vec(0, 0, 1));

    internal Vec Local(Vec p)
    {
        Vec d = p - Origin;
        return new Vec(d.Dot(X), d.Dot(Y), d.Dot(Z));
    }

    /// <summary>The frame with its origin moved along Z by <paramref name="along"/> and, if <paramref name="flip"/>, Z (and
    /// Y, so it stays right-handed) reversed.</summary>
    internal LocalFrame Shifted(double along, bool flip) =>
        new(Origin + (Z * along), X, flip ? Y * -1 : Y, flip ? Z * -1 : Z);
}

/// <summary>
/// The sign of a surface's signed distance over a piece, for the sign walk: a polynomial whose certain signs are the
/// distance's, or a sign known over the whole piece (<see cref="Known"/>), or neither yet (<see cref="Halve"/>).
/// </summary>
internal readonly record struct SignForm(Bernstein? Polynomial, int Known, bool Halve)
{
    internal static SignForm Of(Bernstein p) => new(p, 0, false);
}

/// <summary>
/// A surface's band: the curve's points within the distance of an elementary surface (plane, cylinder, sphere, cone, ring
/// torus), with the signed polynomial whose sign tells the side, and the exact signed distance.
/// </summary>
internal abstract class SurfaceBand(double lower, double upper, LocalFrame frame) : PolynomialBand(lower, upper), ISurfaceSide
{
    protected LocalFrame Frame { get; } = frame;

    double ISurfaceSide.Signed(Vec p) => Signed(p);

    double ISurfaceSide.Distance(Vec p) => Distance(p);

    /// <summary>The exact signed distance (positive on the side the surface's local form calls outside).</summary>
    internal abstract double Signed(Vec p);

    internal override double Distance(Vec p) => Math.Abs(Signed(p));

    /// <summary>The sign of the signed distance over the piece (decision 89606).</summary>
    internal abstract SignForm SignOf(Piece piece);

    protected (Bernstein X, Bernstein Y, Bernstein Z, Bernstein W) Coordinates(Piece piece) => piece.Local(Frame);

    protected (Bernstein X, Bernstein Y, Bernstein Z, Bernstein W) Coordinates(Node node) =>
        ((Bernstein X, Bernstein Y, Bernstein Z, Bernstein W))(node.Parts ??= Coordinates(node.Piece));
}

/// <summary>A plane: the local z.</summary>
internal sealed class PlaneBand(double lower, double upper, LocalFrame frame) : SurfaceBand(lower, upper, frame)
{
    private static readonly Formula LowerForm = new Formula.All([new Formula.Atom(0), new Formula.Atom(1)]);
    private static readonly Formula UpperForm = new Formula.All([new Formula.Atom(2), new Formula.Atom(3)]);

    internal override int AtomCount => 4;

    protected override Formula LowerFormula => LowerForm;

    protected override Formula UpperFormula => UpperForm;

    internal override double Signed(Vec p) => Frame.Local(p).Z;

    internal override SignForm SignOf(Piece piece) => SignForm.Of(Coordinates(piece).Z);

    // |z| ≤ τ: τw − z ≥ 0 and z + τw ≥ 0
    internal override Bernstein MakeAtom(int index, Node node)
    {
        var (_, _, z, w) = Coordinates(node);
        double tau = index < 2 ? node.Lower : node.Upper;
        return index % 2 == 0 ? Bernstein.Combine(-1, z, tau, w) : Bernstein.Combine(1, z, tau, w);
    }
}

/// <summary>A cylinder of radius R about the local z axis, or a sphere of radius R about the local origin.</summary>
internal sealed class RoundBand(double lower, double upper, LocalFrame frame, double radius, bool sphere) : SurfaceBand(lower, upper, frame)
{
    private static readonly Formula LowerForm = new Formula.All([new Formula.Atom(0), new Formula.Atom(1)]);
    private static readonly Formula UpperForm = new Formula.All([new Formula.Atom(2), new Formula.Atom(3)]);

    internal override int AtomCount => 4;

    protected override Formula LowerFormula => LowerForm;

    protected override Formula UpperFormula => UpperForm;

    internal override double Signed(Vec p)
    {
        Vec l = Frame.Local(p);
        return (sphere ? l.Length : Math.Sqrt((l.X * l.X) + (l.Y * l.Y))) - radius;
    }

    private (Bernstein Rho2, Bernstein W2) Squares((Bernstein X, Bernstein Y, Bernstein Z, Bernstein W) c) =>
        (sphere ? Bernstein.Sum(Square(c.X), Square(c.Y), Square(c.Z)) : Bernstein.Sum(Square(c.X), Square(c.Y)), Square(c.W));

    internal override SignForm SignOf(Piece piece)
    {
        var (rho2, w2) = Squares(Coordinates(piece));
        return SignForm.Of(Bernstein.Combine(1, rho2, -radius * radius, w2));
    }

    // R − τ ≤ ρ ≤ R + τ: (R + τ)²w² − ρ² ≥ 0 and, where R > τ, ρ² − (R − τ)²w² ≥ 0
    internal override Bernstein MakeAtom(int index, Node node)
    {
        double tau = index < 2 ? node.Lower : node.Upper;
        if (index % 2 == 1 && !(radius > tau))
        {
            return Yes;
        }

        var (rho2, w2) = ((Bernstein, Bernstein))(node.Parts ??= Squares(Coordinates(node.Piece)));
        return index % 2 == 0
            ? Bernstein.Combine(-1, rho2, (radius + tau) * (radius + tau), w2)
            : Bernstein.Combine(1, rho2, -(radius - tau) * (radius - tau), w2);
    }
}

/// <summary>
/// A ring torus, major radius R about the local z axis, minor radius r, with r + the upper level below R. For s &lt; R the
/// distance from the core circle is at most s exactly where G_s ≤ 0, its other factor (ρ + R)² + z² − s² being positive.
/// G_s is written in the small quantities q = ρ² − R² and S = z² − s², G_s = (q + S)² + 4R²S (homogeneous: times w⁴),
/// which differ from the old (|p|² + R² − s²)² − 4R²ρ² only by rounding: terms of size R²r², not R⁴, so a thin band far
/// from the center is told apart (review 1's cost item 4; decision 89603's core-distance form stays beside it).
/// </summary>
internal sealed class TorusBand(double lower, double upper, LocalFrame frame, double major, double minor) : SurfaceBand(lower, upper, frame)
{
    // Lower: by G and by the core distance's necessary forms; upper: either G or the core distance's sufficient forms. The
    // G form comes first, so the core distance is made only where G leaves it open
    private static readonly Formula LowerForm = new Formula.All([new Formula.Atom(0), new Formula.Atom(1), new Formula.Atom(2), new Formula.Atom(3)]);

    private static readonly Formula UpperForm = new Formula.Any(
    [
        new Formula.All([new Formula.Atom(4), new Formula.Atom(5)]),
        new Formula.All([new Formula.Atom(6), new Formula.Atom(7)]),
    ]);

    private sealed class Parts
    {
        internal required Bernstein X { get; init; }
        internal required Bernstein Y { get; init; }
        internal required Bernstein Z { get; init; }
        internal required Bernstein W { get; init; }
        internal required Bernstein W2 { get; init; }
        internal required Bernstein Q { get; init; }
        internal required Bernstein Z2 { get; init; }
        internal CoreDistance? Core { get; set; }
    }

    internal override int AtomCount => 8;

    protected override Formula LowerFormula => LowerForm;

    protected override Formula UpperFormula => UpperForm;

    internal override double Signed(Vec p)
    {
        Vec l = Frame.Local(p);
        double rho = Math.Sqrt((l.X * l.X) + (l.Y * l.Y)) - major;
        return Math.Sqrt((rho * rho) + (l.Z * l.Z)) - minor;
    }

    private Parts Make(Piece piece)
    {
        var (x, y, z, w) = Coordinates(piece);
        Bernstein w2 = Square(w);
        Bernstein q = Bernstein.Sum(Square(x), Square(y), Bernstein.Combine(-major * major, w2, 0, w2));
        return new Parts { X = x, Y = y, Z = z, W = w, W2 = w2, Q = q, Z2 = Square(z) };
    }

    private Bernstein G(Parts p, double s)
    {
        Bernstein big = Bernstein.Combine(1, p.Z2, -s * s, p.W2), bigW2 = Times(big, p.W2);
        return Bernstein.Sum(Square(Bernstein.Sum(p.Q, big)), Bernstein.Combine(4 * major * major, bigW2, 0, bigW2));
    }

    internal override SignForm SignOf(Piece piece) => SignForm.Of(G(Make(piece), minor));

    internal override Bernstein MakeAtom(int index, Node node)
    {
        var parts = (Parts)(node.Parts ??= Make(node.Piece));
        double tau = index < 4 ? node.Lower : node.Upper;
        bool inner = minor > tau;
        CoreDistance Core() => parts.Core ??= new CoreDistance(parts.X, parts.Y, parts.Z, parts.W, major);
        return index switch
        {
            // r − τ ≤ d ≤ r + τ by G: −G(r + τ) ≥ 0 and G(r − τ) ≥ 0
            0 or 4 => Bernstein.Combine(-1, G(parts, minor + tau), 0, G(parts, minor + tau)),
            1 or 5 => inner ? G(parts, minor - tau) : Yes,
            // The core distance: necessary forms for the lower level
            2 => Core().WithinPossibly(minor + tau) ?? Yes,
            3 => inner ? Core().BeyondPossibly(minor - tau) : Yes,
            // and sufficient ones for the upper
            6 => Core().WithinSurely(minor + tau),
            _ => inner ? Core().BeyondSurely(minor - tau) ?? No : Yes,
        };
    }
}

/// <summary>
/// One nappe of a cone, in a frame at its apex whose z points into the nappe: in the meridian half-plane (ρ, ζ) the nappe is
/// the ray from the apex along (a, c) = (|sin α|, cos α). The distance is |cρ − aζ| where the foot on the line lies on the
/// ray (aρ + cζ ≥ 0), else the distance from the apex. With ρ = √ρ² the band is a case split of polynomials of degree 2n:
/// cρ − aζ ≤ τ ⇔ aζ + τ ≥ 0 ∧ c²ρ² ≤ (aζ + τ)²; cρ − aζ ≥ −τ ⇔ aζ − τ ≤ 0 ∨ c²ρ² ≥ (aζ − τ)²; aρ + cζ ≥ 0 ⇔ ζ ≥ 0 ∨
/// a²ρ² ≥ c²ζ²; or within τ of the apex. The signed distance has the sign of cρ − aζ everywhere (behind the apex, where
/// the apex is nearest, it is positive), and cρ − aζ &gt; 0 ⇔ ζ &lt; 0 ∨ c²ρ² &gt; a²ζ²: so the sign walk reads c²ρ² − a²ζ²
/// only where ζ is certainly positive (review 1's M3: within about T of the apex it read the mirrored nappe).
/// </summary>
internal sealed class ConeBand(double lower, double upper, LocalFrame apexFrame, double sine, double cosine) : SurfaceBand(lower, upper, apexFrame)
{
    private static readonly Formula OnRay = new Formula.Any([new Formula.Atom(0), new Formula.Atom(1)]);
    private static readonly Formula LowerForm = Level(2);
    private static readonly Formula UpperForm = Level(7);

    private static Formula Level(int at) => new Formula.Any(
    [
        new Formula.All([OnRay, new Formula.Atom(at), new Formula.Atom(at + 1), new Formula.Any([new Formula.Atom(at + 2), new Formula.Atom(at + 3)])]),
        new Formula.Atom(at + 4),
    ]);

    private sealed class Parts
    {
        internal required Bernstein Zeta { get; init; }
        internal required Bernstein W { get; init; }
        internal required Bernstein Rho2 { get; init; }
        internal required Bernstein Zeta2 { get; init; }
        internal required Bernstein W2 { get; init; }
    }

    internal override int AtomCount => 12;

    protected override Formula LowerFormula => LowerForm;

    protected override Formula UpperFormula => UpperForm;

    internal override double Signed(Vec p)
    {
        Vec l = Frame.Local(p);
        double rho = Math.Sqrt((l.X * l.X) + (l.Y * l.Y)), zeta = l.Z;
        return (sine * rho) + (cosine * zeta) >= 0 ? (cosine * rho) - (sine * zeta) : Math.Sqrt((rho * rho) + (zeta * zeta));
    }

    private Parts Make(Piece piece)
    {
        var (x, y, z, w) = Coordinates(piece);
        return new Parts { Zeta = z, W = w, Rho2 = Bernstein.Sum(Square(x), Square(y)), Zeta2 = Square(z), W2 = Square(w) };
    }

    internal override SignForm SignOf(Piece piece)
    {
        Parts p = Make(piece);
        int zeta = p.Zeta.Sign();
        if (zeta < 0)
        {
            // Behind the apex's plane: outside, the apex or the nappe nearest
            return new SignForm(null, 1, false);
        }

        Bernstein quadratic = Bernstein.Combine(cosine * cosine, p.Rho2, -sine * sine, p.Zeta2);
        if (zeta > 0)
        {
            return SignForm.Of(quadratic);
        }

        // ζ of either sign: certainly outside where the quadratic is certainly positive; within rounding of the apex
        // throughout, the quadratic's own walk (all nought: tangent there); else halve until ζ's sign is certain
        if (quadratic.Sign() > 0)
        {
            return new SignForm(null, 1, false);
        }

        bool tiny = true;
        for (int k = 0; k <= p.Zeta.Degree && tiny; k++)
        {
            tiny = p.Zeta.SignOf(k) == 0;
        }

        return tiny ? SignForm.Of(quadratic) : new SignForm(null, 0, true);
    }

    internal override Bernstein MakeAtom(int index, Node node)
    {
        var p = (Parts)(node.Parts ??= Make(node.Piece));
        double a = sine, c = cosine;
        switch (index)
        {
            case 0:
                return p.Zeta;                                                  // ζ ≥ 0
            case 1:
                return Bernstein.Combine(a * a, p.Rho2, -c * c, p.Zeta2);      // a²ρ² − c²ζ² ≥ 0
        }

        double tau = index < 7 ? node.Lower : node.Upper;
        Bernstein plus = Bernstein.Combine(a, p.Zeta, tau, p.W), minus = Bernstein.Combine(a, p.Zeta, -tau, p.W);
        return ((index - 2) % 5) switch
        {
            0 => plus,                                                          // aζ + τ ≥ 0
            1 => Lin(1, Square(plus), -c * c, p.Rho2),                          // (aζ + τ)² − c²ρ² ≥ 0
            2 => Bernstein.Combine(-1, minus, 0, minus),                        // τ − aζ ≥ 0
            3 => Lin(c * c, p.Rho2, -1, Square(minus)),                         // c²ρ² − (aζ − τ)² ≥ 0
            _ => Lin(tau * tau, p.W2, -1, Bernstein.Sum(p.Rho2, p.Zeta2)),      // within τ of the apex
        };
    }
}

/// <summary>The ball about a point (a vertex, or a segment's or arc's end).</summary>
internal sealed class BallBand(double lower, double upper, Vec center) : PolynomialBand(lower, upper)
{
    private static readonly Formula LowerForm = new Formula.Atom(0);
    private static readonly Formula UpperForm = new Formula.Atom(1);

    internal override int AtomCount => 2;

    protected override Formula LowerFormula => LowerForm;

    protected override Formula UpperFormula => UpperForm;

    internal override double Distance(Vec p) => (p - center).Length;

    internal override Bernstein MakeAtom(int index, Node node)
    {
        var (r2, w2) = ((Bernstein, Bernstein))(node.Parts ??= Squares(node.Piece));
        double tau = index == 0 ? node.Lower : node.Upper;
        return Bernstein.Combine(-1, r2, tau * tau, w2);
    }

    private (Bernstein R2, Bernstein W2) Squares(Piece piece)
    {
        var (x, y, z, w) = piece.Local(LocalFrame.At(center));
        return (Bernstein.Sum(Square(x), Square(y), Square(z)), Square(w));
    }
}

/// <summary>A line segment's tube: within the distance of the line and between the ends' planes, or of either end.</summary>
internal sealed class SegmentBand(double lower, double upper, Vec start, Vec end) : PolynomialBand(lower, upper)
{
    private static readonly Formula LowerForm = Level(2);
    private static readonly Formula UpperForm = Level(5);

    private readonly double _length = (end - start).Length;
    private readonly LocalFrame _frame = Frame(start, end);

    private sealed class Parts
    {
        internal required Bernstein Z { get; init; }
        internal required Bernstein W { get; init; }
        internal required Bernstein Rho2 { get; init; }
        internal required Bernstein W2 { get; init; }
        internal required Bernstein Z2 { get; init; }
        internal required Bernstein Beyond2 { get; init; }
    }

    private static Formula Level(int at) => new Formula.Any(
    [
        new Formula.All([new Formula.Atom(0), new Formula.Atom(1), new Formula.Atom(at)]),
        new Formula.Atom(at + 1), new Formula.Atom(at + 2),
    ]);

    private static LocalFrame Frame(Vec start, Vec end)
    {
        Vec z = (end - start) * (1 / (end - start).Length);
        Vec x = Math.Abs(z.X) < 0.6 ? new Vec(1, 0, 0) : new Vec(0, 1, 0);
        x -= z * x.Dot(z);
        x *= 1 / x.Length;
        return new LocalFrame(start, x, z.Cross(x), z);
    }

    internal override int AtomCount => 8;

    protected override Formula LowerFormula => LowerForm;

    protected override Formula UpperFormula => UpperForm;

    internal override double Distance(Vec p)
    {
        Vec l = _frame.Local(p);
        double along = Math.Clamp(l.Z, 0, _length);
        return new Vec(l.X, l.Y, l.Z - along).Length;
    }

    private Parts Make(Piece piece)
    {
        var (x, y, z, w) = piece.Local(_frame);
        Bernstein beyond = Bernstein.Combine(1, z, -_length, w);
        return new Parts { Z = z, W = w, Rho2 = Bernstein.Sum(Square(x), Square(y)), W2 = Square(w), Z2 = Square(z), Beyond2 = Square(beyond) };
    }

    internal override Bernstein MakeAtom(int index, Node node)
    {
        var p = (Parts)(node.Parts ??= Make(node.Piece));
        switch (index)
        {
            case 0:
                return p.Z;                                         // past the start's plane
            case 1:
                return Bernstein.Combine(-1, p.Z, _length, p.W);    // before the end's plane
        }

        double tau = index < 5 ? node.Lower : node.Upper;
        return ((index - 2) % 3) switch
        {
            0 => Bernstein.Combine(-1, p.Rho2, tau * tau, p.W2),
            1 => Lin(tau * tau, p.W2, -1, Bernstein.Sum(p.Rho2, p.Z2)),
            _ => Lin(tau * tau, p.W2, -1, Bernstein.Sum(p.Rho2, p.Beyond2)),
        };
    }
}

/// <summary>
/// A circular arc's tube (radius R, angles [θ0, θ1] in its frame): within the distance of the circle (by
/// <see cref="CoreDistance"/>, the distance below R) where the point's angle is in the arc, or of either end. The angle range
/// is cut into sectors of at most a half turn, each two linear conditions.
/// </summary>
internal sealed class ArcBand : PolynomialBand
{
    private readonly LocalFrame _frame;
    private readonly double _radius, _first, _last;
    private readonly Vec _start, _end;
    private readonly bool _full;
    private readonly int _sectors;
    private readonly Formula _lower, _upper;

    private sealed class Parts
    {
        internal required Bernstein X { get; init; }
        internal required Bernstein Y { get; init; }
        internal required Bernstein Z { get; init; }
        internal required Bernstein W { get; init; }
        internal CoreDistance? Core { get; set; }
        internal (Bernstein R2, Bernstein W2)? Start { get; set; }
        internal (Bernstein R2, Bernstein W2)? End { get; set; }
    }

    internal ArcBand(double lower, double upper, LocalFrame frame, double radius, double first, double last) : base(lower, upper)
    {
        _frame = frame;
        _radius = radius;
        _first = first;
        _last = last;
        _full = last - first >= (2 * Math.PI) - 1e-12;
        _sectors = _full ? 0 : (int)Math.Ceiling(((_last - _first) / Math.PI) - 1e-12);
        _start = frame.Origin + (frame.X * (radius * Math.Cos(first))) + (frame.Y * (radius * Math.Sin(first)));
        _end = frame.Origin + (frame.X * (radius * Math.Cos(last))) + (frame.Y * (radius * Math.Sin(last)));
        // Atoms: the sectors' two conditions each, then per level the circle and the two ends
        var sectors = Enumerable.Range(0, _sectors).Select(k => (Formula)new Formula.All([new Formula.Atom(2 * k), new Formula.Atom((2 * k) + 1)])).ToArray();
        Formula Level(int at) => _full
            ? new Formula.Atom(at)
            : new Formula.Any([new Formula.All([new Formula.Atom(at), new Formula.Any(sectors)]), new Formula.Atom(at + 1), new Formula.Atom(at + 2)]);
        _lower = Level(2 * _sectors);
        _upper = Level((2 * _sectors) + 3);
    }

    internal override int AtomCount => (2 * _sectors) + 6;

    protected override Formula LowerFormula => _lower;

    protected override Formula UpperFormula => _upper;

    internal override double Distance(Vec p)
    {
        Vec l = _frame.Local(p);
        double angle = Math.Atan2(l.Y, l.X);
        double turn = (angle - _first) % (2 * Math.PI);
        angle = _first + (turn < 0 ? turn + (2 * Math.PI) : turn);

        double rho = Math.Sqrt((l.X * l.X) + (l.Y * l.Y)) - _radius;
        double toCircle = Math.Sqrt((rho * rho) + (l.Z * l.Z));
        return _full || angle <= _last ? toCircle : Math.Min((p - _start).Length, (p - _end).Length);
    }

    private static (Bernstein R2, Bernstein W2) Ball(Piece piece, Vec at)
    {
        var (ex, ey, ez, ew) = piece.Local(LocalFrame.At(at));
        return (Bernstein.Sum(Square(ex), Square(ey), Square(ez)), Square(ew));
    }

    internal override Bernstein MakeAtom(int index, Node node)
    {
        var p = (Parts)(node.Parts ??= MakeParts(node.Piece));
        if (index < 2 * _sectors)
        {
            int k = index / 2;
            double a0 = _first + ((_last - _first) * k / _sectors), a1 = _first + ((_last - _first) * (k + 1) / _sectors);
            // cross(u0, p) ≥ 0 and cross(p, u1) ≥ 0, u the unit directions of the sector's sides
            return index % 2 == 0 ? Bernstein.Combine(Math.Cos(a0), p.Y, -Math.Sin(a0), p.X) : Bernstein.Combine(Math.Sin(a1), p.X, -Math.Cos(a1), p.Y);
        }

        int level = (index - (2 * _sectors)) / 3, which = (index - (2 * _sectors)) % 3;
        double tau = level == 0 ? node.Lower : node.Upper;
        if (which == 0)
        {
            CoreDistance core = p.Core ??= new CoreDistance(p.X, p.Y, p.Z, p.W, _radius);
            return level == 0 ? core.WithinPossibly(tau) ?? Yes : core.WithinSurely(tau);
        }

        var (r2, w2) = which == 1 ? p.Start ??= Ball(node.Piece, _start) : p.End ??= Ball(node.Piece, _end);
        return Bernstein.Combine(-1, r2, tau * tau, w2);
    }

    private Parts MakeParts(Piece piece)
    {
        var (x, y, z, w) = piece.Local(_frame);
        return new Parts { X = x, Y = y, Z = z, W = w };
    }
}

/// <summary>
/// The distance from a circle of radius R about the local z axis (in the plane z = 0), as polynomials that stay well
/// conditioned however thin the band: with q = ρ² − R², the distance² is q²/(ρ + R)² + z², and ρ + R lies in [A, B] over
/// the piece, from the bounds of q (decision 89603). So q²/B² + z² ≤ d² ≤ q²/A² + z², each side a polynomial of small
/// quantities near the circle, and the bounds close as the piece shrinks.
/// </summary>
internal sealed class CoreDistance
{
    private readonly Bernstein _q2, _zw, _w4;
    private readonly double _a2, _b2;

    internal CoreDistance(Bernstein x, Bernstein y, Bernstein z, Bernstein w, double radius)
    {
        Bernstein w2 = Bernstein.Multiply(w, w);
        Bernstein q = Bernstein.Sum(Bernstein.Multiply(x, x), Bernstein.Multiply(y, y), Bernstein.Combine(-radius * radius, w2, 0, w2));
        var (qMin, qMax) = Bernstein.RatioBounds(q, w2);
        double a = (Math.Sqrt(Math.Max(0, qMin + (radius * radius))) + radius) * (1 - (8 * Bernstein.Unit));
        double b = double.IsFinite(qMax) ? (Math.Sqrt(Math.Max(0, qMax + (radius * radius))) + radius) * (1 + (8 * Bernstein.Unit)) : double.PositiveInfinity;
        _a2 = a * a;
        _b2 = b * b;
        _q2 = Bernstein.Multiply(q, q);
        _zw = Bernstein.Multiply(Bernstein.Multiply(z, z), w2);
        _w4 = Bernstein.Multiply(w2, w2);
    }

    private Bernstein AtMost(double s, double c2) =>
        Bernstein.Sum(Bernstein.Combine(s * s * c2, _w4, -1, _q2), Bernstein.Combine(-c2, _zw, 0, _zw));

    private Bernstein AtLeast(double s, double c2) =>
        Bernstein.Sum(Bernstein.Combine(1, _q2, -s * s * c2, _w4), Bernstein.Combine(c2, _zw, 0, _zw));

    /// <summary>Within s: a sufficient condition (d² ≤ q²/A² + z² ≤ s²).</summary>
    internal Bernstein WithinSurely(double s) => AtMost(s, _a2);

    /// <summary>Within s: a necessary condition (q²/B² + z² ≤ d² ≤ s²); none (null) where B isn't known.</summary>
    internal Bernstein? WithinPossibly(double s) => double.IsFinite(_b2) ? AtMost(s, _b2) : null;

    /// <summary>At least s away: a sufficient condition; none (null) where B isn't known.</summary>
    internal Bernstein? BeyondSurely(double s) => double.IsFinite(_b2) ? AtLeast(s, _b2) : null;

    /// <summary>At least s away: a necessary condition.</summary>
    internal Bernstein BeyondPossibly(double s) => AtLeast(s, _a2);
}
