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
/// A surface's band: the curve's points within the distance of an elementary surface (plane, cylinder, sphere, cone, ring
/// torus), with the signed polynomial whose sign tells the side, and the exact signed distance.
/// </summary>
internal abstract class SurfaceBand(double lower, double upper, LocalFrame frame) : PolynomialBand(lower, upper)
{
    protected LocalFrame Frame { get; } = frame;

    /// <summary>The exact signed distance (positive on the side the surface's local form calls outside).</summary>
    internal abstract double Signed(Vec p);

    internal override double Distance(Vec p) => Math.Abs(Signed(p));

    /// <summary>A polynomial over the piece whose sign is the signed distance's wherever the point is within the band.</summary>
    internal abstract Bernstein SignedPolynomial(Piece piece);

    protected (Bernstein X, Bernstein Y, Bernstein Z, Bernstein W) Coordinates(Piece piece) =>
        piece.Local(Frame.Origin, Frame.X, Frame.Y, Frame.Z);
}

/// <summary>A plane: the local z.</summary>
internal sealed class PlaneBand(double lower, double upper, LocalFrame frame) : SurfaceBand(lower, upper, frame)
{
    internal override double Signed(Vec p) => Frame.Local(p).Z;

    internal override Bernstein SignedPolynomial(Piece piece) => Coordinates(piece).Z;

    protected override (Bernstein[] Atoms, Formula Lower, Formula Upper) Build(Piece piece)
    {
        var (_, _, z, w) = Coordinates(piece);
        // |z| ≤ τ: τw − z ≥ 0 and z + τw ≥ 0
        Bernstein[] atoms =
        [
            Bernstein.Combine(-1, z, Lower, w), Bernstein.Combine(1, z, Lower, w),
            Bernstein.Combine(-1, z, Upper, w), Bernstein.Combine(1, z, Upper, w),
        ];
        return (atoms, new Formula.All([new Formula.Atom(0), new Formula.Atom(1)]), new Formula.All([new Formula.Atom(2), new Formula.Atom(3)]));
    }
}

/// <summary>A cylinder of radius R about the local z axis, or a sphere of radius R about the local origin.</summary>
internal sealed class RoundBand(double lower, double upper, LocalFrame frame, double radius, bool sphere) : SurfaceBand(lower, upper, frame)
{
    internal override double Signed(Vec p)
    {
        Vec l = Frame.Local(p);
        return (sphere ? l.Length : Math.Sqrt((l.X * l.X) + (l.Y * l.Y))) - radius;
    }

    private (Bernstein Rho2, Bernstein W2) Squares(Piece piece)
    {
        var (x, y, z, w) = Coordinates(piece);
        Bernstein rho2 = sphere ? Bernstein.Sum(Square(x), Square(y), Square(z)) : Bernstein.Sum(Square(x), Square(y));
        return (rho2, Square(w));
    }

    internal override Bernstein SignedPolynomial(Piece piece)
    {
        var (rho2, w2) = Squares(piece);
        return Bernstein.Combine(1, rho2, -radius * radius, w2);
    }

    protected override (Bernstein[] Atoms, Formula Lower, Formula Upper) Build(Piece piece)
    {
        var (rho2, w2) = Squares(piece);
        var atoms = new List<Bernstein>();
        Formula Level(double tau)
        {
            // R − τ ≤ ρ ≤ R + τ: (R + τ)²w² − ρ² ≥ 0 and, where R > τ, ρ² − (R − τ)²w² ≥ 0
            atoms.Add(Bernstein.Combine(-1, rho2, (radius + tau) * (radius + tau), w2));
            var terms = new List<Formula> { new Formula.Atom(atoms.Count - 1) };
            if (radius > tau)
            {
                atoms.Add(Bernstein.Combine(1, rho2, -(radius - tau) * (radius - tau), w2));
                terms.Add(new Formula.Atom(atoms.Count - 1));
            }

            return new Formula.All([.. terms]);
        }

        Formula lower = Level(Lower), upper = Level(Upper);
        return ([.. atoms], lower, upper);
    }
}

/// <summary>
/// A ring torus, major radius R about the local z axis, minor radius r, with r + the upper level below R. For s &lt; R the
/// distance from the core circle is at most s exactly where G_s = (|p|² + (R² − s²))² − 4R²ρ² ≤ 0, as its other factor
/// (ρ + R)² + z² − s² is positive: one polynomial of degree 4n per level and side.
/// </summary>
internal sealed class TorusBand(double lower, double upper, LocalFrame frame, double major, double minor) : SurfaceBand(lower, upper, frame)
{
    internal override double Signed(Vec p)
    {
        Vec l = Frame.Local(p);
        double rho = Math.Sqrt((l.X * l.X) + (l.Y * l.Y)) - major;
        return Math.Sqrt((rho * rho) + (l.Z * l.Z)) - minor;
    }

    private (Bernstein R2, Bernstein Rho2W2, Bernstein W2) Parts(Piece piece)
    {
        var (x, y, z, w) = Coordinates(piece);
        Bernstein w2 = Square(w);
        Bernstein rho2 = Bernstein.Sum(Square(x), Square(y));
        return (Bernstein.Sum(rho2, Square(z)), Times(rho2, w2), w2);
    }

    private Bernstein G(Bernstein r2, Bernstein rho2w2, Bernstein w2, double s)
    {
        Bernstein l = Bernstein.Combine(1, r2, (major * major) - (s * s), w2);
        return Bernstein.Combine(1, Square(l), -4 * major * major, rho2w2);
    }

    internal override Bernstein SignedPolynomial(Piece piece)
    {
        var (r2, rho2w2, w2) = Parts(piece);
        return G(r2, rho2w2, w2, minor);
    }

    protected override (Bernstein[] Atoms, Formula Lower, Formula Upper) Build(Piece piece)
    {
        var (r2, rho2w2, w2) = Parts(piece);
        var (x, y, z, w) = Coordinates(piece);
        var core = new CoreDistance(x, y, z, w, major);
        var atoms = new List<Bernstein>();
        Formula Add(Bernstein? p)
        {
            if (p is null)
            {
                return new Formula.All([]);
            }

            atoms.Add(p);
            return new Formula.Atom(atoms.Count - 1);
        }

        // The band r − τ ≤ d ≤ r + τ by the torus formula (good where the tube is not thin beside the ring)
        Formula ByG(double tau)
        {
            Bernstein outer = G(r2, rho2w2, w2, minor + tau);
            var terms = new List<Formula> { Add(Bernstein.Combine(-1, outer, 0, outer)) };
            if (minor > tau)
            {
                terms.Add(Add(G(r2, rho2w2, w2, minor - tau)));
            }

            return new Formula.All([.. terms]);
        }

        // And by the distance from the core circle (good where it is)
        Formula Necessary(double tau) => new Formula.All(minor > tau
            ? [Add(core.WithinPossibly(minor + tau)), Add(core.BeyondPossibly(minor - tau))]
            : [Add(core.WithinPossibly(minor + tau))]);
        Formula Sufficient(double tau) => new Formula.All(minor > tau
            ? [Add(core.WithinSurely(minor + tau)), Add(core.BeyondSurely(minor - tau) ?? Bernstein.Constant(-1, 0))]
            : [Add(core.WithinSurely(minor + tau))]);

        Formula lower = new Formula.All([ByG(Lower), Necessary(Lower)]);
        Formula upper = new Formula.Any([ByG(Upper), Sufficient(Upper)]);
        return ([.. atoms], lower, upper);
    }
}

/// <summary>
/// One nappe of a cone, in a frame at its apex whose z points into the nappe: in the meridian half-plane (ρ, ζ) the nappe is
/// the ray from the apex along (a, c) = (|sin α|, cos α). The distance is |cρ − aζ| where the foot on the line lies on the
/// ray (aρ + cζ ≥ 0), else the distance from the apex. With ρ = √ρ² the band is a case split of polynomials of degree 2n:
/// cρ − aζ ≤ τ ⇔ aζ + τ ≥ 0 ∧ c²ρ² ≤ (aζ + τ)²; cρ − aζ ≥ −τ ⇔ aζ − τ ≤ 0 ∨ c²ρ² ≥ (aζ − τ)²; aρ + cζ ≥ 0 ⇔ ζ ≥ 0 ∨
/// a²ρ² ≥ c²ζ²; or within τ of the apex.
/// </summary>
internal sealed class ConeBand(double lower, double upper, LocalFrame apexFrame, double sine, double cosine) : SurfaceBand(lower, upper, apexFrame)
{
    internal override double Signed(Vec p)
    {
        Vec l = Frame.Local(p);
        double rho = Math.Sqrt((l.X * l.X) + (l.Y * l.Y)), zeta = l.Z;
        return (sine * rho) + (cosine * zeta) >= 0 ? (cosine * rho) - (sine * zeta) : Math.Sqrt((rho * rho) + (zeta * zeta));
    }

    internal override Bernstein SignedPolynomial(Piece piece)
    {
        var (x, y, z, _) = Coordinates(piece);
        Bernstein rho2 = Bernstein.Sum(Square(x), Square(y));
        return Bernstein.Combine(cosine * cosine, rho2, -sine * sine, Square(z));
    }

    protected override (Bernstein[] Atoms, Formula Lower, Formula Upper) Build(Piece piece)
    {
        var (x, y, zeta, w) = Coordinates(piece);
        Bernstein rho2 = Bernstein.Sum(Square(x), Square(y)), zeta2 = Square(zeta), w2 = Square(w);
        double a = sine, c = cosine;
        var atoms = new List<Bernstein>
        {
            zeta,                                               // 0: ζ ≥ 0
            Bernstein.Combine(a * a, rho2, -c * c, zeta2),     // 1: a²ρ² − c²ζ² ≥ 0
        };
        Formula onRay = new Formula.Any([new Formula.Atom(0), new Formula.Atom(1)]);
        Formula Level(double tau)
        {
            int at = atoms.Count;
            Bernstein plus = Bernstein.Combine(a, zeta, tau, w), minus = Bernstein.Combine(a, zeta, -tau, w);
            atoms.Add(plus);                                                       // aζ + τ ≥ 0
            atoms.Add(Lin(1, Square(plus), -c * c, rho2));                         // (aζ + τ)² − c²ρ² ≥ 0
            atoms.Add(Bernstein.Combine(-1, minus, 0, minus));                     // τ − aζ ≥ 0
            atoms.Add(Lin(c * c, rho2, -1, Square(minus)));                        // c²ρ² − (aζ − τ)² ≥ 0
            atoms.Add(Lin(tau * tau, w2, -1, Bernstein.Sum(rho2, zeta2)));         // within τ of the apex
            return new Formula.Any(
            [
                new Formula.All([onRay, new Formula.Atom(at), new Formula.Atom(at + 1), new Formula.Any([new Formula.Atom(at + 2), new Formula.Atom(at + 3)])]),
                new Formula.Atom(at + 4),
            ]);
        }

        Formula lower = Level(Lower), upper = Level(Upper);
        return ([.. atoms], lower, upper);
    }
}

/// <summary>The ball about a point (a vertex, or a segment's or arc's end).</summary>
internal sealed class BallBand(double lower, double upper, Vec centre) : PolynomialBand(lower, upper)
{
    internal override double Distance(Vec p) => (p - centre).Length;

    protected override (Bernstein[] Atoms, Formula Lower, Formula Upper) Build(Piece piece)
    {
        var (x, y, z, w) = piece.Local(centre, new Vec(1, 0, 0), new Vec(0, 1, 0), new Vec(0, 0, 1));
        Bernstein r2 = Bernstein.Sum(Square(x), Square(y), Square(z)), w2 = Square(w);
        Bernstein[] atoms = [Bernstein.Combine(-1, r2, Lower * Lower, w2), Bernstein.Combine(-1, r2, Upper * Upper, w2)];
        return (atoms, new Formula.Atom(0), new Formula.Atom(1));
    }
}

/// <summary>A line segment's tube: within the distance of the line and between the ends' planes, or of either end.</summary>
internal sealed class SegmentBand(double lower, double upper, Vec start, Vec end) : PolynomialBand(lower, upper)
{
    private readonly double _length = (end - start).Length;
    private readonly LocalFrame _frame = Frame(start, end);

    private static LocalFrame Frame(Vec start, Vec end)
    {
        Vec z = (end - start) * (1 / (end - start).Length);
        Vec x = Math.Abs(z.X) < 0.6 ? new Vec(1, 0, 0) : new Vec(0, 1, 0);
        x = x - (z * x.Dot(z));
        x *= 1 / x.Length;
        return new LocalFrame(start, x, z.Cross(x), z);
    }

    internal override double Distance(Vec p)
    {
        Vec l = _frame.Local(p);
        double along = Math.Clamp(l.Z, 0, _length);
        return new Vec(l.X, l.Y, l.Z - along).Length;
    }

    protected override (Bernstein[] Atoms, Formula Lower, Formula Upper) Build(Piece piece)
    {
        var (x, y, z, w) = piece.Local(_frame.Origin, _frame.X, _frame.Y, _frame.Z);
        Bernstein rho2 = Bernstein.Sum(Square(x), Square(y)), w2 = Square(w);
        Bernstein beyond = Bernstein.Combine(1, z, -_length, w);
        var atoms = new List<Bernstein>
        {
            z,                                          // 0: past the start's plane
            Bernstein.Combine(-1, z, _length, w),       // 1: before the end's plane
        };
        Formula Level(double tau)
        {
            int at = atoms.Count;
            atoms.Add(Bernstein.Combine(-1, rho2, tau * tau, w2));
            atoms.Add(Lin(tau * tau, w2, -1, Bernstein.Sum(rho2, Square(z))));
            atoms.Add(Lin(tau * tau, w2, -1, Bernstein.Sum(rho2, Square(beyond))));
            return new Formula.Any(
            [
                new Formula.All([new Formula.Atom(0), new Formula.Atom(1), new Formula.Atom(at)]),
                new Formula.Atom(at + 1), new Formula.Atom(at + 2),
            ]);
        }

        Formula lower = Level(Lower), upper = Level(Upper);
        return ([.. atoms], lower, upper);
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

    internal ArcBand(double lower, double upper, LocalFrame frame, double radius, double first, double last) : base(lower, upper)
    {
        _frame = frame;
        _radius = radius;
        _first = first;
        _last = last;
        _full = last - first >= (2 * Math.PI) - 1e-12;
        _start = frame.Origin + (frame.X * (radius * Math.Cos(first))) + (frame.Y * (radius * Math.Sin(first)));
        _end = frame.Origin + (frame.X * (radius * Math.Cos(last))) + (frame.Y * (radius * Math.Sin(last)));
    }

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

    protected override (Bernstein[] Atoms, Formula Lower, Formula Upper) Build(Piece piece)
    {
        var (x, y, z, w) = piece.Local(_frame.Origin, _frame.X, _frame.Y, _frame.Z);
        var atoms = new List<Bernstein>();
        var sectors = new List<Formula>();
        if (!_full)
        {
            int count = (int)Math.Ceiling((_last - _first) / Math.PI - 1e-12);
            for (int k = 0; k < count; k++)
            {
                double a0 = _first + ((_last - _first) * k / count), a1 = _first + ((_last - _first) * (k + 1) / count);
                // cross(u0, p) ≥ 0 and cross(p, u1) ≥ 0, u the unit directions of the sector's sides
                atoms.Add(Bernstein.Combine(Math.Cos(a0), y, -Math.Sin(a0), x));
                atoms.Add(Bernstein.Combine(Math.Sin(a1), x, -Math.Cos(a1), y));
                sectors.Add(new Formula.All([new Formula.Atom(atoms.Count - 2), new Formula.Atom(atoms.Count - 1)]));
            }
        }

        var core = new CoreDistance(x, y, z, w, _radius);
        Formula Level(double tau, bool sure)
        {
            atoms.Add(sure ? core.WithinSurely(tau) : core.WithinPossibly(tau) ?? Bernstein.Constant(1, 0));
            Formula circle = new Formula.Atom(atoms.Count - 1);
            if (_full)
            {
                return circle;
            }

            var ends = new List<Formula>();
            foreach (Vec e in new[] { _start, _end })
            {
                var (ex, ey, ez, ew) = piece.Local(e, new Vec(1, 0, 0), new Vec(0, 1, 0), new Vec(0, 0, 1));
                atoms.Add(Bernstein.Combine(-1, Bernstein.Sum(Square(ex), Square(ey), Square(ez)), tau * tau, Square(ew)));
                ends.Add(new Formula.Atom(atoms.Count - 1));
            }

            return new Formula.Any([new Formula.All([circle, new Formula.Any([.. sectors])]), .. ends]);
        }

        Formula lower = Level(Lower, sure: false), upper = Level(Upper, sure: true);
        return ([.. atoms], lower, upper);
    }
}

/// <summary>
/// The distance from a circle of radius R about the local z axis (in the plane z = 0), as polynomials that stay well
/// conditioned however thin the band: with q = ρ² − R², the distance² is q²/(ρ + R)² + z², and ρ + R lies in [A, B] over
/// the piece, from the bounds of q (decision 89603). So q²/B² + z² ≤ d² ≤ q²/A² + z², each side a polynomial of small
/// quantities near the circle, and the bounds close as the piece shrinks. The torus formula G_s instead subtracts two
/// terms of size R⁴, which can't tell a band a millionth across.
/// </summary>
internal readonly struct CoreDistance
{
    private readonly Bernstein _q2, _zw, _w4;
    private readonly double _a2, _b2;

    internal CoreDistance(Bernstein x, Bernstein y, Bernstein z, Bernstein w, double radius)
    {
        Bernstein w2 = Bernstein.Multiply(w, w);
        Bernstein q = Bernstein.Sum(Bernstein.Multiply(x, x), Bernstein.Multiply(y, y), Bernstein.Combine(-radius * radius, w2, 0, w2));
        var (qMin, qMax) = Bernstein.RatioBounds(q, w2, BandDriver.MaxDepth);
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
