using System.Collections.Immutable;

namespace Kerf.Modeling;

// A Curvature end's proof (decisions 90201 to 90203): the loft's bending against its faces' bounded at every point of
// the end, not only where it was searched. Each span of each column at the end is cut into pieces, and on each piece the
// difference forms' twist and across entries are Taylor models in the piece's parameter (TaylorModel): the loft's end
// row exactly (its homogeneous derivatives are polynomials there), the face's at the true foot point of each loft
// point, in closed form for planes, spheres, cylinders, cones and tori, and for B-spline and Bézier patches composed
// exactly over a fitted path in the face's parameters, widened by how far the true foot can be from it. Where a piece's
// bound is within the tolerance it is proved; where it isn't, the piece is sampled where its difference is largest, and
// a sample past the tolerance is the loft's to refuse (loft-inexact); else it is halved. A piece budget spent leaves the
// end unproved, refused with loft-not-proved naming the place. Faces whose surface isn't read keep the search alone.
internal static partial class ControlledLoft
{
    // How many pieces an end's proof may bound before it is refused as not proved: provisional (decision 90203), until
    // the owner rules on the budget for faces whose parametrization is flat along the section (review 8 of L5)
    private const int MostProofPieces = 4096;

    // How often a piece may be halved: past this its width is at the rounding of its parameter
    private const int MostProofDepth = 48;

    /// <summary>
    /// What a Curvature end's proof found, over every loop of the end. Everything is proved in a frame moved to
    /// <see cref="Origin"/> (the end's section's centre): curvature doesn't change, and far from the origin the poles'
    /// coordinates, made small by fused multiply-adds (each rounding then of the small result alone), no longer carry their
    /// size's rounding into the bound (decision 90201).
    /// </summary>
    private sealed class EndProof
    {
        public required Vector3D Origin { get; init; }
        /// <summary>The far end of the band of faces at the end along the loft (the next row in a banded loft, else the other end).</summary>
        public required double Band { get; init; }
        public int Pieces;
        // A face whose surface isn't read: its pieces are searched only (decision 90203)
        public bool Unread;
        // The largest bound proved
        public double Bound;
        // The largest sampled, and where: a sample past the tolerance ends the proof
        public double Sampled;
        public Point3D SampledAt;
        public bool Exceeded;
        // Where a piece couldn't be proved within the budget or the depth, and its bound there
        public Point3D? Unresolved;
        public double UnresolvedBound;
        public string UnresolvedWhy = "";
        public readonly Dictionary<Shape, ProofFace> Faces = new(ShapeComparer.Same);
        public readonly Dictionary<Shape, (double S, double T)> Feet = new(ShapeComparer.Same);

        public bool Proved => !Unread && Unresolved is null && !Exceeded;

        public ProofFace Of(Face face, FaceCache cache)
        {
            if (!Faces.TryGetValue(face, out var model))
                Faces[face] = model = ProofFace.Of(face, cache, Origin);
            return model;
        }
    }

    private enum ProofKind { Unread, Plane, Sphere, Cylinder, Cone, Torus, Patch }

    /// <summary>
    /// A face as the proof reads it: an elementary surface's placement and sizes (the foot point and the form are
    /// closed forms of the loft's point), or its B-spline or Bézier patches; Unread for any other.
    /// </summary>
    private sealed class ProofFace
    {
        public ProofKind Kind;
        public Vector3D Origin;
        // A plane's normal; a cylinder's, cone's or torus's axis (unit)
        public Vector3D Axis;
        // A sphere's, cylinder's or torus's (major) radius; a torus's minor; a cone's half-angle's sine and cosine
        public double Radius, Minor, Sin, Cos;
        public PatchFace? Patch;

        public static ProofFace Of(Face face, FaceCache cache, Vector3D origin)
        {
            var surface = cache.Surface(face);
            Vector3D V(Point3D p) => new(p.X - origin.X, p.Y - origin.Y, p.Z - origin.Z);
            static Vector3D D(Direction3D d) => new(d.X, d.Y, d.Z);
            if (surface.TryGetPlane(out var plane))
                return new() { Kind = ProofKind.Plane, Origin = V(plane.Origin), Axis = D(plane.Axis.Direction) };
            if (surface.TryGetSphere(out var sphere))
                return new() { Kind = ProofKind.Sphere, Origin = V(sphere.Origin), Radius = sphere.Radius };
            if (surface.TryGetCylinder(out var cylinder))
                return new() { Kind = ProofKind.Cylinder, Origin = V(cylinder.Axis.Origin), Axis = D(cylinder.Axis.Direction), Radius = cylinder.Radius };
            if (surface.TryGetCone(out var cone))
            {
                var angle = Math.Abs(cone.SemiAngle.Radians);
                return new() { Kind = ProofKind.Cone, Origin = V(cone.Apex), Axis = D(cone.Axis.Direction), Sin = Math.Sin(angle), Cos = Math.Cos(angle) };
            }
            if (surface.TryGetTorus(out var torus))
                return new() { Kind = ProofKind.Torus, Origin = V(torus.Axis.Origin), Axis = D(torus.Axis.Direction), Radius = torus.MajorRadius, Minor = torus.MinorRadius };
            if (face.TryGetSurface(out var basis) && PatchFace.Of(basis, origin) is { } patch)
                return new() { Kind = ProofKind.Patch, Patch = patch };
            return new() { Kind = ProofKind.Unread };
        }
    }

    /// <summary>
    /// A column's end row for the proof: its homogeneous derivatives across the loft (orders 0 to 2) as curves in u, the
    /// u basis's poles each a sum over the v basis's (exact but for rounding), and the largest of each's poles' sizes,
    /// coordinates and weights apart (for the rounding of what is made from them: a weight's is its own, so far from the
    /// origin the coordinates' size doesn't reach it).
    /// </summary>
    private sealed class ProofRow
    {
        public required LoftBasis Basis { get; init; }
        public required H4[][] Rows { get; init; }
        public required double[] Most { get; init; }
        public required double[] MostWeight { get; init; }

        /// <summary>
        /// The row at v of the column's face as it is made (decision 90201): the kernel's surface of its poles
        /// (<see cref="SurfaceOf"/>) and, where the face is a piece of it (a banded loft of more than two sections, or a column
        /// cut along the loft), that piece cut from it as the faces are (<see cref="Assemble"/>), so the poles proved are the
        /// stored ones, not the poles before their division by the weights and the knots' insertion rounded them.
        /// </summary>
        public static ProofRow Of(Column column, double v, double band, Vector3D origin)
        {
            var whole = SurfaceOf(column.Grid, column.Basis, column.VBasis);
            var (lo, hi) = v == 0 ? (0.0, band) : (band, 1.0);
            foreach (var cut in column.Cuts)
                if (cut > lo && cut < hi)
                    (lo, hi) = v == 0 ? (lo, Math.Min(hi, cut)) : (Math.Max(lo, cut), hi);
            if (!(lo < hi))
                throw new InvalidOperationException("A curvature end's face lies in no band of the loft.");
            var surface = lo == 0 && hi == 1 ? whole : whole.Segmented(0, 1, lo, hi, 1e-15, 1e-15);
            var points = surface.ControlPoints;
            Grid<double>? weights = surface.IsURational || surface.IsVRational ? surface.Weights : null;
            var ub = new LoftBasis(surface.UDegree, [.. surface.UKnotSequence]);
            var vb = new LoftBasis(surface.VDegree, [.. surface.VKnotSequence]);
            var vs = vb.Span(v);
            var dv = vb.Derivatives(vs, v, 2);
            var rows = new H4[3][];
            var most = new double[3];
            var mostWeight = new double[3];
            for (int l = 0; l <= 2; l++)
            {
                rows[l] = new H4[ub.PoleCount];
                for (int a = 0; a < ub.PoleCount; a++)
                {
                    H4 h = default;
                    double size = 0, weight = 0;
                    for (int b = 0; b <= vb.Degree; b++)
                    {
                        var at = points[a, vs - vb.Degree + b];
                        var pole = H4.Of(new Point3D(at.X - origin.X, at.Y - origin.Y, at.Z - origin.Z), weights is { } w ? w[a, vs - vb.Degree + b] : 1.0);
                        var c = l <= vb.Degree ? dv[l, b] : 0;
                        h += c * pole;
                        size += Math.Abs(c) * Math.Max(Math.Max(Math.Abs(pole.X), Math.Abs(pole.Y)), Math.Abs(pole.Z));
                        weight += Math.Abs(c) * Math.Abs(pole.W);
                    }
                    rows[l][a] = h;
                    most[l] = Math.Max(most[l], size);
                    mostWeight[l] = Math.Max(mostWeight[l], weight);
                }
            }
            return new() { Basis = ub, Rows = rows, Most = most, MostWeight = mostWeight };
        }
    }

    // The homogeneous derivatives the proof takes, (k across, l along the loft)
    private static readonly (int K, int L)[] ProofOrders = [(0, 0), (1, 0), (0, 1), (2, 0), (1, 1), (0, 2)];

    /// <summary>The loft at its end on a piece, as Taylor models in λ (u = centre + half·λ).</summary>
    private readonly struct LoftOnPiece
    {
        public required TaylorVector S { get; init; }
        public required TaylorVector Su { get; init; }
        public required TaylorVector N { get; init; }
        public required TaylorVector T { get; init; }
        public required TaylorVector X { get; init; }
        // II_L(t, x) and II_L(x, x) against the loft's unit normal
        public required TaylorModel Twist { get; init; }
        public required TaylorModel Across { get; init; }
    }

    /// <summary>
    /// The loft's end row on [a, b] as Taylor models: its homogeneous derivatives are polynomials of the span's degree in u
    /// there, their Taylor coefficients at the centre the de Boor derivatives (rounding bounded a priori), then the
    /// rational surface's (The NURBS Book, eq. 4.20), its unit tangent t along the edge, x = n × t, and its form's twist
    /// II(t, x) = (S_uv·N − F·S_uu·N/E)/|N|² and across II(x, x) = (F²·S_uu·N/E − 2F·S_uv·N + E·S_vv·N)/|N|³ (t is S_u's
    /// direction, so its parameters are (1/|S_u|, 0)). Null where a power can't be bounded on the piece.
    /// </summary>
    private static LoftOnPiece? LoftModel(ProofRow row, double a, double b)
    {
        var basis = row.Basis;
        var p = basis.Degree;
        var (centre, half) = ((a + b) / 2, (b - a) / 2);
        var span = basis.Span(centre);
        var du = basis.Derivatives(span, centre, p);
        Span<TaylorModel> h = stackalloc TaylorModel[24];
        Span<double> cx = stackalloc double[p + 1], cy = stackalloc double[p + 1], cz = stackalloc double[p + 1], cw = stackalloc double[p + 1];
        // two more roundings than the sums take: each pole's move into the proof's frame and its weighting (ProofRow.Of)
        var slackGamma = TaylorModel.Gamma(16 * p + 34);
        for (int q = 0; q < ProofOrders.Length; q++)
        {
            var (k, l) = ProofOrders[q];
            var rows = row.Rows[l];
            double slack = 0, power = 1, factorial = 1;
            var n = p - k + 1;
            for (int j = 0; j < n; j++)
            {
                if (j > 0)
                {
                    power *= half;
                    factorial *= j;
                }
                H4 sum = default;
                double size = 0;
                for (int i = 0; i <= p; i++)
                {
                    var c = du[j + k, i];
                    sum += c * rows[span - p + i];
                    size += Math.Abs(c);
                }
                var scaled = power / factorial;
                (cx[j], cy[j], cz[j], cw[j]) = (sum.X * scaled, sum.Y * scaled, sum.Z * scaled, sum.W * scaled);
                slack += size * scaled;
            }
            slack *= slackGamma;
            h[4 * q] = TaylorModel.Polynomial(cx[..n], slack * row.Most[l]);
            h[4 * q + 1] = TaylorModel.Polynomial(cy[..n], slack * row.Most[l]);
            h[4 * q + 2] = TaylorModel.Polynomial(cz[..n], slack * row.Most[l]);
            h[4 * q + 3] = TaylorModel.Polynomial(cw[..n], slack * row.MostWeight[l]);
        }
        TaylorVector A(int q, Span<TaylorModel> m) => new(m[4 * q], m[4 * q + 1], m[4 * q + 2]);
        if (!TaylorModel.TryPow(h[3], -1, out var iw))
            return null;
        var s0 = iw * A(0, h);
        var su = iw * (A(1, h) - h[7] * s0);
        var sv = iw * (A(2, h) - h[11] * s0);
        var suu = iw * (A(3, h) - 2 * (h[7] * su) - h[15] * s0);
        var suv = iw * (A(4, h) - h[7] * sv - h[11] * su - h[19] * s0);
        var svv = iw * (A(5, h) - 2 * (h[11] * sv) - h[23] * s0);
        var normal = su.Cross(sv);
        var (e, f, d) = (su.Dot(su), su.Dot(sv), normal.Dot(normal));
        if (!TaylorModel.TryPow(e, -0.5, out var ie) || !TaylorModel.TryPow(d, -0.5, out var inn))
            return null;
        var (ie2, id) = (ie * ie, inn * inn);
        var (sa, sb, sc) = (suu.Dot(normal), suv.Dot(normal), svv.Dot(normal));
        var twist = (sb - f * sa * ie2) * id;
        var across = (f * f * sa * ie2 - 2 * (f * sb) + e * sc) * id * inn;
        return new LoftOnPiece
        {
            S = s0,
            Su = su,
            N = normal,
            T = ie * su,
            X = (inn * ie) * normal.Cross(su),
            Twist = twist,
            Across = across,
        };
    }

    /// <summary>A face's form on a piece in the loft's frame: II(t, t), II(t, x), II(x, x), and n_F·N_L for the unit n_F (its sign, and the angle between them).</summary>
    private readonly record struct FaceOnPiece(TaylorModel Along, TaylorModel Twist, TaylorModel Across, TaylorModel Facing);

    /// <summary>
    /// An elementary face's form on a piece, from the loft's point in closed form (decision 90202): the foot's outward
    /// normal and principal directions are those at the loft's point's own meridian, so the face's form at the true foot
    /// is an algebraic function of the loft's polynomial, with no projection; and how far the loft's point is from it
    /// (signed: that the face holds the piece, or holds none of it). Against the outward normal: a sphere's II(a, b) = −(a_T·b_T)/R, a cylinder's
    /// −(a·c)(b·c)/R, a cone's −(a·c)(b·c)·cos α/ρ_foot, a torus's −[(a·m)(b·m)/r + (a·c)(b·c)·cos θ/(R + r cos θ)], c the
    /// circumferential and m the meridian unit. Null where a power can't be bounded (the piece is too wide, or near an
    /// axis), for the caller to halve.
    /// </summary>
    private static (FaceOnPiece Form, TaylorModel Gap)? ElementaryModel(ProofFace face, in LoftOnPiece loft)
    {
        var (t, x) = (loft.T, loft.X);
        // the face's origin moved into the proof's frame by one rounded difference each (ProofFace.Of)
        var origin = new TaylorVector(TaylorModel.Constant(face.Origin.X).Widened(TaylorModel.Unit * Math.Abs(face.Origin.X)),
            TaylorModel.Constant(face.Origin.Y).Widened(TaylorModel.Unit * Math.Abs(face.Origin.Y)),
            TaylorModel.Constant(face.Origin.Z).Widened(TaylorModel.Unit * Math.Abs(face.Origin.Z)));
        var q = loft.S - origin;
        var zero = TaylorModel.Constant(0);
        switch (face.Kind)
        {
            case ProofKind.Plane:
                {
                    var facing = loft.N.Dot(face.Axis);
                    return (new(zero, zero, zero, facing), q.Dot(face.Axis));
                }
            case ProofKind.Sphere:
                {
                    var rr = q.Dot(q);
                    if (!TaylorModel.TryPow(rr, -0.5, out var ir))
                        return null;
                    var (tn, xn) = (t.Dot(q) * ir, x.Dot(q) * ir);
                    var k = -1 / face.Radius;
                    // t·t = x·x = 1 and t·x = 0, exactly
                    var form = new FaceOnPiece(k * (1 - tn * tn), -k * (tn * xn), k * (1 - xn * xn), loft.N.Dot(q) * ir);
                    return (form, rr * ir - face.Radius);
                }
            case ProofKind.Cylinder:
            case ProofKind.Cone:
            case ProofKind.Torus:
                {
                    var axis = face.Axis;
                    var height = q.Dot(axis);
                    var radial = q - height * TaylorVector.Constant(axis.X, axis.Y, axis.Z);
                    var rr = radial.Dot(radial);
                    if (!TaylorModel.TryPow(rr, -0.5, out var ir))
                        return null;
                    var rho = rr * ir;
                    var er = ir * radial;
                    // The circumferential unit c = A × e_r
                    var c = new TaylorVector(er.Z * axis.Y - er.Y * axis.Z, er.X * axis.Z - er.Z * axis.X, er.Y * axis.X - er.X * axis.Y);
                    var (tc, xc) = (t.Dot(c), x.Dot(c));
                    if (face.Kind == ProofKind.Cylinder)
                    {
                        var k = -1 / face.Radius;
                        return (new(k * (tc * tc), k * (tc * xc), k * (xc * xc), loft.N.Dot(er)), rho - face.Radius);
                    }
                    if (face.Kind == ProofKind.Cone)
                    {
                        // The nappe the point is on: its height's sign, one over the piece
                        var (hlo, hhi) = height.Range();
                        if (!(hlo > 0 || hhi < 0))
                            return null;
                        var side = hlo > 0 ? 1.0 : -1.0;
                        // Along the generator g = sin α e_r + side cos α A: the foot's distance from the apex, and its radius
                        var along = face.Sin * rho + side * face.Cos * height;
                        if (!TaylorModel.TryPow(along, -1, out var ia))
                            return null;
                        var k = (-face.Cos / face.Sin) * ia;
                        // The outward normal cos α e_r − side sin α A
                        var normal = face.Cos * er - TaylorVector.Constant(side * face.Sin * axis.X, side * face.Sin * axis.Y, side * face.Sin * axis.Z);
                        var gap = face.Cos * rho - side * face.Sin * height;
                        return (new(k * (tc * tc), k * (tc * xc), k * (xc * xc), loft.N.Dot(normal)), gap);
                    }
                    {
                        // A torus: the point less the nearest point of its core circle, (ρ − R) e_r + h A
                        var off = rho - face.Radius;
                        var dd = off * off + height * height;
                        if (!TaylorModel.TryPow(dd, -0.5, out var id))
                            return null;
                        var normal = id * (off * er + height * TaylorVector.Constant(axis.X, axis.Y, axis.Z));
                        var cos = off * id;
                        if (!TaylorModel.TryPow(face.Minor * cos + face.Radius, -1, out var ip))
                            return null;
                        var m = normal.Cross(c);
                        var (tm, xm) = (t.Dot(m), x.Dot(m));
                        var km = -1 / face.Minor;
                        var kc = -1 * (cos * ip);
                        var form = new FaceOnPiece(km * (tm * tm) + kc * (tc * tc), km * (tm * xm) + kc * (tc * xc), km * (xm * xm) + kc * (xc * xc), loft.N.Dot(normal));
                        return (form, dd * id - face.Minor);
                    }
                }
        }
        return null;
    }

    /// <summary>
    /// The proof's bound on a piece from the loft's and the face's forms (Compared's Worst, decision 89706, bounded): the
    /// face's form turned to the loft's normal (the sign of n_F·N_L, one over the piece, else none), the twist and across
    /// differences' largest sizes TA and XA, over the least the scale can be, max(1/size, |a| + √(b² + c²)) for the face's
    /// form's mean a, half-difference b and twist c (its largest principal curvature, at least); (XA/2 + √(XA²/4 + TA²))
    /// over that. Infinite where the sign isn't one. And the measure itself at the piece's middle, from the models'
    /// polynomial parts there in plain floating point (the rounding as the search's): a piece of no width is a point
    /// measured, at its true foot.
    /// </summary>
    private static (double Worst, TaylorModel Twist, TaylorModel Across, double Value) Bounded(in LoftOnPiece loft, in FaceOnPiece face, double size)
    {
        var value = double.PositiveInfinity;
        if (face.Facing.C[0] != 0)
        {
            var s0 = face.Facing.C[0] > 0 ? 1.0 : -1.0;
            var (tw0, ac0) = (loft.Twist.C[0] - s0 * face.Twist.C[0], loft.Across.C[0] - s0 * face.Across.C[0]);
            var (m0, h0, c0) = ((face.Along.C[0] + face.Across.C[0]) / 2, (face.Along.C[0] - face.Across.C[0]) / 2, face.Twist.C[0]);
            var scale0 = Math.Max(1 / size, Math.Abs(m0) + Math.Sqrt(h0 * h0 + c0 * c0));
            value = (Math.Abs(ac0) / 2 + Math.Sqrt(ac0 * ac0 / 4 + tw0 * tw0)) / scale0;
        }
        var (flo, fhi) = face.Facing.Range();
        if (!(flo > 0 || fhi < 0))
            return (double.PositiveInfinity, loft.Twist, loft.Across, value);
        var sign = flo > 0 ? 1.0 : -1.0;
        var twist = loft.Twist - sign * face.Twist;
        var across = loft.Across - sign * face.Across;
        var mean = 0.5 * (face.Along + face.Across);
        var half = 0.5 * (face.Along - face.Across);
        var spread = half * half + face.Twist * face.Twist;
        var principal = mean.LeastAbs() + Math.Sqrt(Math.Max(0, spread.Range().Lo));
        var scale = Math.Max(1 / size, principal * (1 - 1e-14));
        var (ta, xa) = (twist.MostAbs(), across.MostAbs());
        var worst = (xa / 2 + Math.Sqrt(xa * xa / 4 + ta * ta)) / scale * (1 + 1e-14);
        return (double.IsFinite(worst) ? worst : double.PositiveInfinity, twist, across, value);
    }

    /// <summary>
    /// Whether the proof decides a Curvature end on these faces: every one of them read (elementary, or a B-spline or
    /// Bézier patch), so no piece is left to the search. Where it does, the search only guides refinement and needn't
    /// catch every narrow feature itself (its extra points can be spared, the proof refusing what they would have found).
    /// </summary>
    private static bool ProofDecides(ImmutableArray<Face> faces, FaceCache cache)
    {
        foreach (var face in faces)
            if (ProofFace.Of(face, cache, default).Kind == ProofKind.Unread)
                return false;
        return true;
    }

    /// <summary>
    /// The outcome of bounding one piece against one face: its bound, its difference models (to sample where they're
    /// largest), why it couldn't be bounded, and the measure at its middle; whether the face is shown to hold none of the
    /// piece (<see cref="Off"/>) or all of it (<see cref="Holds"/>), and the cosine of the angle between the face's
    /// normal and the loft's over the piece, from below and above (NaN where not known).
    /// </summary>
    private readonly record struct PieceOutcome(double Worst, TaylorModel Twist, TaylorModel Across, string Why, double Value = double.PositiveInfinity,
        bool Off = false, bool Holds = false, double CosLo = double.NaN, double CosHi = double.NaN);

    /// <summary>
    /// A piece [a, b] of a column's end row bounded against <paramref name="face"/> (a = b: the measure at that point,
    /// at the true foot). The face must hold the whole piece within <paramref name="holds"/>, or it is no bound; where
    /// it is shown to be further than that from every point of the piece, it is off the piece.
    /// </summary>
    private static PieceOutcome PieceBounded(ProofRow row, Column column, double v, double a, double b, in LoftOnPiece loft, ProofFace face, Face faceShape, EndProof proof, FaceCache cache, double size, double holds)
    {
        var none = new PieceOutcome(double.PositiveInfinity, default, default, "");
        if (face.Kind == ProofKind.Patch)
            return PatchBounded(row, column, v, a, b, loft, face.Patch!, faceShape, proof, cache, size, holds);
        if (ElementaryModel(face, loft) is not { } model)
            return none with { Why = "the face's normal varies too much across it" };
        if (model.Gap.LeastAbs() > holds)
            return none with { Off = true, Why = "no face holds it" };
        // Turned from the loft further than a face holding the whole piece, it gives way to it, held or not (Standing)
        var (cosLo, cosHi) = Cosines(loft, model.Form.Facing);
        if (!(model.Gap.MostAbs() <= holds))
            return none with { Why = "the face doesn't hold all of it", CosLo = cosLo, CosHi = cosHi };
        var (worst, twist, across, value) = Bounded(loft, model.Form, size);
        return new(worst, twist, across, double.IsFinite(worst) ? "" : "the loft's normal turns from the face's across it", value, false, true, cosLo, cosHi);
    }

    /// <summary>|cos| of the angle between a face's unit normal and the loft's N over a piece, from n_F·N: from below and above.</summary>
    private static (double Lo, double Hi) Cosines(in LoftOnPiece loft, in TaylorModel facing)
    {
        var (nlo, nhi) = loft.N.Dot(loft.N).Range();
        var (flo, fhi) = (facing.LeastAbs(), facing.MostAbs());
        if (!(nlo > 0))
            return (0, 1);
        return (Math.Max(0, flo / Math.Sqrt(nhi) * (1 - 1e-14)), Math.Min(1, fhi / Math.Sqrt(nlo) * (1 + 1e-14)));
    }

    /// <summary>
    /// The faces of the end that may hold some point of a box (in the proof's frame): those whose box, as the kernel bounds
    /// the face with its tolerance, comes within <paramref name="holds"/> of it. Every face holding a point of the box is
    /// among them, so a proof over them all is a proof against the face the point lies on, whichever it is (review 9 of
    /// L5: a plane face holds every point of its plane, its neighbors' too).
    /// </summary>
    private static List<Face> Candidates(ImmutableArray<Face> faces, (Vector3D Lo, Vector3D Hi) box, EndProof proof, FaceCache cache, double holds)
    {
        var found = new List<Face>(2);
        var o = proof.Origin;
        foreach (var face in faces)
        {
            if (!cache.Boxes.TryGetValue(face, out var fb))
                cache.Boxes[face] = fb = Kerf.Measurement.MeasureOperations.Bounds((Shape)face, optimal: false).ValueOrFailure();
            // The face's box moved into the proof's frame, widened by the moves' rounding and the hold
            var (lo, hi) = (fb.Minimum, fb.Maximum);
            double Slack(double x, double c) => holds + 4 * TaylorModel.Unit * (Math.Abs(x) + Math.Abs(c));
            if (lo.X - o.X - Slack(lo.X, o.X) > box.Hi.X || hi.X - o.X + Slack(hi.X, o.X) < box.Lo.X
                || lo.Y - o.Y - Slack(lo.Y, o.Y) > box.Hi.Y || hi.Y - o.Y + Slack(hi.Y, o.Y) < box.Lo.Y
                || lo.Z - o.Z - Slack(lo.Z, o.Z) > box.Hi.Z || hi.Z - o.Z + Slack(hi.Z, o.Z) < box.Lo.Z)
                continue;
            found.Add(face);
        }
        return found;
    }

    /// <summary>The box a piece of the loft's end row lies in, in the proof's frame.</summary>
    private static (Vector3D Lo, Vector3D Hi) BoxOf(in LoftOnPiece loft)
    {
        var (x, y, z) = (loft.S.X.Range(), loft.S.Y.Range(), loft.S.Z.Range());
        return (new(x.Lo, y.Lo, z.Lo), new(x.Hi, y.Hi, z.Hi));
    }

    /// <summary>
    /// Which of a piece's outcomes against its candidate faces stand: not off it, and not further in angle from the loft
    /// than a face that holds the whole piece (the measure takes the face nearest in angle among those holding the point,
    /// decision 89706). Faces tied in angle all stand, and the piece is bounded against each.
    /// </summary>
    private static List<PieceOutcome> Standing(List<PieceOutcome> outcomes)
    {
        var nearest = double.NegativeInfinity;
        foreach (var o in outcomes)
            if (!o.Off && o.Holds && o.CosLo > nearest)
                nearest = o.CosLo;
        var standing = new List<PieceOutcome>(outcomes.Count);
        foreach (var o in outcomes)
            if (!o.Off && !(o.CosHi < nearest))
                standing.Add(o);
        return standing;
    }

    /// <summary>
    /// A Curvature end's columns proved against their faces (decisions 90201 and 90204): each span of each column cut
    /// into pieces, each bounded against every face of the end that may hold a point of it (its box within the face's),
    /// less those shown off it or turned further from the loft than one holding it all, halved until proved against them
    /// all, or a sample shows a point past the tolerance against every face standing there, or the budget or depth is
    /// spent. A piece that a face whose surface isn't read may hold is left to the search.
    /// </summary>
    private static void ColumnsProved(Section section, ImmutableArray<Face> faces, Column[] columns, double v, FaceCache cache, EndProof proof)
    {
        var holds = 1e-6 * Math.Max(1, section.Size);
        foreach (var column in columns)
        {
            if (proof.Exceeded || proof.Unresolved is not null)
                return;
            if (column.Collapsed.Length > 0 && column.Collapsed[v == 0 ? 0 : ^1])
                continue;
            var middle = Evaluate2(column.Grid, column.Basis, column.VBasis, 0.5, v);
            var hint = Across(section, faces, middle.S, middle.Su, null, cache).Face;
            var row = ProofRow.Of(column, v, proof.Band, proof.Origin);
            // the spans of the face as made (its knots across are the column's)
            var (knots, _) = LoftBasis.DistinctKnots(row.Basis.Knots);
            for (int s = 0; s + 1 < knots.Length; s++)
            {
                var pieces = new Stack<(double A, double B, int Depth)>();
                var starts = ProofBreaks(section, faces, column, v, knots[s], knots[s + 1], hint, cache, proof, holds);
                for (int i = starts.Count - 2; i >= 0; i--)
                    pieces.Push((starts[i], starts[i + 1], 0));
                while (pieces.Count > 0)
                {
                    var (a, b, depth) = pieces.Pop();
                    var p = Evaluate(column.Grid, column.Basis, column.VBasis, (a + b) / 2, v).S;
                    if (++proof.Pieces > MostProofPieces)
                    {
                        (proof.Unresolved, proof.UnresolvedWhy) = (p, $"bounding it took more than {MostProofPieces} pieces");
                        return;
                    }
                    var (worst, why, unread, twist, across) = PieceProved(row, column, v, a, b, faces, proof, cache, section.Size, holds);
                    if (unread)
                    {
                        proof.Unread = true;
                        continue;
                    }
                    if (worst <= CurvatureTolerance)
                    {
                        proof.Bound = Math.Max(proof.Bound, worst);
                        continue;
                    }
                    // Not proved: sampled where its differences are largest, at its middle and its quarters
                    Span<double> at = [double.IsFinite(worst) ? twist.LargestAt() : 0, double.IsFinite(worst) ? across.LargestAt() : 0.5, 0, -0.5, 0.5];
                    foreach (var lambda in at)
                    {
                        var u = (a + b) / 2 + (b - a) / 2 * lambda;
                        var sample = Sampled(row, column, v, u, faces, proof, cache, section.Size, holds);
                        if (!double.IsFinite(sample))
                            continue;
                        var where = Evaluate(column.Grid, column.Basis, column.VBasis, u, v).S;
                        if (sample > proof.Sampled)
                            (proof.Sampled, proof.SampledAt) = (sample, where);
                        if (sample > CurvatureTolerance)
                        {
                            proof.Exceeded = true;
                            return;
                        }
                    }
                    var mid = (a + b) / 2;
                    if (depth >= MostProofDepth || !(mid > a && mid < b))
                    {
                        (proof.Unresolved, proof.UnresolvedBound) = (p, worst);
                        proof.UnresolvedWhy = double.IsFinite(worst)
                            ? string.Create(System.Globalization.CultureInfo.InvariantCulture, $"its bound there, {worst:G3}, couldn't be brought within it")
                            : $"{(why == "" ? "it couldn't be bounded there" : why)}, however finely it was cut";
                        return;
                    }
                    pieces.Push((mid, b, depth + 1));
                    pieces.Push((a, mid, depth + 1));
                }
            }
        }
    }

    /// <summary>
    /// One piece bounded against every face that may hold a point of it and stands (<see cref="Standing"/>): the largest
    /// bound, why it is none, whether a face whose surface isn't read may hold it, and the differences' models of the
    /// face bounded worst (to sample where they're largest).
    /// </summary>
    private static (double Worst, string Why, bool Unread, TaylorModel Twist, TaylorModel Across) PieceProved(ProofRow row, Column column, double v, double a, double b,
        ImmutableArray<Face> faces, EndProof proof, FaceCache cache, double size, double holds)
    {
        if (LoftModel(row, a, b) is not { } loft)
            return (double.PositiveInfinity, "the loft's normal or weight varies too much across it", false, default, default);
        var outcomes = new List<PieceOutcome>(2);
        foreach (var faceShape in Candidates(faces, BoxOf(loft), proof, cache, holds))
        {
            var face = proof.Of(faceShape, cache);
            if (face.Kind == ProofKind.Unread)
                return (double.PositiveInfinity, "", true, default, default);
            outcomes.Add(PieceBounded(row, column, v, a, b, loft, face, faceShape, proof, cache, size, holds));
        }
        var standing = Standing(outcomes);
        if (standing.Count == 0)
            return (double.PositiveInfinity, "no face of the end holds it", false, default, default);
        var worst = standing[0];
        foreach (var o in standing)
            if (!(o.Worst <= worst.Worst))
                worst = o;
        return (worst.Worst, worst.Why, false, worst.Twist, worst.Across);
    }

    /// <summary>
    /// The measure at one point of a column's end row, against the faces standing there (each holding the point): the
    /// least over them, so a point is past the tolerance only where it is past it against every face it may lie on.
    /// Infinite where no face is known to hold it.
    /// </summary>
    private static double Sampled(ProofRow row, Column column, double v, double u, ImmutableArray<Face> faces, EndProof proof, FaceCache cache, double size, double holds)
    {
        if (LoftModel(row, u, u) is not { } loft)
            return double.PositiveInfinity;
        var outcomes = new List<PieceOutcome>(2);
        foreach (var faceShape in Candidates(faces, BoxOf(loft), proof, cache, holds))
        {
            var face = proof.Of(faceShape, cache);
            if (face.Kind == ProofKind.Unread)
                return double.PositiveInfinity;
            var outcome = PieceBounded(row, column, v, u, u, loft, face, faceShape, proof, cache, size, holds);
            if (outcome.Holds)
                outcomes.Add(outcome);
        }
        var least = double.PositiveInfinity;
        foreach (var o in Standing(outcomes))
            least = Math.Min(least, o.Value);
        return least;
    }
}
