using Kerf.Engine.Numerics;
using System.Collections.Immutable;
using System.Diagnostics;
using System.Globalization;

namespace Kerf.Modeling;

// A Curvature end's proof (decisions 3207 to 3209): the loft's bending against its faces' bounded at every point of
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
    // How many pieces an end's proof may bound before it is refused as not proved: provisional (decision 3209), until
    // the owner rules on the budget for faces whose parametrization is flat along the section (review 8 of L5)
    private const int MostProofPieces = 4096;

    // How often a piece may be halved: past this its width is at the rounding of its parameter
    private const int MostProofDepth = 48;

    /// <summary>
    /// What a Curvature end's proof found, over every loop of the end. Everything is proved in a frame moved to
    /// <see cref="Origin"/> (the end's section's centre): curvature doesn't change, and far from the origin the poles'
    /// coordinates, made small by fused multiply-adds (each rounding then of the small result alone), no longer carry their
    /// size's rounding into the bound (decision 3207).
    /// </summary>
    private sealed class EndProof
    {
        public required Vector3D Origin { get; init; }
        /// <summary>The far end of the band of faces at the end along the loft (the next row in a banded loft, else the other end).</summary>
        public required double Band { get; init; }
        public int Pieces;
        // A face whose surface isn't read: its pieces are searched only (decision 3209)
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
        // Unresolved as the loft's work budget for its proofs ran out (decision 97503): refused, never refined
        public bool Spent;
        // Where pieces were left unresolved, for refinement (decision 3211): each column's end, loop and place in its
        // loop, and the piece's middle in the column's parameter; and whether every unresolved piece's bound was finite (so
        // a finer field there brings it down), not "no face holds it" or a normal that turns, which refining doesn't mend
        public readonly List<ProofPlace> Places = [];
        public bool Refinable = true;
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

    /// <summary>
    /// A test seam (decision 3211's retry): how often a piece may be halved in this flow, in place of
    /// <see cref="MostProofDepth"/>, so that a test can leave pieces unresolved with a finite bound on a loft's first
    /// build and see it refined and built again until proved. Null (always, outside tests) for the constant.
    /// </summary>
    internal static readonly AsyncLocal<int?> ProofDepthForTests = new();

    /// <summary>A place a Curvature end's proof left unresolved (decision 3211): the end (false the start), the loop
    /// (<see cref="Section.Hole"/>, -1 the outer) and the column's place in it, and the piece's middle in the column's
    /// parameter.</summary>
    private readonly record struct ProofPlace(bool End, int Hole, int Column, double U);

    // How many times a loft whose Curvature proof left pieces unresolved is built again, refined there, before it is
    // refused (decision 3211): each halves the spans holding the places once more, so a field's difference there falls by
    // about 2^(p+1) each time; the loft's cost is then at most this many builds more
    private const int MostProofRetries = 3;

    /// <summary>Thrown by a Curvature end's gate where its proof left pieces unresolved and the loft may be built again
    /// refined there (decision 3211); caught where the loft is built, never seen outside it.</summary>
    private sealed class ProofUnresolved(List<ProofPlace> places) : Exception("A curvature end's proof left pieces unresolved.")
    {
        public List<ProofPlace> Places { get; } = places;
    }

    /// <summary>
    /// The places earlier builds of a loft left unresolved (decision 3211), each column's with how many builds left a
    /// place there (a span holding one is halved that many times), whether this build is the last try, and the loft's
    /// work budget for its proofs (<see cref="ProofBudget"/>, decision 97503), shared by every try.
    /// </summary>
    private sealed class ProofRefinement
    {
        private readonly Dictionary<(bool End, int Hole, int Column), List<(double U, int Times)>> _places = [];

        public bool Last { get; private init; }

        public ProofBudget? Budget { get; private init; }

        public static ProofRefinement Of(ProofRefinement? earlier, bool last, ProofBudget? budget = null)
        {
            var made = new ProofRefinement { Last = last, Budget = budget };
            if (earlier is not null)
                foreach (var (key, list) in earlier._places)
                    made._places[key] = [.. list];
            return made;
        }

        public static ProofRefinement With(ProofRefinement? earlier, List<ProofPlace> places, int times)
        {
            var made = Of(earlier, false);
            foreach (var place in places)
            {
                var key = (place.End, place.Hole, place.Column);
                if (!made._places.TryGetValue(key, out var list))
                    made._places[key] = list = [];
                list.Add((place.U, times));
            }
            return made;
        }

        /// <summary>The places in one column of one end's loop, or null for none.</summary>
        public List<(double U, int Times)>? At(bool end, int hole, int column) => _places.GetValueOrDefault((end, hole, column));
    }

    /// <summary>
    /// The work a loft's proofs may do, all told (decision 97503): its Curvature ends' proofs and its fold and crossing
    /// proofs (decision 95602), over the whole loft and every time it is built again (to settle a proof, evened or not,
    /// matched or not, and its weight hint's trial builds). Counted in units of work, not timed, so a loft builds or is
    /// refused alike on every machine, however busy: a Curvature proof's piece is <see cref="PieceWork"/> units and each
    /// pole of a face's cell it composes one more (<see cref="CellWork"/>); a fold proof's halving or piece is
    /// <see cref="HalvingWork"/>. Set so that the suites' lofts take a small share of it (decision 97503 gives the most);
    /// a loft past it is refused with <see cref="ModelingDiagnostics.LoftNotProved"/>, its values <c>work</c> and
    /// <c>work-limit</c>, naming the budget and <see cref="ModelLoftOptions.WorkLimitScale"/>, which raises it.
    /// </summary>
    private sealed class ProofBudget(double scale)
    {
        /// <summary>The budget at a scale of 1, in units (about a microsecond each on the machine it was measured on).</summary>
        public const long MostWork = 60_000_000;

        public double Scale => scale;

        public long Limit { get; } = Scaled(MostWork, scale);

        public long Spent { get; private set; }

        /// <summary>Whether more has been spent than the limit.</summary>
        public bool Over => Spent > Limit;

        /// <summary>Spends <paramref name="units"/>; whether the budget is then past its limit.</summary>
        public bool Charge(long units)
        {
            Spent += units;
            return Spent > Limit;
        }

        /// <summary>A budget of the loft's (a count of pieces or halvings) times the scale, at least 1.</summary>
        public static long Scaled(long budget, double scale) => (long)Math.Clamp(Math.Ceiling(budget * scale), 1, long.MaxValue / 4.0);

        public static int Scaled(int budget, double scale) => (int)Math.Clamp(Math.Ceiling(budget * scale), 1, int.MaxValue / 4.0);

        /// <summary>The refusal's words for the budget: how much, and how to raise it.</summary>
        public string Said() => string.Create(CultureInfo.InvariantCulture,
            $"its proofs used the whole of the loft's work budget, {Spent} of {Limit} units ({MostWork} times ModelLoftOptions.WorkLimitScale, {scale:G6}), before they finished");
    }

    /// <summary>For tests: the loft's proofs' work budget at a scale of 1 (<see cref="ProofBudget.MostWork"/>).</summary>
    internal const long ProofWorkBudget = ProofBudget.MostWork;

    // The units of work of one piece of a Curvature end's proof, of each pole of a face's cell composed over it (counted
    // where the cell is composed), and of each halving or piece of a fold proof: measured so that a unit is about a
    // microsecond (decision 97503)
    private const long PieceWork = 40;
    private const long CellWork = 1;
    private const long HalvingWork = 2;

    // The poles of faces' cells composed on this thread (each cell's (p + 1)(q + 1), times the derivatives it forms), read
    // before and after each piece of a Curvature proof to charge its work; a loft's proofs run on one thread
    [ThreadStatic]
    private static long s_cellPoles;

    /// <summary>For tests: called as each of a loft's proofs ends, with what it spent, to measure the suites' lofts.</summary>
    internal static Action<string>? s_proofTrace;

    // How many unresolved places one end's proof records for refinement before it stops looking
    private const int MostProofPlaces = 64;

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
        // Kerf (decision 98204): the constants as the proof uses them, Taylor models holding the exact values the face's doubles
        // stand for. The axis is the unit A/|A| of the stored direction A (unit only to its rounding): each component
        // within |A_i|·2δ of the stored, δ bounding |1 − A·A| (|1 − 1/|A|| ≤ δ/(1 − δ), as |A| − 1 = (A·A − 1)/(|A| + 1));
        // −1/R and −1/r within an ulp's rounding (u relative); a cone's sin α and cos α from Math.Sin and Math.Cos, taken
        // within 8 ulps (16u relative), as decision 97702 takes atan. Null axis where δ isn't under a half. Init-only: the
        // object is shared by readers once made (ImmutabilityGuard), so Modelled makes a new one with them set
        public TaylorVector? AxisModel { get; private init; }
        public TaylorModel Curvature { get; private init; }
        public TaylorModel MinorCurvature { get; private init; }
        public TaylorModel SinModel { get; private init; }
        public TaylorModel CosModel { get; private init; }

        // A double that rounds an exact value with relative error at most rel: a constant model holding the exact value
        private static TaylorModel Rounded(double value, double rel) =>
            TaylorModel.Constant(value).Widened(ProofRounding.MulUp(rel, Math.Abs(value)));

        private ProofFace Modelled()
        {
            TaylorVector? axisModel = null;
            TaylorModel curvature = default, minorCurvature = default, sinModel = default, cosModel = default;
            if (Kind is ProofKind.Plane or ProofKind.Cylinder or ProofKind.Cone or ProofKind.Torus)
            {
                var a = Axis;
                var aa = a.X * a.X + a.Y * a.Y + a.Z * a.Z;
                // A·A as computed within γ_3 of the exact; 1 − aa near 1 exact (Sterbenz), an ulp allowed all the same
                var delta = ProofRounding.Up(Math.Abs(1 - aa) + ProofRounding.Gamma(4) * aa + TaylorModel.Unit);
                if (delta < 0.5)
                {
                    var rel = ProofRounding.MulUp(2, delta);
                    axisModel = new TaylorVector(Rounded(a.X, rel), Rounded(a.Y, rel), Rounded(a.Z, rel));
                }
            }
            if (Kind is ProofKind.Sphere or ProofKind.Cylinder or ProofKind.Torus && Radius > 0)
                curvature = Rounded(-1 / Radius, TaylorModel.Unit);
            if (Kind == ProofKind.Torus && Minor > 0)
                minorCurvature = Rounded(-1 / Minor, TaylorModel.Unit);
            if (Kind == ProofKind.Cone)
                (sinModel, cosModel) = (Rounded(Sin, 16 * TaylorModel.Unit), Rounded(Cos, 16 * TaylorModel.Unit));
            return new ProofFace
            {
                Kind = Kind, Origin = Origin, Axis = Axis, Radius = Radius, Minor = Minor, Sin = Sin, Cos = Cos, Patch = Patch,
                AxisModel = axisModel, Curvature = curvature, MinorCurvature = minorCurvature, SinModel = sinModel, CosModel = cosModel,
            };
        }

        public static ProofFace Of(Face face, FaceCache cache, Vector3D origin)
        {
            var surface = cache.Surface(face);
            Vector3D V(Point3D p) => new(p.X - origin.X, p.Y - origin.Y, p.Z - origin.Z);
            static Vector3D D(Direction3D d) => new(d.X, d.Y, d.Z);
            if (surface.TryGetPlane(out var plane))
                return new ProofFace { Kind = ProofKind.Plane, Origin = V(plane.Origin), Axis = D(plane.Axis.Direction) }.Modelled();
            if (surface.TryGetSphere(out var sphere))
                return new ProofFace { Kind = ProofKind.Sphere, Origin = V(sphere.Origin), Radius = sphere.Radius }.Modelled();
            if (surface.TryGetCylinder(out var cylinder))
                return new ProofFace { Kind = ProofKind.Cylinder, Origin = V(cylinder.Axis.Origin), Axis = D(cylinder.Axis.Direction), Radius = cylinder.Radius }.Modelled();
            if (surface.TryGetCone(out var cone))
            {
                var angle = Math.Abs(cone.SemiAngle.Radians);
                return new ProofFace { Kind = ProofKind.Cone, Origin = V(cone.Apex), Axis = D(cone.Axis.Direction), Sin = Math.Sin(angle), Cos = Math.Cos(angle) }.Modelled();
            }
            if (surface.TryGetTorus(out var torus))
                return new ProofFace { Kind = ProofKind.Torus, Origin = V(torus.Axis.Origin), Axis = D(torus.Axis.Direction), Radius = torus.MajorRadius, Minor = torus.MinorRadius }.Modelled();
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
        // The rows as balls holding the exact ones (the poles in the proof's frame and the v basis's derivatives in
        // double-double ball arithmetic, decision 3208); null where they couldn't be formed
        public required (DdBall X, DdBall Y, DdBall Z, DdBall W)[][]? Exact { get; init; }
        // Whether any weight differs from 1 (where none does, the weight is 1 everywhere: nothing is divided by it)
        public required bool Rational { get; init; }

        /// <summary>
        /// The row at v of the column's face as it is made (decision 3207): the kernel's surface of its poles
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
            var dvExact = BasisBalls(vb, vs, v);
            var exact = dvExact is null ? null : new (DdBall X, DdBall Y, DdBall Z, DdBall W)[3][];
            var rational = false;
            for (int l = 0; l <= 2; l++)
            {
                rows[l] = new H4[ub.PoleCount];
                if (exact is not null)
                    exact[l] = new (DdBall X, DdBall Y, DdBall Z, DdBall W)[ub.PoleCount];
                for (int a = 0; a < ub.PoleCount; a++)
                {
                    H4 h = default;
                    double size = 0, weight = 0;
                    (DdBall X, DdBall Y, DdBall Z, DdBall W) e = default;
                    for (int b = 0; b <= vb.Degree; b++)
                    {
                        var at = points[a, vs - vb.Degree + b];
                        var wb = weights is { } w ? w[a, vs - vb.Degree + b] : 1.0;
                        rational |= wb != 1;
                        var pole = H4.Of(new Point3D(at.X - origin.X, at.Y - origin.Y, at.Z - origin.Z), wb);
                        var c = l <= vb.Degree ? dv[l, b] : 0;
                        h += c * pole;
                        size += Math.Abs(c) * Math.Max(Math.Max(Math.Abs(pole.X), Math.Abs(pole.Y)), Math.Abs(pole.Z));
                        weight += Math.Abs(c) * Math.Abs(pole.W);
                        if (dvExact is not null && l <= vb.Degree)
                        {
                            var ce = dvExact[l, b];
                            e = (e.X + ce * Pole(Weighted(at.X, origin.X, wb), wb), e.Y + ce * Pole(Weighted(at.Y, origin.Y, wb), wb),
                                e.Z + ce * Pole(Weighted(at.Z, origin.Z, wb), wb), e.W + ce * DdBall.Exact(wb));
                        }
                    }
                    rows[l][a] = h;
                    if (exact is not null)
                        exact[l][a] = e;
                    most[l] = Math.Max(most[l], size);
                    mostWeight[l] = Math.Max(mostWeight[l], weight);
                }
            }
            return new() { Basis = ub, Rows = rows, Most = most, MostWeight = mostWeight, Exact = exact, Rational = rational };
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
    /// there, their Taylor coefficients at the centre the de Boor derivatives (in double-double balls, each rounded once and its
    /// radius in the remainder; decision 3208), then the
    /// rational surface's (The NURBS Book, eq. 4.20), its unit tangent t along the edge, x = n × t, and its form's twist
    /// II(t, x) = (S_uv·N − F·S_uu·N/E)/|N|² and across II(x, x) = (F²·S_uu·N/E − 2F·S_uv·N + E·S_vv·N)/|N|³ (t is S_u's
    /// direction, so its parameters are (1/|S_u|, 0)). Null where a power can't be bounded on the piece.
    /// </summary>
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveOptimization)]
    private static LoftOnPiece? LoftModel(ProofRow row, double a, double b)
    {
        var basis = row.Basis;
        var p = basis.Degree;
        // Kerf (decision 98204): half stepped up past both differences, so centre ± half covers [a, b] whatever the rounding of the
        // centre (a point stays a point)
        var centre = (a + b) / 2;
        var half = a == b ? 0 : ProofRounding.Up(Math.Max(b - centre, centre - a));
        var span = basis.Span(centre);
        // The basis's derivatives at the centre, the rows and the sums as balls holding the exact values (decision 3208):
        // each Taylor coefficient D^(j+k)·half^j/j! rounded to a double, its radius (|λ^j| ≤ 1) into the remainder
        if (row.Exact is not { } exact || BasisBalls(basis, span, centre) is not { } du)
            return null;
        Span<TaylorModel> h = stackalloc TaylorModel[24];
        Span<double> cx = stackalloc double[p + 1], cy = stackalloc double[p + 1], cz = stackalloc double[p + 1], cw = stackalloc double[p + 1];
        var halfBall = DdBall.Exact(half);
        for (int q = 0; q < ProofOrders.Length; q++)
        {
            var (k, l) = ProofOrders[q];
            var rows = exact[l];
            double rx = 0, ry = 0, rz = 0, rw = 0;
            var scaled = DdBall.Exact(1);
            var n = p - k + 1;
            for (int j = 0; j < n; j++)
            {
                if (j > 0 && DdBall.Quotient(scaled * halfBall, DdBall.Exact(j)) is { } next)
                    scaled = next;
                else if (j > 0)
                    return null;
                (DdBall X, DdBall Y, DdBall Z, DdBall W) sum = default;
                for (int i = 0; i <= p; i++)
                {
                    var c = du[j + k, i];
                    var pole = rows[span - p + i];
                    sum = (sum.X + c * pole.X, sum.Y + c * pole.Y, sum.Z + c * pole.Z, sum.W + c * pole.W);
                }
                double r;
                (cx[j], r) = (sum.X * scaled).Rounded;
                rx += r;
                (cy[j], r) = (sum.Y * scaled).Rounded;
                ry += r;
                (cz[j], r) = (sum.Z * scaled).Rounded;
                rz += r;
                (cw[j], r) = (sum.W * scaled).Rounded;
                rw += r;
            }
            // the radii's own sums, of at most p + 1 nonnegative terms, raised past their rounding
            var raise = 1 + TaylorModel.Gamma(p + 3);
            h[4 * q] = TaylorModel.Polynomial(cx[..n], rx * raise);
            h[4 * q + 1] = TaylorModel.Polynomial(cy[..n], ry * raise);
            h[4 * q + 2] = TaylorModel.Polynomial(cz[..n], rz * raise);
            h[4 * q + 3] = TaylorModel.Polynomial(cw[..n], rw * raise);
        }
        TaylorVector A(int q, Span<TaylorModel> m) => new(m[4 * q], m[4 * q + 1], m[4 * q + 2]);
        TaylorVector s0, su, sv, suu, suv, svv;
        if (!row.Rational)
        {
            // Not rational: the weight is 1 everywhere, the surface and its derivatives the homogeneous ones'
            (s0, su, sv, suu, suv, svv) = (A(0, h), A(1, h), A(2, h), A(3, h), A(4, h), A(5, h));
        }
        else
        {
            if (!TaylorModel.TryPow(h[3], -1, out var iw))
                return null;
            s0 = iw * A(0, h);
            su = iw * (A(1, h) - h[7] * s0);
            sv = iw * (A(2, h) - h[11] * s0);
            suu = iw * (A(3, h) - 2 * (h[7] * su) - h[15] * s0);
            suv = iw * (A(4, h) - h[7] * sv - h[11] * su - h[19] * s0);
            svv = iw * (A(5, h) - 2 * (h[11] * sv) - h[23] * s0);
        }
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
    /// An elementary face's form on a piece, from the loft's point in closed form (decision 3208): the foot's outward
    /// normal and principal directions are those at the loft's point's own meridian, so the face's form at the true foot
    /// is an algebraic function of the loft's polynomial, with no projection; and how far the loft's point is from it
    /// (signed: that the face holds the piece, or holds none of it). Against the outward normal: a sphere's II(a, b) = −(a_T·b_T)/R, a cylinder's
    /// −(a·c)(b·c)/R, a cone's −(a·c)(b·c)·cos α/ρ_foot, a torus's −[(a·m)(b·m)/r + (a·c)(b·c)·cos θ/(R + r cos θ)], c the
    /// circumferential and m the meridian unit. Null where a power can't be bounded (the piece is too wide, or near an
    /// axis), for the caller to halve.
    /// </summary>
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveOptimization)]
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
                    if (face.AxisModel is not { } normal)
                        return null;
                    var facing = loft.N.Dot(normal);
                    return (new(zero, zero, zero, facing), q.Dot(normal));
                }
            case ProofKind.Sphere:
                {
                    var rr = q.Dot(q);
                    if (!TaylorModel.TryPow(rr, -0.5, out var ir))
                        return null;
                    var (tn, xn) = (t.Dot(q) * ir, x.Dot(q) * ir);
                    var k = face.Curvature;
                    // t·t = x·x = 1 and t·x = 0, exactly
                    var form = new FaceOnPiece(k * (1 - tn * tn), -k * (tn * xn), k * (1 - xn * xn), loft.N.Dot(q) * ir);
                    return (form, rr * ir - face.Radius);
                }
            case ProofKind.Cylinder:
            case ProofKind.Cone:
            case ProofKind.Torus:
                {
                    if (face.AxisModel is not { } axis)
                        return null;
                    var height = q.Dot(axis);
                    var radial = q - height * axis;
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
                        var k = face.Curvature;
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
                        var (sin, cos) = (face.SinModel, face.CosModel);
                        var along = sin * rho + side * (cos * height);
                        if (!TaylorModel.TryPow(along, -1, out var ia) || !TaylorModel.TryPow(sin, -1, out var isin))
                            return null;
                        var k = -(cos * isin) * ia;
                        // The outward normal cos α e_r − side sin α A
                        var normal = cos * er - (side * sin) * axis;
                        var gap = cos * rho - side * (sin * height);
                        return (new(k * (tc * tc), k * (tc * xc), k * (xc * xc), loft.N.Dot(normal)), gap);
                    }
                    {
                        // A torus: the point less the nearest point of its core circle, (ρ − R) e_r + h A
                        var off = rho - face.Radius;
                        var dd = off * off + height * height;
                        if (!TaylorModel.TryPow(dd, -0.5, out var id))
                            return null;
                        var normal = id * (off * er + height * axis);
                        var cos = off * id;
                        if (!TaylorModel.TryPow(face.Minor * cos + face.Radius, -1, out var ip))
                            return null;
                        var m = normal.Cross(c);
                        var (tm, xm) = (t.Dot(m), x.Dot(m));
                        var km = face.MinorCurvature;
                        var kc = -1 * (cos * ip);
                        var form = new FaceOnPiece(km * (tm * tm) + kc * (tc * tc), km * (tm * xm) + kc * (tc * xc), km * (xm * xm) + kc * (xc * xc), loft.N.Dot(normal));
                        return (form, dd * id - face.Minor);
                    }
                }
        }
        return null;
    }

    /// <summary>
    /// The proof's bound on a piece from the loft's and the face's forms (Compared's Worst, decision 3260, bounded): the
    /// face's form turned to the loft's normal (the sign of n_F·N_L, one over the piece, else none), the twist and across
    /// differences' largest sizes TA and XA, over the least the scale can be, max(1/size, |a| + √(b² + c²)) for the face's
    /// form's mean a, half-difference b and twist c (its largest principal curvature, at least); (XA/2 + √(XA²/4 + TA²))
    /// over that. Infinite where the sign isn't one. And the measure itself at the piece's middle, from the models'
    /// polynomial parts there in plain floating point (the rounding as the search's): a piece of no width is a point
    /// measured, at its true foot.
    /// </summary>
    [System.Runtime.CompilerServices.MethodImpl(System.Runtime.CompilerServices.MethodImplOptions.AggressiveOptimization)]
    private static (double Worst, TaylorModel Twist, TaylorModel Across, double Value) FormsBounded(in LoftOnPiece loft, in FaceOnPiece face, double size)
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
        // The ranges are enclosures; what follows them is a few double operations (a square root, sums, products and a
        // quotient, each within u = 1.1e-16 of its exact value, so the lot within 10u). The factors (1 ∓ 1e-14), some 90u,
        // put the scale below and the bound above what exact arithmetic gives from the same ranges
        // Kerf (decision 98203): and each operation's result stepped an ulp the side it must err (the factors kept as floors)
        var principal = ProofRounding.Down(mean.LeastAbs() + ProofRounding.Down(Math.Sqrt(Math.Max(0, spread.Range().Lo))));
        var scale = Math.Max(1 / size, ProofRounding.Down(principal * (1 - 1e-14)));
        var (ta, xa) = (twist.MostAbs(), across.MostAbs());
        var root = ProofRounding.Up(Math.Sqrt(ProofRounding.AddUp(ProofRounding.MulUp(xa, xa) / 4, ProofRounding.MulUp(ta, ta))));
        var worst = ProofRounding.Up(ProofRounding.DivUp(ProofRounding.AddUp(xa / 2, root), scale) * (1 + 1e-14));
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
        {
            if (!cache.ProofRead.TryGetValue(face, out var read))
                cache.ProofRead[face] = read = ProofFace.Of(face, cache, default).Kind != ProofKind.Unread;
            if (!read)
                return false;
        }
        return true;
    }

    /// <summary>
    /// The outcome of bounding one piece against one face: its bound, its difference models (to sample where they're
    /// largest), why it couldn't be bounded, and the measure at its middle; whether the face is shown to hold none of the
    /// piece (<see cref="Off"/>) or all of it (<see cref="Holds"/>).
    /// </summary>
    private readonly record struct PieceOutcome(double Worst, TaylorModel Twist, TaylorModel Across, string Why, double Value = double.PositiveInfinity,
        bool Off = false, bool Holds = false);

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
        if (!(model.Gap.MostAbs() <= holds))
            return none with { Why = "the face doesn't hold all of it" };
        var (worst, twist, across, value) = FormsBounded(loft, model.Form, size);
        return new(worst, twist, across, double.IsFinite(worst) ? "" : "the loft's normal turns from the face's across it", value, false, true);
    }

    /// <summary>The box a piece of the loft's end row lies in, in the proof's frame.</summary>
    private static (Vector3D Lo, Vector3D Hi) BoxOf(in LoftOnPiece loft)
    {
        var (x, y, z) = (loft.S.X.Range(), loft.S.Y.Range(), loft.S.Z.Range());
        return (new(x.Lo, y.Lo, z.Lo), new(x.Hi, y.Hi, z.Hi));
    }

    /// <summary>
    /// The faces a piece of a column's end row is proved against (decision 3210, as amended by 3279's runs): the face
    /// each run of the section the piece lies along carries on, and no other. <see cref="ProofFaces.Joint"/> is set where
    /// every point of the piece lies within the hold distance of one joint of two runs (or of a corner of the section):
    /// there a point lies on the runs either side (3279 (4), (5)), and the measure takes either run's face, so the piece
    /// is proved against either (the least of their bounds, each holding all of it). Elsewhere it is proved against
    /// every face listed (the largest), each of which must hold all of it or be shown off it, else it is halved.
    /// A face that only agreed with a run's along it (<c>Stretch.Agreeing</c>) is never proved against: the run carries on
    /// its own face, the one reported (<c>EndRun.Face</c>, the first of them given), and the others are compared with it
    /// point by point as the search asks (3279 (5)).
    /// </summary>
    private readonly record struct ProofFaces(List<Face> Faces, bool Joint);

    private static ProofFaces FacesOf(EndRuns runs, Point3D from, Point3D middle, Point3D to, (Vector3D Lo, Vector3D Hi) box, Vector3D origin, double holds)
    {
        if (runs.Single is { } only)
            return new([only], false);
        var faces = new List<Face>(2);
        void Add(Face face)
        {
            foreach (var f in faces)
                if (SameFace(f, face))
                    return;
            faces.Add(face);
        }
        // Every run between the piece's ends' places along the section: on one edge, those between; across a corner of
        // the section, the rest of the first edge and the start of the next (and, where they are further apart, both
        // edges' runs whole)
        var (pa, ta) = runs.Locate(from);
        var (pm, _) = runs.Locate(middle);
        var (pb, tb) = runs.Locate(to);
        double FractionOf(int piece, double t)
        {
            var edge = runs.Section.Pieces[piece];
            return edge.T1 == edge.T0 ? 0 : Math.Clamp((t - edge.T0) / (edge.T1 - edge.T0), 0, 1);
        }
        var (fa, fb) = (FractionOf(pa, ta), FractionOf(pb, tb));
        var n = runs.Pieces.Length;
        if (pa == pb && pm == pa)
        {
            var (lo, hi) = (Math.Min(fa, fb), Math.Max(fa, fb));
            foreach (var run in runs.Pieces[pa])
                if (run.To >= lo && run.From <= hi)
                    Add(run.Face);
        }
        else if (pa != pb && pm == pa && (pa + 1) % n == pb)
        {
            foreach (var run in runs.Pieces[pa])
                if (run.To >= fa)
                    Add(run.Face);
            foreach (var run in runs.Pieces[pb])
                if (run.From <= fb)
                    Add(run.Face);
        }
        else if (pa != pb && pm == pb && (pb + 1) % n == pa)
        {
            foreach (var run in runs.Pieces[pb])
                if (run.To >= fb)
                    Add(run.Face);
            foreach (var run in runs.Pieces[pa])
                if (run.From <= fa)
                    Add(run.Face);
        }
        else
            foreach (var piece in new[] { pa, pm, pb }.Distinct())
                foreach (var run in runs.Pieces[piece])
                    Add(run.Face);
        // Within the hold distance of a joint all over: the piece's box (the loft's enclosure) within it of the joint
        var (run0, beside) = runs.At(middle, holds);
        if (beside is not null)
        {
            var edge = runs.Section.Pieces[run0.Piece];
            // On one edge the run after starts where this one ends, the run before ends where it starts
            var near = beside.Piece != run0.Piece ? Corner(runs, run0, beside)
                : edge.At(Fraction(edge, beside.From >= run0.To ? run0.To : run0.From));
            var joint = new Vector3D(near.X - origin.X, near.Y - origin.Y, near.Z - origin.Z);
            double far = 0;
            foreach (var x in new[] { box.Lo.X, box.Hi.X })
                foreach (var y in new[] { box.Lo.Y, box.Hi.Y })
                    foreach (var z in new[] { box.Lo.Z, box.Hi.Z })
                        far = Math.Max(far, (new Vector3D(x, y, z) - joint).Magnitude);
            if (far <= holds)
            {
                Add(run0.Face);
                Add(beside.Face);
                return new(faces, faces.Count > 1);
            }
        }
        return new(faces, false);
    }

    /// <summary>Where two runs on neighboring edges of the section meet: the corner nearer between the first's ends and the
    /// second's.</summary>
    private static Point3D Corner(EndRuns runs, Stretch run, Stretch beside)
    {
        var (a, b) = (runs.Section.Pieces[run.Piece], runs.Section.Pieces[beside.Piece]);
        var ends = new[] { a.At(Fraction(a, run.From)), a.At(Fraction(a, run.To)) };
        var others = new[] { b.At(Fraction(b, beside.From)), b.At(Fraction(b, beside.To)) };
        var (best, at) = (double.PositiveInfinity, ends[0]);
        foreach (var e in ends)
            foreach (var o in others)
                if (e.DistanceTo(o) < best)
                    (best, at) = (e.DistanceTo(o), e);
        return at;
    }

    /// <summary>
    /// A Curvature end's columns proved against their faces (decisions 3207 and 3210): each span of each column cut
    /// into pieces, each bounded against the face its run of the section carries on (decision 3279; either run's within
    /// the hold distance of a joint, <see cref="FacesOf"/>), halved until proved, or a sample shows a point past the
    /// tolerance against every face it may lie on, or the budget or depth is spent. A piece that a face whose surface isn't read may hold is left to the search.
    /// </summary>
    private static void ColumnsProved(Section section, ImmutableArray<Face> faces, Column[] columns, double v, FaceCache cache, EndProof proof)
    {
        // Charged to the loft's budget (decision 97503), checked before each piece and each span's breaks
        var budget = cache.Refine?.Budget;
        var (pieces, poles, since) = (proof.Pieces, s_cellPoles, Stopwatch.GetTimestamp());
        try
        {
            ColumnsProvedWithin(section, faces, columns, v, cache, proof, budget);
        }
        finally
        {
            s_proofTrace?.Invoke(string.Create(CultureInfo.InvariantCulture,
                $"curvature pieces {proof.Pieces - pieces} poles {s_cellPoles - poles} ms {Stopwatch.GetElapsedTime(since).TotalMilliseconds:F1} spent {budget?.Spent ?? 0}"));
        }
    }

    private static void ColumnsProvedWithin(Section section, ImmutableArray<Face> faces, Column[] columns, double v, FaceCache cache, EndProof proof, ProofBudget? budget)
    {
        var mostPieces = ProofBudget.Scaled(MostProofPieces, budget?.Scale ?? 1);
        var poles = s_cellPoles;
        // Charges the work since the last look; true, and the end left unresolved there, where the budget is spent
        bool Spent(Point3D p)
        {
            var now = s_cellPoles;
            if (budget is null || !budget.Charge((now - poles) * CellWork))
            {
                poles = now;
                return false;
            }
            (proof.Unresolved, proof.UnresolvedBound, proof.Spent, proof.Refinable) = (p, double.PositiveInfinity, true, false);
            return true;
        }
        var holds = 1e-6 * Math.Max(1, section.Size);
        // Which of a piece's samples were measured against elementary faces alone
        Span<bool> plain = stackalloc bool[5];
        for (int index = 0; index < columns.Length; index++)
        {
            var column = columns[index];
            if (proof.Exceeded || proof.Spent || proof.Places.Count >= MostProofPlaces || proof.Pieces > mostPieces)
                return;
            if (column.Collapsed.Length > 0 && column.Collapsed[v == 0 ? 0 : ^1])
                continue;
            var middle = Evaluate2(column.Grid, column.Basis, column.VBasis, 0.5, v);
            var hint = Across(section, faces, middle.S, middle.Su, null, cache).Face;
            var runs = cache.Runs(section, faces);
            var row = ProofRow.Of(column, v, proof.Band, proof.Origin);
            // the spans of the face as made (its knots across are the column's)
            var (knots, _) = LoftBasis.DistinctKnots(row.Basis.Knots);
            for (int s = 0; s + 1 < knots.Length; s++)
            {
                var pieces = new Stack<(double A, double B, int Depth)>();
                if (Spent(Evaluate(column.Grid, column.Basis, column.VBasis, knots[s], v).S))
                    return;
                var starts = ProofBreaks(section, faces, column, v, knots[s], knots[s + 1], hint, cache, proof, holds);
                for (int i = starts.Count - 2; i >= 0; i--)
                    pieces.Push((starts[i], starts[i + 1], 0));
                while (pieces.Count > 0)
                {
                    var (a, b, depth) = pieces.Pop();
                    var p = Evaluate(column.Grid, column.Basis, column.VBasis, (a + b) / 2, v).S;
                    budget?.Charge(PieceWork);
                    if (Spent(p))
                        return;
                    if (++proof.Pieces > mostPieces)
                    {
                        (proof.Unresolved, proof.UnresolvedWhy) = (p, string.Create(CultureInfo.InvariantCulture,
                            $"bounding it took more than its budget of {mostPieces} pieces ({MostProofPieces} times ModelLoftOptions.WorkLimitScale, {budget?.Scale ?? 1:G6}), so it was left there"));
                        // Not refined: the pieces a face of flat parametrization takes are the face's, not the field's
                        // (review 8's degree-25 faces at powers 21 and 29 spent the budget again in each of three more
                        // builds, 30 to 43 s, and were refused all the same)
                        proof.Refinable = false;
                        return;
                    }
                    var (worst, why, unread, twist, across) = PieceProved(row, column, v, a, b, runs, proof, cache, section.Size, holds);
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
                    // A point sampled again against elementary faces alone measures what it did (and leaves nothing behind,
                    // as a patch's feet are), so it isn't sampled twice
                    plain.Clear();
                    for (int k = 0; k < at.Length; k++)
                    {
                        var lambda = at[k];
                        var again = false;
                        for (int j = 0; j < k && !again; j++)
                            again = plain[j] && at[j] == lambda;
                        if (again)
                            continue;
                        var u = (a + b) / 2 + (b - a) / 2 * lambda;
                        var sample = Sampled(row, column, v, u, runs, proof, cache, section.Size, holds, out var patched);
                        plain[k] = !patched;
                        if (!double.IsFinite(sample))
                            continue;
                        var where = Evaluate(column.Grid, column.Basis, column.VBasis, u, v).S;
                        if (sample > proof.Sampled)
                            (proof.Sampled, proof.SampledAt) = (sample, where);
                        if (sample > CurvatureTolerance)
                        {
                            proof.Exceeded = true;
                            proof.Places.Add(new(v != 0, section.Hole, index, u));
                            return;
                        }
                    }
                    var mid = (a + b) / 2;
                    if (depth >= (ProofDepthForTests.Value ?? MostProofDepth) || !(mid > a && mid < b))
                    {
                        // Recorded, and the next piece taken: each unresolved place is one for refinement (decision 3211)
                        if (proof.Unresolved is null)
                        {
                            (proof.Unresolved, proof.UnresolvedBound) = (p, worst);
                            proof.UnresolvedWhy = double.IsFinite(worst)
                                ? string.Create(System.Globalization.CultureInfo.InvariantCulture, $"its bound there, {worst:G3}, couldn't be brought within it")
                                : $"{(why == "" ? "it couldn't be bounded there" : why)}, however finely it was cut";
                        }
                        proof.Refinable &= double.IsFinite(worst);
                        proof.Places.Add(new(v != 0, section.Hole, index, mid));
                        if (proof.Places.Count >= MostProofPlaces)
                            return;
                        continue;
                    }
                    pieces.Push((mid, b, depth + 1));
                    pieces.Push((a, mid, depth + 1));
                }
            }
        }
    }

    /// <summary>
    /// One piece bounded against the faces its runs carry on (<see cref="FacesOf"/>): the largest bound over them, each
    /// holding all of the piece or shown off it (one that holds only part of it leaves the piece to be halved), or within
    /// the hold distance of a joint the least over those holding all of it; why it is none; whether a face whose surface
    /// isn't read is among them; and the differences' models of the face bounded (to sample where they're largest).
    /// </summary>
    private static (double Worst, string Why, bool Unread, TaylorModel Twist, TaylorModel Across) PieceProved(ProofRow row, Column column, double v, double a, double b,
        EndRuns runs, EndProof proof, FaceCache cache, double size, double holds)
    {
        if (LoftModel(row, a, b) is not { } loft)
            return (double.PositiveInfinity, "the loft's normal or weight varies too much across it", false, default, default);
        var (from, middle, to) = (Evaluate(column.Grid, column.Basis, column.VBasis, a, v).S, Evaluate(column.Grid, column.Basis, column.VBasis, (a + b) / 2, v).S, Evaluate(column.Grid, column.Basis, column.VBasis, b, v).S);
        var (faces, joint) = FacesOf(runs, from, middle, to, BoxOf(loft), proof.Origin, holds);
        PieceOutcome? chosen = null;
        var held = false;
        foreach (var faceShape in faces)
        {
            var face = proof.Of(faceShape, cache);
            if (face.Kind == ProofKind.Unread)
                return (double.PositiveInfinity, "", true, default, default);
            var outcome = PieceBounded(row, column, v, a, b, loft, face, faceShape, proof, cache, size, holds);
            if (outcome.Off)
                continue;
            if (!outcome.Holds)
            {
                if (joint)
                    continue;
                // Its run's face holds only part of the piece: halved until each part lies along one run
                return (double.PositiveInfinity, outcome.Why == "" ? "its face doesn't hold all of it" : outcome.Why, false, default, default);
            }
            held = true;
            if (chosen is not { } c || (joint ? outcome.Worst < c.Worst : !(outcome.Worst <= c.Worst)))
                chosen = outcome;
        }
        if (!held || chosen is not { } worst)
            return (double.PositiveInfinity, "no face the section carries on there holds it", false, default, default);
        return (worst.Worst, worst.Why, false, worst.Twist, worst.Across);
    }

    /// <summary>
    /// The measure at one point of a column's end row, against the faces its run carries on there (either run's within the
    /// hold distance of a joint), each holding the point: the least over them, so a point is past the tolerance only where
    /// it is past it against every face it may lie on. Infinite where no face is known to hold it. Whether a patch face
    /// was among them (whose feet the measure leaves for the next).
    /// </summary>
    private static double Sampled(ProofRow row, Column column, double v, double u, EndRuns runs, EndProof proof, FaceCache cache, double size, double holds, out bool patched)
    {
        patched = false;
        if (LoftModel(row, u, u) is not { } loft)
            return double.PositiveInfinity;
        var p = Evaluate(column.Grid, column.Basis, column.VBasis, u, v).S;
        var least = double.PositiveInfinity;
        foreach (var faceShape in FacesOf(runs, p, p, p, BoxOf(loft), proof.Origin, holds).Faces)
        {
            var face = proof.Of(faceShape, cache);
            if (face.Kind == ProofKind.Unread)
                return double.PositiveInfinity;
            patched |= face.Kind == ProofKind.Patch;
            var outcome = PieceBounded(row, column, v, u, u, loft, face, faceShape, proof, cache, size, holds);
            if (outcome.Holds)
                least = Math.Min(least, outcome.Value);
        }
        return least;
    }
}
