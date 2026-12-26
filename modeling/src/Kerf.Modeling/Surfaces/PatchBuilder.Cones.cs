using Kerf.Construction;

namespace Kerf.Modeling;

/// <summary>
/// A quick proof that a Coons patch neither folds nor passes through itself, for most of those that don't (decision
/// 84308): the kernel's proof (<see cref="Kerf.Construction.Surfaces.Folds(Face, CancellationToken)"/>), which bounds its
/// rounding rigorously and works span by span, is left for the rest. It only ever says yes or that it doesn't know.
/// </summary>
/// <remarks>
/// <para>Along u the surface runs in the cone spanned by the differences of neighboring control points along u, and so
/// for v: for a B-spline, by its derivative's control points; for a rational one, where its weights are the products of a
/// factor a row and a factor a column, because the ratio of one basis function to an earlier one never falls. For any other
/// weights, within one span: with S = P / W, the derivative along u runs as W P' - P W', whose Bézier coefficients are the
/// directions taken. Over a
/// rectangle of the parameters, two points of the surface differ by a way along u and one along v, each a sum of
/// directions in the cones of the pieces that cover the rectangle. Seen along the patch's normal, each cone is a fan of
/// directions in a plane. Where the two fans, each under a half turn, neither meet nor meet each other's reverse, two such
/// ways never cancel, so the surface passes through no point of the rectangle twice, and its normal vanishes nowhere in it.
/// How far the directions lean out of that plane, as they do where the patch bends, doesn't matter.</para>
/// <para>The patch is quartered until each piece is shown so: first at its knots, on its own control points, so that a
/// surface of many spans takes few pieces, then within a span, by its Bézier control points. Every two pieces are then
/// shown to share no point: those near in parameters over the rectangle that holds both, the others by the boxes of their
/// control points, or by a plane between them, quartering until they are. It works from the patch's own middle, and its
/// margins, a millionth of a radian and a billionth of the patch's size, are far above its rounding, wherever the patch
/// lies: what is judged is the surface as made, its control points as they were rounded.</para>
/// </remarks>
internal static partial class PatchBuilder
{
    internal static bool Spread(Face face) =>
        face.TryGetSurface(out var basis) && basis is BSplineSurface { IsUPeriodic: false, IsVPeriodic: false } surface && Pieces.Of(surface) is { } pieces && pieces.Apart();

    // The middle of a surface's control points, the furthest that one lies from it along an axis, and their largest coordinate
    private static (Vector3D Middle, double Size, double Far) Extent(BSplineSurface surface)
    {
        var points = surface.ControlPoints;
        Vector3D low = new(double.MaxValue, double.MaxValue, double.MaxValue), high = -low;
        for (int i = 0; i < surface.UControlPointCount; i++)
            for (int j = 0; j < surface.VControlPointCount; j++)
            {
                var p = points[i, j];
                low = new(Math.Min(low.X, p.X), Math.Min(low.Y, p.Y), Math.Min(low.Z, p.Z));
                high = new(Math.Max(high.X, p.X), Math.Max(high.Y, p.Y), Math.Max(high.Z, p.Z));
            }
        var middle = (low + high) * 0.5;
        return (middle, Largest(high - middle), Math.Max(Largest(low), Largest(high)));

        static double Largest(Vector3D x) => Math.Max(Math.Abs(x.X), Math.Max(Math.Abs(x.Y), Math.Abs(x.Z)));
    }

    // The kernel's proof, whose margins are shares of the coordinates: of the surface moved to its own middle where it lies
    // over FarOut times its size out, and the point it names moved back
    internal static SurfaceFoldProof KernelProof(Face face)
    {
        if (face.TryGetSurface(out var basis) && basis is BSplineSurface surface && Extent(surface) is var (middle, size, far) && far > FarOut * size
            && Surfaces.Folds((BSplineSurface)surface.Translated(-middle)).TryGetValue(out var moved))
            return moved.At is { } at ? moved with { At = at + middle } : moved;
        return Surfaces.Folds(face).TryGetValue(out var proof) ? proof : new(SurfaceFoldOutcome.NotProved, null, "the check failed");
    }

    private const double FarOut = 10;

    private sealed class Pieces
    {
        // The control points and directions looked at, and the pieces and pairs of them, before it gives up: mostly some 20 ms.
        // And how often a span is quartered at most
        private const int MostWork = 8_000_000;
        private const int MostSteps = 16_000;
        private const int MostDepth = 12;
        // The least angle by which two fans, and distance by which two boxes (a share of the patch's size), are apart
        private const double LeastAngle = 1e-6;
        private const double LeastGap = 1e-9;
        // A difference of control points under this share of the patch's size has no direction to rely on
        private const double LeastDifference = 1e-7;

        private readonly record struct Pole(Vector3D P, double W)
        {
            public Pole To(Pole to, double t) => new(P * (1 - t) + to.P * t, W * (1 - t) + to.W * t);
            public Vector3D Point => P / W;
        }

        // The directions of a sheet's differences along u and v, seen in the plane of two of them: a fan each
        private struct Fans
        {
            private readonly Vector3D _x, _y;
            private readonly (double X, double Y) _v;
            private (double X, double Y) _lowU, _highU, _lowV, _highV;
            private readonly bool _flat;

            public Fans(Vector3D u, Vector3D v)
            {
                var normal = u.Cross(v);
                double size = u.Magnitude, square = normal.Magnitude;
                _flat = !(square > LeastAngle * size * v.Magnitude);
                if (_flat)
                    return;
                (_x, _y) = (u / size, normal.Cross(u) / (square * size));
                _v = (v.Dot(_x), v.Dot(_y));
                (_lowU, _highU, _lowV, _highV) = ((1, 0), (1, 0), _v, _v);
            }

            // Takes a piece's directions in; false once a fan is a half turn or the two meet
            public bool Take(Piece piece)
            {
                if (_flat || piece.AlongU is null || piece.AlongV is null)
                    return false;
                foreach (var way in piece.AlongU)
                {
                    (double X, double Y) at = (way.Dot(_x), way.Dot(_y));
                    if (!(at.X > LeastAngle))
                        return false;
                    if (Turn(_lowU, at) < 0)
                        _lowU = at;
                    if (Turn(_highU, at) > 0)
                        _highU = at;
                }
                double size = Math.Sqrt(_v.X * _v.X + _v.Y * _v.Y);
                foreach (var way in piece.AlongV)
                {
                    (double X, double Y) at = (way.Dot(_x), way.Dot(_y));
                    if (!(at.X * _v.X + at.Y * _v.Y > LeastAngle * size))
                        return false;
                    if (Turn(_lowV, at) < 0)
                        _lowV = at;
                    if (Turn(_highV, at) > 0)
                        _highV = at;
                }
                // v's fan wholly on from u's, and wholly short of u's reverse
                return Before(_highU, _lowV) && Before(_lowU, _highV);
            }

            private static double Turn((double X, double Y) a, (double X, double Y) b) => a.X * b.Y - a.Y * b.X;

            private static bool Before((double X, double Y) a, (double X, double Y) b) =>
                Turn(a, b) > LeastAngle * Math.Sqrt((a.X * a.X + a.Y * a.Y) * (b.X * b.X + b.Y * b.Y));
        }

        private sealed class Piece
        {
            // Its poles (homogeneous), and its rectangle in the parameters
            public required Pole[,] Poles;
            public double U0, U1, V0, V1;
            // The spans it covers, none once it is within one, and how often that one is quartered
            public int SpanU, SpansU, SpanV, SpansV, Depth;
            // The directions between neighboring control points along u and v, null where two are too near for one, and their
            // means; and whether those alone show that the piece passes through no point twice
            public Vector3D[]? AlongU, AlongV;
            public Vector3D U, V;
            public bool Shown;
            public Vector3D Low, High;
            public Piece[]? Parts;

            public double Size => (High - Low).Magnitude;
        }

        private readonly Pole[,] _poles;
        private readonly double[] _u, _v;
        private readonly int[] _spansU, _spansV;
        private readonly int _p, _q;
        private readonly double _gap, _difference;
        // Whether the weights are the products of a factor a row and a factor a column
        private readonly bool _product;
        private readonly CancellationToken _cancel = Cancellation.Current;
        private Piece? _root;
        private int _work, _steps;

        private Pieces(Pole[,] poles, double[] u, double[] v, int p, int q, double size, bool product)
        {
            (_poles, _u, _v, _p, _q, _product) = (poles, u, v, p, q, product);
            (_gap, _difference) = (LeastGap * size, LeastDifference * size);
            _spansU = Spans(u, p);
            _spansV = Spans(v, q);

            static int[] Spans(double[] knots, int degree) =>
                [.. Enumerable.Range(degree, knots.Length - 2 * degree - 1).Where(k => knots[k + 1] > knots[k])];
        }

        public static Pieces? Of(BSplineSurface surface)
        {
            var points = surface.ControlPoints;
            var weights = surface.Weights;
            int nu = surface.UControlPointCount, nv = surface.VControlPointCount;
            var poles = new Pole[nu, nv];
            bool product = true;
            // From the patch's own middle, so that far from the origin it is judged as it is there
            var (middle, size, far) = Extent(surface);
            for (int i = 0; i < nu; i++)
                for (int j = 0; j < nv; j++)
                {
                    double w = weights[i, j];
                    if (!(w > 0))
                        return null;
                    product &= Math.Abs(w * weights[0, 0] - weights[i, 0] * weights[0, j]) <= 1e-12 * weights[i, 0] * weights[0, j];
                    var p = points[i, j];
                    poles[i, j] = new((new Vector3D(p.X, p.Y, p.Z) - middle) * w, w);
                }
            double[] u = [.. surface.UKnotSequence], v = [.. surface.VKnotSequence];
            if (!(size > 0) || !double.IsFinite(far) || u.Length != nu + surface.UDegree + 1 || v.Length != nv + surface.VDegree + 1)
                return null;
            return new(poles, u, v, surface.UDegree, surface.VDegree, size, product);
        }

        public bool Apart()
        {
            if (_spansU.Length == 0 || _spansV.Length == 0)
                return false;
            _root = Block(0, _spansU.Length, 0, _spansV.Length, 0);
            return Proved(_root);
        }

        // The piece over whole spans, on the surface's own control points
        private Piece Block(int spanU, int spansU, int spanV, int spansV, int depth)
        {
            int i0 = _spansU[spanU] - _p, i1 = _spansU[spanU + spansU - 1], j0 = _spansV[spanV] - _q, j1 = _spansV[spanV + spansV - 1];
            var poles = new Pole[i1 - i0 + 1, j1 - j0 + 1];
            for (int i = i0; i <= i1; i++)
                for (int j = j0; j <= j1; j++)
                    poles[i - i0, j - j0] = _poles[i, j];
            var piece = new Piece
            {
                Poles = poles, U0 = _u[_spansU[spanU]], U1 = _u[i1 + 1], V0 = _v[_spansV[spanV]], V1 = _v[j1 + 1],
                SpanU = spanU, SpansU = spansU, SpanV = spanV, SpansV = spansV, Depth = depth,
            };
            // One span by its Bézier control points, which lie far closer to it
            if (spansU == 1 && spansV == 1)
                piece.Poles = Bezier(piece);
            return Measured(piece);
        }

        private Piece Measured(Piece piece)
        {
            var poles = piece.Poles;
            _work += 4 * poles.Length;
            int nu = poles.GetLength(0), nv = poles.GetLength(1);
            var points = new Vector3D[nu, nv];
            double x0 = double.MaxValue, y0 = double.MaxValue, z0 = double.MaxValue, x1 = double.MinValue, y1 = double.MinValue, z1 = double.MinValue;
            for (int i = 0; i < nu; i++)
                for (int j = 0; j < nv; j++)
                {
                    var p = points[i, j] = poles[i, j].Point;
                    (x0, y0, z0) = (Math.Min(x0, p.X), Math.Min(y0, p.Y), Math.Min(z0, p.Z));
                    (x1, y1, z1) = (Math.Max(x1, p.X), Math.Max(y1, p.Y), Math.Max(z1, p.Z));
                }
            (piece.Low, piece.High) = (new(x0, y0, z0), new(x1, y1, z1));
            if (_product)
            {
                (piece.AlongU, piece.U) = Ways(points, nu - 1, nv, 1, 0);
                (piece.AlongV, piece.V) = Ways(points, nu, nv - 1, 0, 1);
            }
            else if (piece.SpansU <= 1 && piece.SpansV <= 1)
            {
                (piece.AlongU, piece.U) = Slopes(nu - 1, nv - 1, (i, j) => poles[i, j]);
                (piece.AlongV, piece.V) = Slopes(nv - 1, nu - 1, (i, j) => poles[j, i]);
            }
            var fans = new Fans(piece.U, piece.V);
            piece.Shown = fans.Take(piece);
            return piece;
        }

        // The directions between neighboring points, and their mean; null where two are too near for one
        private (Vector3D[]? Ways, Vector3D Mean) Ways(Vector3D[,] points, int nu, int nv, int di, int dj)
        {
            var ways = new Vector3D[nu * nv];
            Vector3D sum = default;
            int n = 0;
            for (int i = 0; i < nu; i++)
                for (int j = 0; j < nv; j++)
                {
                    var d = points[i + di, j + dj] - points[i, j];
                    double size = d.Magnitude;
                    if (!(size > _difference))
                        return (null, default);
                    sum += ways[n++] = d / size;
                }
            return (ways, sum / n);
        }

        // The directions of the Bézier coefficients of W P' - P W', P the numerator from the first pole and ' along the first of
        // the degrees, and their mean
        private (Vector3D[]? Ways, Vector3D Mean) Slopes(int p, int q, Func<int, int, Pole> pole)
        {
            var origin = pole(0, 0).Point;
            var at = new (Vector3D P, double W)[p + 1, q + 1];
            double least = double.MaxValue;
            for (int i = 0; i <= p; i++)
                for (int j = 0; j <= q; j++)
                {
                    var (x, w) = pole(i, j);
                    at[i, j] = (x - origin * w, w);
                    least = Math.Min(least, w);
                }
            // The product of two Bézier polynomials of degrees m and n: coefficient k takes the i-th of one and the (k - i)-th of
            // the other by C(m, i) C(n, k - i) / C(m + n, k)
            double[] c = Binomials(p - 1), d = Binomials(p), cd = Binomials(2 * p - 1), e = Binomials(q), ee = Binomials(2 * q);
            var ways = new Vector3D[2 * p * (2 * q + 1)];
            Vector3D sum = default;
            for (int k = 0; k < 2 * p; k++)
                for (int l = 0; l <= 2 * q; l++)
                {
                    Vector3D way = default;
                    for (int i = Math.Max(0, k - p); i <= Math.Min(p - 1, k); i++)
                        for (int j = Math.Max(0, l - q); j <= Math.Min(q, l); j++)
                        {
                            var (o, w) = at[k - i, l - j];
                            var (from, to) = (at[i, j], at[i + 1, j]);
                            way += ((to.P - from.P) * w - o * (to.W - from.W)) * (c[i] * d[k - i] * e[j] * e[l - j]);
                        }
                    way /= cd[k] * ee[l];
                    double size = way.Magnitude;
                    if (!(size > _difference * least * least))
                        return (null, default);
                    sum += ways[k * (2 * q + 1) + l] = way / size;
                }
            return (ways, sum / ways.Length);

            static double[] Binomials(int n)
            {
                var row = new double[n + 1];
                row[0] = 1;
                for (int i = 1; i <= n; i++)
                    row[i] = row[i - 1] * (n - i + 1) / i;
                return row;
            }
        }

        private bool Spent()
        {
            if ((++_steps & 255) == 255)
                Cancellation.ThrowIfRequested(_cancel);
            return _work > MostWork || _steps > MostSteps;
        }

        private bool Proved(Piece piece)
        {
            if (piece.Shown)
                return true;
            if (Spent() || piece.Depth >= MostDepth && piece.SpansU <= 1 && piece.SpansV <= 1)
                return false;
            var parts = Parts(piece);
            foreach (var part in parts)
                if (!Proved(part))
                    return false;
            for (int i = 0; i < parts.Length; i++)
                for (int j = i + 1; j < parts.Length; j++)
                    if (!Parted(parts[i], parts[j]))
                        return false;
            return true;
        }

        // Whether two pieces share no point but where they join
        private bool Parted(Piece a, Piece b)
        {
            double gap = _gap;
            if (a.Low.X > b.High.X + gap || b.Low.X > a.High.X + gap || a.Low.Y > b.High.Y + gap || b.Low.Y > a.High.Y + gap || a.Low.Z > b.High.Z + gap || b.Low.Z > a.High.Z + gap)
                return true;
            if (Spent())
                return false;
            double u0 = Math.Min(a.U0, b.U0), u1 = Math.Max(a.U1, b.U1), v0 = Math.Min(a.V0, b.V0), v1 = Math.Max(a.V1, b.V1);
            // Seen along the normal between them
            var (fansU, fansV) = (a.U + b.U, a.V + b.V);
            for (int finer = 0; finer < 2; finer++)
            {
                var fans = new Fans(fansU, fansV);
                if (Over(_root!, u0, u1, v0, v1, finer > 0, ref fans))
                    return true;
            }
            // By a plane between them: square to the way between their middles, or along the one or the other's lines, as two
            // cells of a sheared net lie
            bool touch = a.U0 <= b.U1 && b.U0 <= a.U1 && a.V0 <= b.V1 && b.V0 <= a.V1;
            if (!touch)
            {
                var way = (b.Low + b.High - a.Low - a.High) * 0.5;
                var normal = a.U.Cross(a.V);
                if (Divided(a, b, way, gap) || Divided(a, b, normal.Cross(a.U), gap) || Divided(a, b, normal.Cross(a.V), gap) || Divided(a, b, normal, gap))
                    return true;
            }
            // The larger quartered
            var (large, small) = a.Size >= b.Size ? (a, b) : (b, a);
            if (large.Depth >= MostDepth && large.SpansU <= 1 && large.SpansV <= 1)
                return false;
            foreach (var part in Parts(large))
                if (!Parted(part, small))
                    return false;
            return true;
        }

        private bool Divided(Piece a, Piece b, Vector3D way, double gap)
        {
            double size = way.Magnitude;
            if (!(size > 0))
                return false;
            way /= size;
            _work += a.Poles.Length + b.Poles.Length;
            double lowA = double.MaxValue, highA = double.MinValue, lowB = double.MaxValue, highB = double.MinValue;
            foreach (var p in a.Poles)
            {
                double at = p.Point.Dot(way);
                (lowA, highA) = (Math.Min(lowA, at), Math.Max(highA, at));
            }
            foreach (var p in b.Poles)
            {
                double at = p.Point.Dot(way);
                (lowB, highB) = (Math.Min(lowB, at), Math.Max(highB, at));
            }
            return lowB > highA + 4 * gap || lowA > highB + 4 * gap;
        }

        // Whether the pieces that cover a rectangle show that no point is passed twice in it. `finer`, a piece that reaches far
        // out of the rectangle is quartered first: two small pieces that meet at a corner have a large one either side
        private bool Over(Piece piece, double u0, double u1, double v0, double v1, bool finer, ref Fans fans)
        {
            if (piece.U0 >= u1 || piece.U1 <= u0 || piece.V0 >= v1 || piece.V1 <= v0)
                return true;
            bool within = piece.U0 >= u0 && piece.U1 <= u1 && piece.V0 >= v0 && piece.V1 <= v1;
            if (finer && !within && piece.Parts is null && (piece.U1 - piece.U0 > 2 * (u1 - u0) || piece.V1 - piece.V0 > 2 * (v1 - v0))
                && (piece.Depth < MostDepth || piece.SpansU > 1 || piece.SpansV > 1) && !Spent())
                Parts(piece);
            if (piece.Parts is { } parts && !(within && piece.Shown))
            {
                foreach (var part in parts)
                    if (!Over(part, u0, u1, v0, v1, finer, ref fans))
                        return false;
                return true;
            }
            _work += 2 * piece.Poles.Length;
            return fans.Take(piece);
        }

        private Piece[] Parts(Piece piece)
        {
            if (piece.Parts is { } made)
                return made;
            var parts = new List<Piece>(4);
            if (piece.SpansU > 1 || piece.SpansV > 1)
            {
                int hu = piece.SpansU / 2, hv = piece.SpansV / 2;
                foreach (var (su, nu) in hu > 0 ? [(piece.SpanU, hu), (piece.SpanU + hu, piece.SpansU - hu)] : new[] { (piece.SpanU, piece.SpansU) })
                    foreach (var (sv, nv) in hv > 0 ? [(piece.SpanV, hv), (piece.SpanV + hv, piece.SpansV - hv)] : new[] { (piece.SpanV, piece.SpansV) })
                        parts.Add(Block(su, nu, sv, nv, 0));
            }
            else
            {
                double um = 0.5 * (piece.U0 + piece.U1), vm = 0.5 * (piece.V0 + piece.V1);
                var (left, right) = HalvedU(piece.Poles);
                foreach (var (half, a, b) in new[] { (left, piece.U0, um), (right, um, piece.U1) })
                {
                    var (low, high) = HalvedV(half);
                    parts.Add(Measured(new Piece { Poles = low, U0 = a, U1 = b, V0 = piece.V0, V1 = vm, Depth = piece.Depth + 1 }));
                    parts.Add(Measured(new Piece { Poles = high, U0 = a, U1 = b, V0 = vm, V1 = piece.V1, Depth = piece.Depth + 1 }));
                }
            }
            return piece.Parts = [.. parts];
        }

        // A span's Bézier poles: the blossom of the surface at its ends, by de Boor's algorithm
        private Pole[,] Bezier(Piece piece)
        {
            var poles = (Pole[,])piece.Poles.Clone();
            var line = new Pole[_p + 1];
            for (int j = 0; j <= _q; j++)
            {
                for (int i = 0; i <= _p; i++)
                    line[i] = poles[i, j];
                var made = Blossomed(line, _u, _spansU[piece.SpanU], _p);
                for (int i = 0; i <= _p; i++)
                    poles[i, j] = made[i];
            }
            line = new Pole[_q + 1];
            for (int i = 0; i <= _p; i++)
            {
                for (int j = 0; j <= _q; j++)
                    line[j] = poles[i, j];
                var made = Blossomed(line, _v, _spansV[piece.SpanV], _q);
                for (int j = 0; j <= _q; j++)
                    poles[i, j] = made[j];
            }
            return poles;
        }

        private static Pole[] Blossomed(Pole[] line, double[] knots, int span, int degree)
        {
            double a = knots[span], b = knots[span + 1];
            var made = new Pole[degree + 1];
            var d = new Pole[degree + 1];
            for (int i = 0; i <= degree; i++)
            {
                line.CopyTo(d, 0);
                for (int r = 1; r <= degree; r++)
                    for (int j = degree; j >= r; j--)
                    {
                        int at = j + span - degree;
                        double t = r <= degree - i ? a : b;
                        d[j] = d[j - 1].To(d[j], (t - knots[at]) / (knots[at + degree - r + 1] - knots[at]));
                    }
                made[i] = d[degree];
            }
            return made;
        }

        private static (Pole[,], Pole[,]) HalvedU(Pole[,] poles)
        {
            int n = poles.GetLength(0) - 1, m = poles.GetLength(1);
            var left = new Pole[n + 1, m];
            var right = (Pole[,])poles.Clone();
            for (int j = 0; j < m; j++)
                for (int level = 0; level <= n; level++)
                {
                    left[level, j] = right[0, j];
                    for (int i = 0; i < n - level; i++)
                        right[i, j] = right[i, j].To(right[i + 1, j], 0.5);
                }
            return (left, right);
        }

        private static (Pole[,], Pole[,]) HalvedV(Pole[,] poles)
        {
            int n = poles.GetLength(0), m = poles.GetLength(1) - 1;
            var low = new Pole[n, m + 1];
            var high = (Pole[,])poles.Clone();
            for (int i = 0; i < n; i++)
                for (int level = 0; level <= m; level++)
                {
                    low[i, level] = high[i, 0];
                    for (int j = 0; j < m - level; j++)
                        high[i, j] = high[i, j].To(high[i, j + 1], 0.5);
                }
            return (low, high);
        }
    }
}
