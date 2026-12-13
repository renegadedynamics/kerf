using System.Collections.Immutable;
using System.Globalization;

namespace Kerf.Modeling;

// Which face a Tangent or Curvature end carries on, decided once for each run of its section (decision 89733). Each edge
// of the section is matched to the faces' own edges as whole runs: where an edge of a face runs along the section, within
// the hold distance, the face lies on one side of it, read off that edge exactly (decision 89731's convention); where the
// section runs inside a face, the face straddles it. Each run, a stretch along which the same faces lie the same ways, is
// then decided once, and every point of it asks only its run's face.
internal static partial class ControlledLoft
{
    /// <summary>How a face given to an end lies along a stretch of its section (decision 89733).</summary>
    private enum Lying : byte
    {
        /// <summary>Not on the section there.</summary>
        None,

        /// <summary>An edge of the face runs along the section, and the face lies across it, beyond: the loft carries it on.</summary>
        Beyond,

        /// <summary>The section runs inside the face, with no edge of it along the section there: it lies either side, so
        /// beyond too.</summary>
        Inside,

        /// <summary>An edge runs along the section and the face lies on the loft's own side of it: the loft runs on over it.</summary>
        Under,

        /// <summary>Edges of it run along the section either side within the hold distance: it lies within the tolerance of
        /// the section across its whole width (at most twice the tolerance wide), so is part of the section.</summary>
        Sliver,

        /// <summary>It carries on within the section's plane (a cap): passed over.</summary>
        Cap,

        /// <summary>An edge runs along the section, but the face's surface is singular there, so its side isn't told.</summary>
        Untold,
    }

    /// <summary>
    /// How a face lies at a point of an end's section, and whether, lying nowhere there, it has an edge running along the
    /// section between one and two hold distances away with the face beyond it (decision 89733's band).
    /// </summary>
    private readonly record struct Look(Lying Lying, bool Band);

    /// <summary>A run of an end's section: a stretch of one of its edges along which every face given lies the same way,
    /// from and to fractions of that edge the loft's way, and the face decided for it.</summary>
    private sealed class Stretch
    {
        public required int Piece { get; init; }
        public required double From { get; init; }
        public required double To { get; set; }
        public required Look[] Looks { get; init; }
        public Face Face { get; set; }
        public LoftRunFound How { get; set; }
        /// <summary>Other faces lying the same way as the one taken that agree with it at the run's points: compared again
        /// at each point asked (the only place two faces are compared point by point).</summary>
        public List<Face> Agreeing { get; } = [];
        /// <summary>The faces given passed over along it: under the loft, or slivers.</summary>
        public List<int> Passed { get; } = [];
    }

    /// <summary>An end's section's runs (one loop's), decided, and where a point of the section lies along them.</summary>
    private sealed class EndRuns
    {
        public required Section Section { get; init; }
        public required ImmutableArray<Face> Faces { get; init; }
        /// <summary>Each edge's runs, in order the loft's way.</summary>
        public required List<Stretch>[] Pieces { get; init; }
        /// <summary>Each edge's even points, for finding where a point lies along the section.</summary>
        public required Point3D[][] Points { get; init; }
        /// <summary>The one face every run takes, where no run has another agreeing: no point need be placed.</summary>
        public Face? Single { get; set; }

        private (int Piece, double T)? _cursor;

        /// <summary>The run a point of the section lies on (the nearest point of the section to it, by Newton's method from
        /// the last asked, else from the nearest even point), and the run next to it where p lies within
        /// <paramref name="reach"/> of their joint.</summary>
        public (Stretch Run, Stretch? Beside) At(Point3D p, double reach, Vector3D? tangent = null)
        {
            var (piece, t) = Locate(p);
            var edge = Section.Pieces[piece];
            var f = edge.T1 == edge.T0 ? 0 : Math.Clamp((t - edge.T0) / (edge.T1 - edge.T0), 0, 1);
            var runs = Pieces[piece];
            int i = runs.Count - 1;
            while (i > 0 && runs[i].From > f)
                i--;
            var run = runs[i];
            Stretch? beside = null;
            if (edge.At(Fraction(edge, run.From)).DistanceTo(p) <= reach)
                beside = Neighbor(piece, i, -1);
            else if (edge.At(Fraction(edge, run.To)).DistanceTo(p) <= reach)
                beside = Neighbor(piece, i, 1);
            // At a corner of the section, the run along the edge whose way the tangent asked runs
            if (beside is not null && beside.Piece != piece && tangent is { } asked)
            {
                var other = Section.Pieces[beside.Piece];
                var end = other.At(Fraction(other, beside.From)).DistanceTo(p) <= other.At(Fraction(other, beside.To)).DistanceTo(p) ? beside.From : beside.To;
                var way = asked.Normalized();
                if (Math.Abs(other.Tangent(Fraction(other, end)).Dot(way)) > Math.Abs(edge.Tangent(t).Dot(way)))
                    (run, beside) = (beside, run);
            }
            return (run, beside);
        }

        /// <summary>The runs a point picked on the section lies on (within <paramref name="near"/> of the section): the one
        /// whose stretch holds its foot, and any whose end lies within <paramref name="holds"/> of the foot (a point at a
        /// joint, or at a corner of the section, lies on the runs either side); none off the section.</summary>
        public List<Stretch> On(Point3D p, double near, double holds)
        {
            var (piece, t) = Locate(p);
            var edge = Section.Pieces[piece];
            var foot = edge.At(t);
            if (!(foot.DistanceTo(p) <= near))
                return [];
            var f = edge.T1 == edge.T0 ? 0 : Math.Clamp((t - edge.T0) / (edge.T1 - edge.T0), 0, 1);
            var runs = Pieces[piece];
            var on = new List<Stretch>();
            foreach (var run in runs)
                if (f >= run.From && f <= run.To || edge.At(Fraction(edge, run.From)).DistanceTo(foot) <= holds || edge.At(Fraction(edge, run.To)).DistanceTo(foot) <= holds)
                    on.Add(run);
            if (edge.At(edge.T0).DistanceTo(foot) <= holds && Neighbor(piece, 0, -1) is { } before && !on.Contains(before))
                on.Add(before);
            if (edge.At(edge.T1).DistanceTo(foot) <= holds && Neighbor(piece, runs.Count - 1, 1) is { } after && !on.Contains(after))
                on.Add(after);
            return on;
        }

        private Stretch? Neighbor(int piece, int i, int way)
        {
            var n = Pieces.Length;
            if (way < 0)
            {
                if (i > 0)
                    return Pieces[piece][i - 1];
                if (piece > 0 || !Section.Open)
                    return Pieces[(piece + n - 1) % n][^1];
                return null;
            }
            if (i + 1 < Pieces[piece].Count)
                return Pieces[piece][i + 1];
            if (piece + 1 < n || !Section.Open)
                return Pieces[(piece + 1) % n][0];
            return null;
        }

        /// <summary>The edge of the section nearest p and its parameter there.</summary>
        public (int Piece, double T) Locate(Point3D p)
        {
            var near = 1e-5 * Math.Max(1, Section.Size);
            if (_cursor is { } c)
            {
                var edge = Section.Pieces[c.Piece];
                var (t, d, _) = OnPiece(edge, c.T, p);
                // Taken where p lies on this edge, not on the next one past its corner: nearer the edge than a
                // thousandth of its way to either end (a point on the next edge lies as far from this one as from
                // the corner)
                var ends = Math.Min(p.DistanceTo(edge.At(edge.T0)), p.DistanceTo(edge.At(edge.T1)));
                if (d <= near && (d <= 1e-3 * ends || d <= 1e-12 * Math.Max(1, Section.Size)))
                {
                    _cursor = (c.Piece, t);
                    return (c.Piece, t);
                }
            }
            var (best, bestPiece, bestT) = (double.PositiveInfinity, 0, 0.0);
            for (int i = 0; i < Points.Length; i++)
            {
                var points = Points[i];
                var (k, nearest) = (0, double.PositiveInfinity);
                for (int j = 0; j < points.Length; j++)
                    if (points[j].DistanceTo(p) is var d && d < nearest)
                        (k, nearest) = (j, d);
                if (nearest > best + Spacing(i))
                    continue;
                var edge = Section.Pieces[i];
                var (t, distance, _) = OnPiece(edge, Fraction(edge, k / (double)(points.Length - 1)), p);
                if (distance < best)
                    (best, bestPiece, bestT) = (distance, i, t);
            }
            _cursor = (bestPiece, bestT);
            return (bestPiece, bestT);
        }

        private double Spacing(int i)
        {
            var points = Points[i];
            var most = 0.0;
            for (int j = 0; j + 1 < points.Length; j++)
                most = Math.Max(most, points[j].DistanceTo(points[j + 1]));
            return most;
        }
    }

    /// <summary>An edge's parameter at a fraction of it, the loft's way.</summary>
    private static double Fraction(Piece piece, double f) => piece.T0 + f * (piece.T1 - piece.T0);

    /// <summary>The nearest point of an edge of the section to p by Newton's method from t, kept within the edge: its
    /// parameter, how far p is from it, and whether it stopped at the edge's end.</summary>
    private static (double T, double Distance, bool End) OnPiece(Piece piece, double t, Point3D p)
    {
        var (lo, hi) = (Math.Min(piece.T0, piece.T1), Math.Max(piece.T0, piece.T1));
        t = Math.Clamp(t, lo, hi);
        for (int i = 0; i < 30; i++)
        {
            var d = piece.Curve.Derivatives(t, 2);
            var r = d.Point - p;
            var slope = d.SecondDerivative.Dot(r) + d.FirstDerivative.Dot(d.FirstDerivative);
            if (!(slope > 0))
                break;
            var next = Math.Clamp(t - d.FirstDerivative.Dot(r) / slope, lo, hi);
            var step = Math.Abs(next - t);
            t = next;
            if (step <= 1e-15 * Math.Max(1, Math.Abs(t)) + 1e-15 * (hi - lo))
                break;
        }
        var end = (t <= lo || t >= hi) && Math.Abs(piece.T1 - piece.T0) > 0;
        return (t, piece.At(t).DistanceTo(p), end);
    }

    /// <summary>
    /// How each face given lies at p of an end's section, its tangent there t (decision 89733). Each boundary edge of a face
    /// (not a seam's) that runs along the section (within 26°) within two hold distances of p is read: within one, the
    /// face lies beyond the section or under the loft, by the direction into the face across that edge (its normal, as its
    /// orientation has it, across the edge's tangent as the face walks it; decision 89731's convention), a face with such
    /// edges both ways a sliver; between one and two, beyond, it is the band. A face with no such edge within one hold
    /// distance that holds p inside its boundary straddles the section. A face carrying on within the section's plane is a
    /// cap; one whose surface is singular at its edge, untold.
    /// </summary>
    private static Look[] Looks(Section section, ImmutableArray<Face> faces, Point3D p, Vector3D t, FaceCache cache, double holds)
    {
        var looks = new Look[faces.Length];
        for (int i = 0; i < faces.Length; i++)
        {
            var face = faces[i];
            if (cache.Outside(face, p) > 2 * holds)
                continue;
            bool beyond = false, under = false, cap = false, untold = false, band = false;
            foreach (var (side, distance, at) in cache.Along(face, p, t, 2 * holds))
            {
                var lie = EdgeLie(section, face, side, at, t, cache);
                if (distance <= holds)
                {
                    beyond |= lie == Lying.Beyond;
                    under |= lie == Lying.Under;
                    cap |= lie == Lying.Cap;
                    untold |= lie == Lying.Untold;
                }
                else
                    band |= lie == Lying.Beyond;
            }
            var lying = beyond && under ? Lying.Sliver : beyond ? Lying.Beyond : under ? Lying.Under : cap ? Lying.Cap : untold ? Lying.Untold : Lying.None;
            if (lying == Lying.None && !PastBox(face, p, cache, holds))
            {
                var (n, gap, _, beside) = Quietly(face, p, cache, holds);
                if (gap <= holds && beside == 0)
                {
                    var a = n.Cross(t);
                    // Square to the section's tangent (a face met at the section's corner) or within its plane, it doesn't
                    // carry on across it
                    lying = !(a.Magnitude >= 1e-9) || !(Math.Abs(a.Normalized().Dot(section.Normal)) >= 1e-3) ? Lying.Cap : Lying.Inside;
                }
            }
            looks[i] = new(lying, band && lying == Lying.None);
        }
        return looks;
    }

    /// <summary>
    /// Whether p's foot on a face's surface, within the hold distance of p, lies past the face's parameter box (so the face
    /// doesn't hold p inside its boundary), found by Newton's method from where the face was last found quietly, leaving
    /// the cache as it was but for that start. False where it can't be told so cheaply: no start, no convergence, a foot
    /// further off, inside the box, or a plane. Asked before projecting a point onto a face it most likely misses (the
    /// bisections for the runs' changes, beside a joint, ask many).
    /// </summary>
    private static bool PastBox(Face face, Point3D p, FaceCache cache, double holds)
    {
        var surface = cache.Surface(face);
        if (surface.TryGetPlane(out _) || !cache.Seeds.TryGetValue(face, out var seed))
            return false;
        var (u, v) = seed;
        var (ub, vb) = cache.UvBounds(face);
        var converged = false;
        for (int iteration = 0; iteration < 12 && !converged; iteration++)
        {
            var d = surface.Derivatives(u, v, 1);
            var r = p - d.Point;
            var (a, b, c) = (d.DerivativeU.Dot(d.DerivativeU), d.DerivativeU.Dot(d.DerivativeV), d.DerivativeV.Dot(d.DerivativeV));
            var det = a * c - b * b;
            if (!(Math.Abs(det) > 0))
                return false;
            var (ru, rv) = (d.DerivativeU.Dot(r), d.DerivativeV.Dot(r));
            var (du, dv) = ((c * ru - b * rv) / det, (a * rv - b * ru) / det);
            (u, v) = (u + du, v + dv);
            converged = Math.Abs(du) <= 1e-14 * Math.Max(1, ub.Length) && Math.Abs(dv) <= 1e-14 * Math.Max(1, vb.Length);
        }
        if (!converged || !(surface.Evaluate(u, v).DistanceTo(p) <= holds))
            return false;
        var (wu, wv) = cache.Wrapped(face, (u, v));
        const double slack = 1e-9;
        var past = wu < ub.Minimum - slack * ub.Length || wu > ub.Maximum + slack * ub.Length || wv < vb.Minimum - slack * vb.Length || wv > vb.Maximum + slack * vb.Length;
        if (past)
            cache.Seeds[face] = (u, v);
        return past;
    }

    /// <summary>Which side of the section a face lies by its edge along it, at the edge's parameter t (decision 89731's
    /// convention, exact): beyond, under the loft, a cap, or untold where its surface is singular there.</summary>
    private static Lying EdgeLie(Section section, Face face, Bounded.Side side, double t, Vector3D tangent, FaceCache cache)
    {
        if (cache.OnEdge(face, side, t) is not { } uv)
            return Lying.Untold;
        var d = cache.Surface(face).Derivatives(uv.U, uv.V, 1);
        var (su, sv) = (d.DerivativeU, d.DerivativeV);
        var raw = su.Cross(sv);
        if (!(raw.Magnitude > 1e-12 * su.Magnitude * sv.Magnitude))
            return Lying.Untold;
        var n = (face.Orientation == Orientation.Reversed ? -raw : raw).Normalized();
        var a = n.Cross(tangent);
        if (!(a.Magnitude >= 1e-9))
            return Lying.Untold;
        a = a.Normalized();
        if (!(Math.Abs(a.Dot(section.Normal)) >= 1e-3))
            return Lying.Cap;
        if (section.Side == 0)
            return Lying.Beyond;
        var toward = a.Dot(section.Side * section.Normal) >= 0 ? a : -a;
        var walked = side.Curve.Tangent(t);
        var into = n.Cross(side.Reversed ? -walked : walked).Dot(toward);
        return into > 0 ? Lying.Under : into < 0 ? Lying.Beyond : Lying.Untold;
    }

    private static bool Alike(Look[] a, Look[] b)
    {
        for (int i = 0; i < a.Length; i++)
            if (a[i] != b[i])
                return false;
        return true;
    }

    // Even points along each edge of the section, between which the faces' lying is read (and either side of each of the
    // faces' corners on the section)
    private const int RunPoints = 64;

    // How many points of a run two faces lying the same way along it are compared at
    private const int RunCompared = 9;

    /// <summary>
    /// An end's runs (decision 89733), decided: along each edge of the section, the faces' lying at the middle of each gap
    /// between <see cref="RunPoints"/> even points and the faces' corners on it, a change between two found by bisection to
    /// a thousandth of the hold distance (snapped to a corner within the hold distance); each run, a stretch alike, then
    /// decided once (<see cref="Decided"/>).
    /// </summary>
    private static EndRuns RunsOf(Section section, ImmutableArray<Face> faces, FaceCache cache)
    {
        var holds = 1e-6 * Math.Max(1, section.Size);
        var count = section.Pieces.Count;
        var lists = new List<Stretch>[count];
        var points = new Point3D[count][];
        // The faces' corners, once
        var corners = new List<Point3D>();
        var seen = new HashSet<Shape>(ShapeComparer.Same);
        foreach (var face in faces)
            foreach (var vertex in ((Shape)face).Vertices())
                if (seen.Add(vertex))
                    corners.Add(vertex.Point);
        for (int i = 0; i < count; i++)
        {
            var piece = section.Pieces[i];
            var even = Enumerable.Range(0, RunPoints + 1).Select(k => k / (double)RunPoints).ToList();
            points[i] = [.. even.Select(f => piece.At(Fraction(piece, f)))];
            // The corners on this edge, as fractions of it
            var spacing = 0.0;
            for (int k = 0; k < RunPoints; k++)
                spacing = Math.Max(spacing, points[i][k].DistanceTo(points[i][k + 1]));
            var at = new List<double>();
            foreach (var c in corners)
            {
                var (k, nearest) = (0, double.PositiveInfinity);
                for (int j = 0; j <= RunPoints; j++)
                    if (points[i][j].DistanceTo(c) is var d && d < nearest)
                        (k, nearest) = (j, d);
                if (nearest > spacing + holds)
                    continue;
                var (t, distance, _) = OnPiece(piece, Fraction(piece, even[k]), c);
                var f = (t - piece.T0) / (piece.T1 - piece.T0);
                if (distance <= holds && f > 1e-12 && f < 1 - 1e-12)
                    at.Add(f);
            }
            // Where a face's boundary edge comes within two hold distances of this edge between the even points with no
            // corner on it (a feature narrower than their spacing, its edge touching the section smoothly: review 13's
            // S1), its nearest approach is looked at itself, between two breaks either side of it
            List<double>? touches = null;
            var (lo, hi) = (points[i][0], points[i][0]);
            foreach (var q in points[i])
                (lo, hi) = (new Point3D(Math.Min(lo.X, q.X), Math.Min(lo.Y, q.Y), Math.Min(lo.Z, q.Z)), new Point3D(Math.Max(hi.X, q.X), Math.Max(hi.Y, q.Y), Math.Max(hi.Z, q.Z)));
            var sides = new HashSet<Shape>(ShapeComparer.Same);
            foreach (var face in faces)
                foreach (var side in cache.Rim(face))
                    if (sides.Add(side.Curve.Edge))
                        Approaches(piece, points[i], lo, hi, spacing, side, holds, ref touches);
            var length = 0.0;
            for (int k = 0; k < RunPoints; k++)
                length += points[i][k].DistanceTo(points[i][k + 1]);
            var aside = Math.Max(1e-10, 1e-3 * holds / Math.Max(length, double.Epsilon));
            if (touches is not null)
                foreach (var f in touches)
                    if (f - aside > 1e-12 && f + aside < 1 - 1e-12 && !at.Any(c => Math.Abs(c - f) * length <= 2 * holds))
                    {
                        at.Add(f - aside);
                        at.Add(f + aside);
                    }
            var breaks = even.Concat(at).Order().ToList();
            var distinct = new List<double> { breaks[0] };
            foreach (var b in breaks.Skip(1))
                if (b - distinct[^1] > 1e-12)
                    distinct.Add(b);
            Look[] LookAt(double f)
            {
                var t = Fraction(piece, f);
                return Looks(section, faces, piece.At(t), piece.Tangent(t), cache, holds);
            }
            var runs = new List<Stretch>();
            var (lastMiddle, last) = (0.0, (Look[]?)null);
            for (int k = 0; k + 1 < distinct.Count; k++)
            {
                var middle = (distinct[k] + distinct[k + 1]) / 2;
                var looks = LookAt(middle);
                if (last is null)
                    runs.Add(new Stretch { Piece = i, From = 0, To = 1, Looks = looks });
                else if (!Alike(last, looks))
                    // Every change between the last middle and this one, by bisection
                    Changes(lastMiddle, last, middle, looks, 0);
                (lastMiddle, last) = (middle, looks);
            }
            // A stretch shorter than a hundredth of the hold distance (where two faces' edges overlap at their joint, each
            // read past the other's corner) is no run: folded into its neighbor, and runs alike then joined
            for (int k = 0; k < runs.Count && runs.Count > 1; k++)
                if (piece.At(Fraction(piece, runs[k].From)).DistanceTo(piece.At(Fraction(piece, runs[k].To))) < 1e-2 * holds)
                {
                    if (k > 0)
                        runs[k - 1].To = runs[k].To;
                    else
                        runs[1] = new Stretch { Piece = i, From = runs[0].From, To = runs[1].To, Looks = runs[1].Looks };
                    runs.RemoveAt(k--);
                }
            for (int k = 1; k < runs.Count; k++)
                if (Alike(runs[k - 1].Looks, runs[k].Looks))
                {
                    runs[k - 1].To = runs[k].To;
                    runs.RemoveAt(k--);
                }
            lists[i] = runs;

            void Changes(double lo, Look[] a, double hi, Look[] b, int depth)
            {
                var (l, h, at2) = (lo, hi, b);
                for (int step = 0; step < 60 && piece.At(Fraction(piece, l)).DistanceTo(piece.At(Fraction(piece, h))) > 1e-3 * holds; step++)
                {
                    var m = (l + h) / 2;
                    var here = LookAt(m);
                    if (Alike(here, a))
                        l = m;
                    else
                        (h, at2) = (m, here);
                }
                var x = (l + h) / 2;
                // A corner of the faces within the hold distance is where the change is
                foreach (var c in at)
                    if (c > lo && c < hi && piece.At(Fraction(piece, c)).DistanceTo(piece.At(Fraction(piece, x))) <= holds)
                    {
                        x = c;
                        break;
                    }
                x = Math.Max(x, runs[^1].From);
                runs[^1].To = x;
                runs.Add(new Stretch { Piece = i, From = x, To = 1, Looks = at2 });
                // Something narrower than the gap between the two middles lay between them
                if (!Alike(at2, b) && depth < 8)
                    Changes(h, at2, hi, b, depth + 1);
            }
        }
        var made = new EndRuns { Section = section, Faces = faces, Pieces = lists, Points = points };
        Decided(made, cache, holds);
        return made;
    }

    /// <summary>
    /// Where a face's boundary edge comes within two hold distances of an edge of the section other than along it or at a
    /// corner (review 13's S1), as fractions of the section's edge: the edge's 65 points are each placed on the section's
    /// edge; a group of them within two hold distances spanning less than two of the even points' gaps gives its nearest;
    /// between two further off, where the edge could dip that near (their nearer distance, less half the chord and the
    /// edge's sagitta), the nearest approach between them is found by golden-section search.
    /// </summary>
    private static void Approaches(Piece piece, Point3D[] even, Point3D lo, Point3D hi, double spacing, Bounded.Side side, double holds, ref List<double>? found)
    {
        var points = side.Points;
        var reach = spacing + side.Sagitta + 2 * holds;
        var inBox = false;
        foreach (var q in points)
            if (q.X >= lo.X - reach && q.X <= hi.X + reach && q.Y >= lo.Y - reach && q.Y <= hi.Y + reach && q.Z >= lo.Z - reach && q.Z <= hi.Z + reach)
            {
                inBox = true;
                break;
            }
        if (!inBox)
            return;
        var n = points.Length;
        Span<double> d = stackalloc double[n];
        Span<double> foot = stackalloc double[n];
        for (int k = 0; k < n; k++)
        {
            var (j, nearest) = (0, double.PositiveInfinity);
            for (int m = 0; m < even.Length; m++)
                if (even[m].DistanceSquaredTo(points[k]) is var e && e < nearest)
                    (j, nearest) = (m, e);
            var (t, distance, _) = OnPiece(piece, Fraction(piece, j / (double)(even.Length - 1)), points[k]);
            (d[k], foot[k]) = (distance, t);
        }
        var near = 2 * holds;
        var gap = 2.0 / (even.Length - 1);
        double FractionOf(double t) => piece.T1 == piece.T0 ? 0 : (t - piece.T0) / (piece.T1 - piece.T0);
        // Groups of points near the section
        for (int k = 0; k < n;)
        {
            if (!(d[k] <= near))
            {
                k++;
                continue;
            }
            var first = k;
            var best = k;
            while (k + 1 < n && d[k + 1] <= near)
                if (d[++k] < d[best])
                    best = k;
            if (Math.Abs(FractionOf(foot[k]) - FractionOf(foot[first])) < gap)
                (found ??= []).Add(Math.Clamp(FractionOf(foot[best]), 0, 1));
            k++;
        }
        // Dips between two points further off
        for (int k = 0; k + 1 < n; k++)
        {
            var nearer = Math.Min(d[k], d[k + 1]);
            if (nearer <= near || nearer - (points[k].DistanceTo(points[k + 1]) / 2 + side.Sagitta) > near)
                continue;
            var (a, b) = (side.Ts[k], side.Ts[k + 1]);
            var start = d[k] <= d[k + 1] ? foot[k] : foot[k + 1];
            (double Distance, double T) At(double s)
            {
                var (t, distance, _) = OnPiece(piece, start, side.Curve.Evaluate(s));
                return (distance, t);
            }
            const double golden = 0.6180339887498949;
            var (x1, x2) = (b - golden * (b - a), a + golden * (b - a));
            var (f1, f2) = (At(x1), At(x2));
            for (int step = 0; step < 80 && side.Curve.Evaluate(a).DistanceTo(side.Curve.Evaluate(b)) > 1e-2 * holds; step++)
                if (f1.Distance <= f2.Distance)
                {
                    (b, x2, f2) = (x2, x1, f1);
                    x1 = b - golden * (b - a);
                    f1 = At(x1);
                }
                else
                {
                    (a, x1, f1) = (x1, x2, f2);
                    x2 = a + golden * (b - a);
                    f2 = At(x2);
                }
            var lowest = f1.Distance <= f2.Distance ? f1 : f2;
            if (lowest.Distance <= near)
                (found ??= []).Add(Math.Clamp(FractionOf(lowest.T), 0, 1));
        }
    }

    /// <summary>
    /// Each run of an end decided once (decision 89733): a face picked for it, else the first face beyond the section
    /// (by an edge, or straddling it), the others beyond compared with it at <see cref="RunCompared"/> points and refused
    /// where any disagrees (<see cref="ModelingDiagnostics.LoftFacesDisagree"/>, naming them and how to pick one); else
    /// the first under the loft, followed with a warning; else a sliver, followed with a warning; faces under the loft and
    /// slivers passed over, each with a warning, where a face beyond is taken. A face with an edge along the section
    /// between one and two hold distances away, lying beyond it and nowhere else there, that disagrees with the face taken
    /// refuses the run too (the band): the section lies at the tolerance's own edge from it, where whether it holds the
    /// section is decided by rounding.
    /// </summary>
    private static void Decided(EndRuns runs, FaceCache cache, double holds)
    {
        var (section, faces) = (runs.Section, runs.Faces);
        var picks = cache.PicksOf(section.Index);
        // Each pick with a point, placed on the runs it lies on: of those (two at a joint or a corner of the section), the
        // ones its face holds, else the first, where it is refused (review 13's N3: placed on both, it was refused for the
        // one its face doesn't hold)
        Dictionary<Stretch, List<FaceCache.Picking>>? placed = null;
        // Those whose face holds none of the runs their point lies on, with those runs, so the refusal names the faces
        // holding the section there on each of them (review 14's N2: at a corner it named only the first run's)
        Dictionary<FaceCache.Picking, List<Stretch>>? off = null;
        foreach (var picking in picks)
            if (picking.Pick.At is { } point)
            {
                var on = runs.On(point, 1e-3 * Math.Max(1, section.Size), holds);
                if (on.Count == 0)
                    continue;
                var held = on.Where(r => r.Looks[picking.Index].Lying is not (Lying.None or Lying.Cap)).ToList();
                if (held.Count == 0)
                    (off ??= new(ReferenceEqualityComparer.Instance))[picking] = on;
                foreach (var r in held.Count > 0 ? held : [on[0]])
                {
                    placed ??= new(ReferenceEqualityComparer.Instance);
                    if (!placed.TryGetValue(r, out var list))
                        placed[r] = list = [];
                    list.Add(picking);
                }
            }
        Face? single = null;
        var alone = true;
        for (int i = 0; i < runs.Pieces.Length; i++)
        {
            var piece = section.Pieces[i];
            foreach (var run in runs.Pieces[i])
            {
                var middle = piece.At(Fraction(piece, (run.From + run.To) / 2));
                List<int> Of(params Lying[] lying) => [.. Enumerable.Range(0, faces.Length).Where(k => lying.Contains(run.Looks[k].Lying))];
                // Those found by an edge first: where they agree with one straddling the section any is right, and at a
                // joint across the section the one straddling holds the section only within the hold distance past it
                List<int> beyond = [.. Of(Lying.Beyond), .. Of(Lying.Inside)];
                var under = Of(Lying.Under);
                var slivers = Of(Lying.Sliver);
                var untold = Of(Lying.Untold);
                var holding = Of(Lying.Beyond, Lying.Inside, Lying.Under, Lying.Sliver, Lying.Untold);
                // A pick placed on this run, else one given for its face wherever it holds the section
                int? picked = null;
                if (placed?.GetValueOrDefault(run) is { } here)
                {
                    foreach (var picking in here)
                    {
                        picking.Used = true;
                        if (!holding.Contains(picking.Index))
                        {
                            var point = picking.Pick.At!.Value;
                            List<int> there = off?.GetValueOrDefault(picking) is { Count: > 1 } meeting
                                ? [.. Enumerable.Range(0, faces.Length).Where(k => meeting.Any(r => r.Looks[k].Lying is not (Lying.None or Lying.Cap)))]
                                : holding;
                            throw Refusal(ModelingDiagnostics.LoftFaceOffSection, string.Create(CultureInfo.InvariantCulture,
                                $"Face {picking.Index + 1} of those given to section {section.Index + 1}'s end is picked at ({point.X:G6}, {point.Y:G6}, {point.Z:G6}), but doesn't hold the section there: {Holding(faces, there)}."),
                                [("section", section.Index), ("face", picking.Index), ("pick", picking.Place), ("x", point.X), ("y", point.Y), ("z", point.Z)], [section.Given, (Shape)faces[picking.Index]]);
                        }
                    }
                    // Two picks on one run naming different faces: a run is carried on as one face, so one would be
                    // ignored (review 13's M2)
                    if (here.FirstOrDefault(other => !SameFace(faces[other.Index], faces[here[0].Index])) is { } second)
                        throw Conflicting(runs, run, here[0], second, false);
                    picked = here[0].Index;
                    // Picks with no point of other faces holding the run are overruled here; those of the same face agree
                    // with it, so are used (review 14's S1: neither, they were refused as holding none of the section)
                    foreach (var picking in picks)
                        if (picking.Pick.At is null && holding.Contains(picking.Index))
                        {
                            if (SameFace(faces[picking.Index], faces[here[0].Index]))
                                picking.Used = true;
                            else
                                picking.Overruled ??= here[0];
                        }
                }
                else
                {
                    FaceCache.Picking? first = null;
                    foreach (var picking in picks)
                        if (picking.Pick.At is null && holding.Contains(picking.Index))
                        {
                            if (first is null)
                            {
                                first = picking;
                                picking.Used = true;
                                picked = picking.Index;
                            }
                            else if (SameFace(faces[picking.Index], faces[first.Index]))
                                picking.Used = true; // the same face picked again agrees with the first (review 14's S1)
                            else
                            {
                                // Two picks with no point whose faces both hold the run, beyond a joint across it (where
                                // each holds the section only within the hold distance past the other): one would be ignored
                                if (Together(runs, run, first.Index, picking.Index) > 4 * holds)
                                    throw Conflicting(runs, run, first, picking, true);
                                picking.Overruled ??= first;
                            }
                        }
                }
                int taken;
                if (picked is { } p0)
                {
                    taken = p0;
                    run.How = LoftRunFound.Picked;
                }
                else if (untold.Count > 0 && holding.Count > untold.Count)
                    throw Refusal(ModelingDiagnostics.LoftFaceUnderLoft, string.Create(CultureInfo.InvariantCulture,
                        $"Along section {section.Index + 1}'s edge near ({middle.X:G6}, {middle.Y:G6}, {middle.Z:G6}) face {untold[0] + 1} of those given runs along it, but its surface is singular there, so its side of the section can't be told, and others hold the section there too: {Leaves(section)} Give only the faces beyond the section there, pick one, or add a section that sets the loft's way."),
                        [("section", section.Index), ("x", middle.X), ("y", middle.Y), ("z", middle.Z)], [section.Given, .. faces.Select(f => (Shape)f)]);
                else if (beyond.Count > 0)
                {
                    taken = beyond[0];
                    run.How = run.Looks[taken].Lying == Lying.Inside ? LoftRunFound.Inside : LoftRunFound.Edge;
                    Compare(runs, run, taken, beyond, "beyond the section", cache, holds);
                }
                else if (under.Count > 0)
                {
                    taken = under[0];
                    run.How = LoftRunFound.UnderLoft;
                    Compare(runs, run, taken, under, "under the loft, on its own side of the section", cache, holds);
                    cache.FollowedUnder(section, faces, faces[taken]);
                }
                else if (slivers.Count > 0)
                {
                    taken = slivers[0];
                    run.How = LoftRunFound.Sliver;
                    Compare(runs, run, taken, slivers, "within the tolerance of the section across their whole width", cache, holds);
                }
                else if (untold.Count > 0)
                {
                    taken = untold[0];
                    run.How = LoftRunFound.Edge;
                    cache.TakenUntold(section, faces, faces[taken], middle);
                }
                else if (Enumerable.Range(0, faces.Length).Any(k => run.Looks[k].Lying == Lying.Cap))
                    throw Refusal(ModelingDiagnostics.LoftFaceInSection,
                        $"The faces section {section.Index + 1} should be tangent to carry on across it within its own plane, so the loft would leave it sideways.",
                        [("section", section.Index)], [section.Given, .. faces.Select(f => (Shape)f)]);
                else
                {
                    var nearest = faces.Min(f => Quietly(f, middle, cache, holds).Gap);
                    throw Refusal(ModelingDiagnostics.LoftFaceOffSection, string.Create(CultureInfo.InvariantCulture,
                        $"Section {section.Index + 1} isn't on the faces it should be tangent to: near ({middle.X:G6}, {middle.Y:G6}, {middle.Z:G6}) it is {nearest:G3} mm from the nearest."),
                        [("section", section.Index), ("distance", nearest)], [section.Given, .. faces.Select(f => (Shape)f)]);
                }
                run.Face = faces[taken];
                // Passed over: faces under the loft, and slivers, where another is taken
                foreach (var k in holding)
                {
                    if (k == taken || SameFace(faces[k], faces[taken]))
                        continue;
                    if (run.Looks[k].Lying == Lying.Under && run.How != LoftRunFound.UnderLoft)
                    {
                        run.Passed.Add(k);
                        cache.PassedUnder(section, faces, faces[k]);
                    }
                    else if (run.Looks[k].Lying == Lying.Sliver)
                    {
                        run.Passed.Add(k);
                        cache.PassedSliver(section, faces, faces[k]);
                    }
                }
                if (run.How == LoftRunFound.Sliver)
                    cache.FollowedSliver(section, faces, faces[taken]);
                // The band: a face beyond with an edge along the section just past the hold distance that disagrees
                var band = Enumerable.Range(0, faces.Length).Where(k => run.Looks[k].Band && !SameFace(faces[k], faces[taken])).ToList();
                if (band.Count > 0 && run.How != LoftRunFound.Picked)
                    Compare(runs, run, taken, [taken, .. band], null, cache, holds);
                if (single is null)
                    single = run.Face;
                else if (!SameFace(single.Value, run.Face))
                    alone = false;
                if (run.Agreeing.Count > 0)
                    alone = false;
            }
        }
        runs.Single = alone ? single : null;
    }

    /// <summary>How far along the section two faces both hold it, about a run where both do: the chord across the runs
    /// alike either side of it along its edge in which both hold it.</summary>
    private static double Together(EndRuns runs, Stretch run, int a, int b)
    {
        static bool Holds(Look look) => look.Lying is not (Lying.None or Lying.Cap);
        var list = runs.Pieces[run.Piece];
        var i = list.IndexOf(run);
        var (first, last) = (i, i);
        while (first > 0 && Holds(list[first - 1].Looks[a]) && Holds(list[first - 1].Looks[b]))
            first--;
        while (last + 1 < list.Count && Holds(list[last + 1].Looks[a]) && Holds(list[last + 1].Looks[b]))
            last++;
        var piece = runs.Section.Pieces[run.Piece];
        // Reaching the edge's end, they hold the section on past it as far as is known
        if (first == 0 && last + 1 == list.Count)
            return double.PositiveInfinity;
        return piece.At(Fraction(piece, list[first].From)).DistanceTo(piece.At(Fraction(piece, list[last].To)));
    }

    /// <summary>The refusal of two picks of an end placed on one run that name different faces (review 13's M2, S2): a run
    /// is carried on as one face, so one pick would be ignored.</summary>
    private static ModelingException Conflicting(EndRuns runs, Stretch run, FaceCache.Picking one, FaceCache.Picking other, bool wherever)
    {
        var (section, faces) = (runs.Section, runs.Faces);
        var piece = section.Pieces[run.Piece];
        var (start, end) = (piece.At(Fraction(piece, run.From)), piece.At(Fraction(piece, run.To)));
        string Said(FaceCache.Picking p) => p.Pick.At is { } at
            ? string.Create(CultureInfo.InvariantCulture, $"pick {p.Place + 1}, of face {p.Index + 1} at ({at.X:G6}, {at.Y:G6}, {at.Z:G6})")
            : $"pick {p.Place + 1}, of face {p.Index + 1} wherever it holds the section";
        return Refusal(ModelingDiagnostics.LoftOptionsConflict, string.Create(CultureInfo.InvariantCulture,
            $"Section {section.Index + 1}'s end has two picks on one run of its section, along its edge {run.Piece + 1} from ({start.X:G6}, {start.Y:G6}, {start.Z:G6}) to ({end.X:G6}, {end.Y:G6}, {end.Z:G6}), that name different faces: {Said(one)}, and {Said(other)}. {(wherever ? "Both faces hold the whole run. " : "")}A run, a part of an edge along which the same faces lie the same ways, carries one face on, so one pick would be ignored: pick only one face for this run."),
            [("section", section.Index), ("face", one.Index), ("other", other.Index), ("pick", one.Place), ("other-pick", other.Place)],
            [section.Given, (Shape)faces[one.Index], (Shape)faces[other.Index]]);
    }

    private static string Holding(ImmutableArray<Face> faces, List<int> holding) =>
        holding.Count == 0 ? "no face given holds it there" : $"face{(holding.Count > 1 ? "s" : "")} {string.Join(", ", holding.Select(k => k + 1))} hold{(holding.Count > 1 ? "" : "s")} it there";

    /// <summary>
    /// The face taken on a run against each other of <paramref name="others"/> (those lying the same way, or, with
    /// <paramref name="way"/> null, those of the band) at <see cref="RunCompared"/> points across it: their normals, and
    /// for a Curvature end their bending across the section. Past the end's tolerance anywhere, the loft is refused,
    /// <see cref="ModelingDiagnostics.LoftFacesDisagree"/>, saying how to pick a face for the run; agreeing ones (not of the
    /// band) are kept, to be compared again at each point asked.
    /// </summary>
    private static void Compare(EndRuns runs, Stretch run, int taken, List<int> others, string? way, FaceCache cache, double holds)
    {
        var (section, faces) = (runs.Section, runs.Faces);
        var piece = section.Pieces[run.Piece];
        List<(int Face, double Angle, double Bending, Point3D At)>? off = null;
        foreach (var k in others)
        {
            if (k == taken || SameFace(faces[k], faces[taken]) || (way is not null && run.Agreeing.Any(f => SameFace(f, faces[k]))))
                continue;
            // Two faces that both hold the section only over a stretch of four hold distances or less meet at a joint
            // across it (each holds the section within the hold distance past the joint), or at its corner: not compared
            if (way is not null && Together(runs, run, taken, k) <= 4 * holds)
                continue;
            var (angle, bending, at) = (0.0, 0.0, piece.At(Fraction(piece, (run.From + run.To) / 2)));
            for (int m = 0; m < RunCompared; m++)
            {
                var t = Fraction(piece, run.From + (run.To - run.From) * (m + 0.5) / RunCompared);
                var p = piece.At(t);
                var (a, b) = Differ(section, faces[taken], faces[k], p, piece.Tangent(t), cache, holds);
                if (a > angle || b > bending)
                    at = p;
                (angle, bending) = (Math.Max(angle, a), Math.Max(bending, b));
            }
            if (angle > AngularTolerance || section.Bending && bending > CurvatureTolerance)
                (off ??= []).Add((k, angle, bending, at));
            else if (way is not null)
                run.Agreeing.Add(faces[k]);
        }
        if (off is null)
            return;
        var start = piece.At(Fraction(piece, run.From));
        var end = piece.At(Fraction(piece, run.To));
        var middle = piece.At(Fraction(piece, (run.From + run.To) / 2));
        var worst = off.MaxBy(o => o.Angle > AngularTolerance ? o.Angle / AngularTolerance : o.Bending / CurvatureTolerance);
        var said = string.Join("; ", off.Select(o => string.Create(CultureInfo.InvariantCulture,
            $"face {o.Face + 1} is {o.Angle:G3} rad off it{(section.Bending ? $" and bends {o.Bending:G3} off it (over the larger of its curvature and one over the section's size)" : "")}")));
        var stretch = string.Create(CultureInfo.InvariantCulture,
            $"Along section {section.Index + 1}'s edge {run.Piece + 1} from ({start.X:G6}, {start.Y:G6}, {start.Z:G6}) to ({end.X:G6}, {end.Y:G6}, {end.Z:G6})");
        var pick = string.Create(CultureInfo.InvariantCulture,
            $"pick the face the loft carries on along it, for example Picks = [new FacePick(faces[{taken}]) {{ At = new Point3D({middle.X:R}, {middle.Y:R}, {middle.Z:R}) }}] for face {taken + 1}");
        // An end with picks, none of them settling this run: said so, so a pick misplaced or of a face not holding the
        // section here isn't taken for one that was ignored
        if (cache.PicksOf(section.Index).Count > 0)
            pick += string.Create(CultureInfo.InvariantCulture,
                $" (none of the end's picks settles this run: each pick's face must hold the section here, and a pick's point lie on this run)");
        var message = way is not null
            ? string.Create(CultureInfo.InvariantCulture,
                $"{stretch}, faces given that lie {way} disagree past the end's tolerance (1e-7 rad{(section.Bending ? ", and 1e-6 in bending" : "")}): the loft would carry on face {taken + 1}, and {said}. No surface leaving the section follows both, and which of them it should carry on can't be told safely: give only the faces the loft carries on there, or {pick}.")
            : string.Create(CultureInfo.InvariantCulture,
                $"{stretch}, the section lies between one and two of its tolerance ({holds:G3} mm) from an edge of face{(off.Count > 1 ? "s" : "")} {string.Join(", ", off.Select(o => o.Face + 1))} of those given, beyond it, which disagree{(off.Count > 1 ? "" : "s")} with face {taken + 1} the loft would carry on: {said}. That near, whether the section is on the face is decided by rounding, so it can't be told safely which the loft should carry on: move the section onto the face's edge or clear of it, give only the faces the loft carries on there, or {pick}.");
        throw Refusal(ModelingDiagnostics.LoftFacesDisagree, message,
            [("section", section.Index), ("x", worst.At.X), ("y", worst.At.Y), ("z", worst.At.Z), ("face", taken), ("angle", off.Max(o => o.Angle)), ("bending", off.Max(o => o.Bending))],
            [section.Given, (Shape)faces[taken], .. off.Select(o => (Shape)faces[o.Face])]);
    }

    /// <summary>How far two faces lying along the section at p say different things there: the angle between their normals,
    /// and, for a Curvature end where those agree, their bending across the section (<see cref="Compared"/>), each read
    /// where the face meets the section (its edge along it, else p's foot on it).</summary>
    private static (double Angle, double Bending) Differ(Section section, Face one, Face other, Point3D p, Vector3D tangent, FaceCache cache, double holds)
    {
        var (n1, uv1, q1) = Probe(one, p, tangent, cache, holds);
        var (n2, uv2, q2) = Probe(other, p, tangent, cache, holds);
        var angle = Math.Atan2(n1.Cross(n2).Magnitude, Math.Abs(n1.Dot(n2)));
        if (!section.Bending || !(angle <= AngularTolerance))
            return (angle, 0);
        var bending = Compared(FormAt(one, q1, n1, uv1, section, cache), FormAt(other, q2, n2, uv2, section, cache), tangent, section.Size).Worst;
        return (angle, double.IsFinite(bending) ? bending : double.PositiveInfinity);
    }

    /// <summary>A face's normal and parameters where it meets the section near p: at its edge running along the section
    /// within two hold distances, else at p's foot on it.</summary>
    private static (Vector3D Normal, (double U, double V)? Uv, Point3D At) Probe(Face face, Point3D p, Vector3D tangent, FaceCache cache, double holds)
    {
        foreach (var (side, _, t) in cache.Along(face, p, tangent, 2 * holds))
            if (cache.OnEdge(face, side, t) is { } uv)
            {
                var d = cache.Surface(face).Derivatives(uv.U, uv.V, 1);
                var raw = d.DerivativeU.Cross(d.DerivativeV);
                if (raw.Magnitude > 1e-12 * d.DerivativeU.Magnitude * d.DerivativeV.Magnitude)
                    return (raw.Normalized(), uv, d.Point);
            }
        var (n, _, at, _) = Quietly(face, p, cache, holds);
        return (n, at, p);
    }
}
