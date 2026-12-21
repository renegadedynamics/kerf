using System.Collections.Immutable;
using Kerf.Construction;

namespace Kerf.Modeling;

internal static partial class ControlledLoft
{
    // How close to its face, as a fraction of the hold, a Curvature end's section is brought where it lies off a B-spline
    // or Bézier face, and within which a piece is left exactly as given (decision 3221): a tenth of what the proof was
    // measured to need (stage 9: a thousandth of the hold off the hardest faces measured is proved)
    private const double SnapWithin = 1e-4;

    // How many even gaps of each piece are looked at for whether it lies off its face, and how many times a piece's fit
    // is refined before it is left as given
    private const int SnapLooked = 32;
    private const int MostSnapRefinements = 8;

    /// <summary>
    /// The end's edge brought onto its faces (decision 3221): for each Curvature end, each piece of each loop's section
    /// whose run's faces are all B-spline or Bézier faces and which lies further than <see cref="SnapWithin"/> of the hold
    /// from them (but within the hold) is replaced by a curve through its points moved onto them, at the piece's own
    /// parameters: within the section's plane (so its cap and its normal stay valid) for a planar section, else to the
    /// foot. The faces are chosen first on the section as given (its runs, picks and joints, decided in the cache returned).
    /// A piece whose fit doesn't come within <see cref="SnapWithin"/> of the hold of its faces, and within the hold of its
    /// curve, is left as given. Null where nothing is to move (no FaceCache made, so lofts on their faces are built as
    /// before); else the cache whose runs were decided, for the loft to carry on with, and each end's largest move in it.
    /// </summary>
    /// <remarks>
    /// <paramref name="asked"/> is the cache the on-face check asked its faces with: only what each face is (its surface,
    /// box, parameter bounds and knot structure, made once and the same whoever asks) is passed on from it to the loft's
    /// cache (review 3's S1), never where it last found a point, so the loft's answers are the same to the bit as from a
    /// fresh cache. All or nothing (review 3's S2): where a later loop's runs are refused, the loops already moved are put
    /// back as given before null is returned, so a section is never moved without its end's largest move in the cache.
    /// </remarks>
    private static FaceCache? Snapped(IEnumerable<(int Section, SectionCondition End)> ends, Func<int, bool> isTip, int first, List<Section> sections,
        List<List<Section>> holes, IReadOnlyList<Shape> given, ProofRefinement refine, out FaceCache asked)
    {
        var wanted = new List<(int S, SectionCondition End, Section Loop)>();
        var scratch = asked = new FaceCache { Refine = refine };
        foreach (var (s, end) in ends)
        {
            if (isTip(s) || end is not SectionCondition.Curvature curvature || !curvature.Faces.Any(f => Snaps(f, scratch)))
                continue;
            foreach (var loop in new[] { sections[s - first] }.Concat(holes[s - first]))
                if (OffPatch(loop, curvature.Faces, scratch))
                    wanted.Add((s, end, loop));
        }
        if (wanted.Count == 0)
            return null;
        var cache = new FaceCache { Refine = refine };
        cache.Share(scratch);
        foreach (var (s, end) in ends)
            cache.Picked(s, end, given[s]);
        var moved = false;
        // Each loop moved so far and its pieces as given, to put back if a later loop is refused
        var undo = new List<(Section Loop, List<Piece> Pieces)>();
        foreach (var (s, end, loop) in wanted)
        {
            var faces = ((SectionCondition.Curvature)end).Faces;
            EndRuns runs;
            try
            {
                cache.Given(faces);
                runs = cache.Runs(loop, faces);
            }
            catch (ModelingException)
            {
                // Refused on the section as given: the loft is left to refuse it where it did before, every loop as given
                foreach (var (moving, pieces) in undo)
                    moving.Moved(pieces);
                return null;
            }
            var had0 = loop.Pieces;
            if (Snap(loop, runs, cache) is { } largest)
            {
                undo.Add((loop, had0));
                moved = true;
                if (!cache.Moved.TryGetValue(s, out var had) || had.Largest < largest.Largest)
                    cache.Moved[s] = largest;
            }
        }
        return moved ? cache : null;
    }

    /// <summary>Whether a face is one the snap moves a section onto: a B-spline or Bézier face (or one trimmed from it), not
    /// an elementary surface (proved in closed form wherever the section lies).</summary>
    private static bool Snaps(Face face, FaceCache cache)
    {
        var surface = cache.Surface(face);
        if (surface.TryGetPlane(out _) || surface.TryGetSphere(out _) || surface.TryGetCylinder(out _) || surface.TryGetCone(out _) || surface.TryGetTorus(out _))
            return false;
        return face.TryGetSurface(out var basis) && Patch(basis);

        static bool Patch(Surface s) => s switch
        {
            TrimmedSurface t => Patch(t.BasisSurface),
            BSplineSurface or BezierSurface => true,
            _ => false,
        };
    }

    /// <summary>Whether some point of the loop lies further than <see cref="SnapWithin"/> of the hold from every face, but
    /// within the hold of a B-spline or Bézier face, the nearest: only then are its runs decided early and it moved.</summary>
    private static bool OffPatch(Section loop, ImmutableArray<Face> faces, FaceCache scratch)
    {
        var holds = 1e-6 * Math.Max(1, loop.Size);
        // The face that held the last point is asked first (review 3's S1: in face order, a point on the n-th face asked
        // n faces). Whether a point is on its faces doesn't depend on the order: it stops at a face within SnapWithin of the
        // hold, else asks them all and keeps the nearest
        var last = -1;
        foreach (var piece in loop.Pieces)
            for (int k = 0; k <= SnapLooked; k++)
            {
                var p = piece.At(Fraction(piece, k / (double)SnapLooked));
                var (nearest, gap) = ((Face?)null, double.PositiveInfinity);
                for (int j = -1; j < faces.Length; j++)
                {
                    if (j == last || j < 0 && last < 0)
                        continue;
                    var at = j < 0 ? last : j;
                    var face = faces[at];
                    var held = FaceHeld(face, p, scratch, holds, resolve: false).Gap;
                    if (held < gap)
                        (nearest, gap) = (face, held);
                    if (gap <= SnapWithin * holds)
                    {
                        last = at;
                        break;
                    }
                }
                if (gap > SnapWithin * holds && gap <= holds && nearest is { } face0 && Snaps(face0, scratch))
                    return true;
            }
        return false;
    }

    /// <summary>
    /// The loop's pieces lying off their runs' B-spline or Bézier faces moved onto them (<see cref="Snapped"/>); the largest
    /// move and the section's point moved most, or null where no piece moved.
    /// </summary>
    private static (double Largest, Point3D At, double Scale)? Snap(Section loop, EndRuns runs, FaceCache cache)
    {
        var holds = 1e-6 * Math.Max(1, loop.Size);
        var count = loop.Pieces.Count;
        // Which pieces move: every run's face a patch face, some point past SnapWithin, none past the hold
        var moves = new bool[count];
        for (int i = 0; i < count; i++)
        {
            var piece = loop.Pieces[i];
            if (!runs.Pieces[i].All(r => Snaps(r.Face, cache)))
                continue;
            var most = 0.0;
            for (int k = 0; k <= SnapLooked; k++)
            {
                var f = k / (double)SnapLooked;
                most = Math.Max(most, FaceHeld(RunAt(runs, i, f).Face, piece.At(Fraction(piece, f)), cache, holds).Gap);
            }
            moves[i] = most > SnapWithin * holds && most <= holds;
        }
        if (!moves.Contains(true))
            return null;
        // Each vertex moved once, shared by the pieces either side (so the section stays closed); a vertex of a piece left
        // as given stays as given
        var vertices = new Point3D?[count + 1];
        for (int i = 0; i <= count; i++)
        {
            var (before, after) = (i > 0 ? i - 1 : loop.Open ? -1 : count - 1, i < count ? i : loop.Open ? -1 : 0);
            if (i == count && !loop.Open)
            {
                vertices[i] = vertices[0];
                continue;
            }
            // A vertex beside a piece left as given stays that piece's own end
            if (before >= 0 && !moves[before])
            {
                vertices[i] = loop.Pieces[before].At(loop.Pieces[before].T1);
                continue;
            }
            var p = after >= 0 ? loop.Pieces[after].At(loop.Pieces[after].T0) : loop.Pieces[before].At(loop.Pieces[before].T1);
            if (after >= 0 && !moves[after])
            {
                vertices[i] = p;
                continue;
            }
            Face? a = before >= 0 ? runs.Pieces[before][^1].Face : null;
            Face? b = after >= 0 ? runs.Pieces[after][0].Face : null;
            var tangent = after >= 0 ? loop.Pieces[after].Tangent(loop.Pieces[after].T0) : loop.Pieces[before].Tangent(loop.Pieces[before].T1);
            vertices[i] = a is not { } fa ? Moved(loop, b!.Value, p, null, cache, holds) : b is not { } fb ? Moved(loop, fa, p, null, cache, holds) : Joint(loop, fa, fb, p, tangent, false, cache, holds);
        }
        var largest = (Largest: 0.0, At: default(Point3D), Scale: 0.0);
        var pieces = new List<Piece>(loop.Pieces);
        var any = false;
        for (int i = 0; i < count; i++)
        {
            if (!moves[i] || vertices[i] is not { } start || vertices[i + 1] is not { } end)
                continue;
            if (Refitted(loop, runs, i, start, end, cache, holds) is not { } fit)
                continue;
            pieces[i] = fit.Piece;
            any = true;
            if (fit.Largest > largest.Largest)
                largest = (fit.Largest, fit.At, largest.Scale);
            largest.Scale = Math.Max(largest.Scale, fit.Scale);
        }
        if (!any)
            return null;
        // A piece that moved changed its vertices; a neighbor left as given keeps its own ends, so where it didn't move,
        // the vertex didn't either (above)
        loop.Moved(pieces);
        return largest;
    }

    /// <summary>The run of a piece's runs that holds the fraction f of it.</summary>
    private static Stretch RunAt(EndRuns runs, int piece, double f)
    {
        var list = runs.Pieces[piece];
        int i = list.Count - 1;
        while (i > 0 && list[i].From > f)
            i--;
        return list[i];
    }

    /// <summary>
    /// A point of the section moved onto a face: for a planar section within its plane, square to the section there (at a
    /// corner of it, along the face's normal's part in the plane), by Newton's method on where that line meets the surface, from the point's
    /// foot; for any other, to its foot. Null where the move isn't found or is past the hold.
    /// </summary>
    private static Point3D? Moved(Section loop, Face face, Point3D p, Vector3D? tangent, FaceCache cache, double holds)
    {
        var (normal, gap, foot, _) = FaceHeld(face, p, cache, holds);
        if (foot is not { } uv || !(gap <= holds))
            return null;
        var (u, v) = uv;
        // Settled where the step is a thousandth of the snap's reach, or at the coordinates' rounding far from the origin
        var settled = 1e-3 * SnapWithin * holds + 1e-15 * Scale(p);
        var surface = cache.Surface(face);
        if (!loop.Planar)
            return surface.Derivatives(u, v, 0).Point;
        var n = loop.Normal;
        // Square to the section within its plane where its tangent is known (a corner of it has two: there along the face's
        // normal's part in the plane), the way the face's normal leans
        var m = tangent is { } t ? n.Cross(t) : normal - n * normal.Dot(n);
        if (!(m.Magnitude >= 1e-9) || !(Math.Abs(normal.Dot(m.Normalized())) >= 1e-3))
            return null;
        m = m.Normalized();
        var h = (surface.Derivatives(u, v, 0).Point - p).Dot(m);
        for (int iteration = 0; iteration < 20; iteration++)
        {
            var d = surface.Derivatives(u, v, 1);
            var r = d.Point - (p + m * h);
            // Solve [Su Sv −m]·(du, dv, dh) = −r by Cramer's rule
            var (a, b, c) = (d.DerivativeU, d.DerivativeV, -m);
            var det = a.Dot(b.Cross(c));
            if (!(Math.Abs(det) > 0))
                return null;
            var du = -r.Dot(b.Cross(c)) / det;
            var dv = -a.Dot(r.Cross(c)) / det;
            var dh = -a.Dot(b.Cross(r)) / det;
            (u, v, h) = (u + du, v + dv, h + dh);
            if (Math.Abs(dh) <= settled)
                break;
        }
        var q = p + m * h;
        return Math.Abs(h) <= holds && surface.Derivatives(u, v, 0).Point.DistanceTo(q) <= SnapWithin * holds / 2 ? q : null;
    }

    /// <summary>
    /// A point of the section where two runs meet, moved onto both their faces: onto one where that is within
    /// <see cref="SnapWithin"/> of the hold of the other (faces joined smoothly there, where their common point can't be
    /// solved for: they meet tangentially), else onto their common point (<see cref="Corner(Section, Face, Face, Point3D, Vector3D, FaceCache, double)"/>).
    /// </summary>
    private static Point3D? Joint(Section loop, Face one, Face other, Point3D p, Vector3D tangent, bool smooth, FaceCache cache, double holds)
    {
        Vector3D? square = smooth ? tangent : null;
        if (SameFace(one, other))
            return Moved(loop, one, p, square, cache, holds);
        foreach (var (onto, beside) in new[] { (other, one), (one, other) })
            if (Moved(loop, onto, p, square, cache, holds) is { } q && FaceHeld(beside, q, cache, holds).Gap <= SnapWithin * holds / 2)
                return q;
        return Corner(loop, one, other, p, tangent, cache, holds);
    }

    /// <summary>
    /// A point of the section where two runs on two faces meet, moved onto both: their surfaces' common point within the
    /// section's plane (else square to the section's tangent), by Newton's method from the point's feet. Null where it
    /// isn't found or is past the hold.
    /// </summary>
    private static Point3D? Corner(Section loop, Face one, Face other, Point3D p, Vector3D tangent, FaceCache cache, double holds)
    {
        var (_, gapA, footA, _) = FaceHeld(one, p, cache, holds);
        var (_, gapB, footB, _) = FaceHeld(other, p, cache, holds);
        if (footA is not { } uvA || footB is not { } uvB || !(gapA <= holds) || !(gapB <= holds))
            return null;
        var ((ua, va), (ub, vb)) = (uvA, uvB);
        var settled = 1e-3 * SnapWithin * holds + 1e-15 * Scale(p);
        var (sa, sb) = (cache.Surface(one), cache.Surface(other));
        // Within the plane for a planar section; else square to the tangent
        var n = loop.Planar ? loop.Normal : tangent.Normalized();
        var x = new double[4];
        var j = new double[4, 4];
        var rhs = new double[4];
        for (int iteration = 0; iteration < 30; iteration++)
        {
            var (da, db) = (sa.Derivatives(ua, va, 1), sb.Derivatives(ub, vb, 1));
            var r = da.Point - db.Point;
            var off = (da.Point - p).Dot(n);
            // Rows: the three coordinates of S_A − S_B, then the plane; columns u_A, v_A, u_B, v_B
            Vector3D[] columns = [da.DerivativeU, da.DerivativeV, -db.DerivativeU, -db.DerivativeV];
            for (int c = 0; c < 4; c++)
                (j[0, c], j[1, c], j[2, c], j[3, c]) = (columns[c].X, columns[c].Y, columns[c].Z, c < 2 ? columns[c].Dot(n) : 0);
            (rhs[0], rhs[1], rhs[2], rhs[3]) = (-r.X, -r.Y, -r.Z, -off);
            if (!Solved4(j, rhs, x))
                return null;
            (ua, va, ub, vb) = (ua + x[0], va + x[1], ub + x[2], vb + x[3]);
            if (r.Magnitude <= settled && Math.Abs(off) <= settled)
                break;
        }
        var (qa, qb) = (sa.Derivatives(ua, va, 0).Point, sb.Derivatives(ub, vb, 0).Point);
        var q = loop.Planar ? qa - n * (qa - p).Dot(n) : qa;
        return q.DistanceTo(p) <= holds && q.DistanceTo(qa) <= SnapWithin * holds / 2 && q.DistanceTo(qb) <= SnapWithin * holds / 2 ? q : null;
    }

    /// <summary>A point's largest coordinate's size, for the rounding of what is computed there.</summary>
    private static double Scale(Point3D p) => Math.Max(1, Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z))));

    /// <summary>A 4×4 system solved by Gaussian elimination with partial pivoting; false where it is singular.</summary>
    private static bool Solved4(double[,] a, double[] b, double[] x)
    {
        const int n = 4;
        var m = (double[,])a.Clone();
        var y = (double[])b.Clone();
        for (int k = 0; k < n; k++)
        {
            var pivot = k;
            for (int i = k + 1; i < n; i++)
                if (Math.Abs(m[i, k]) > Math.Abs(m[pivot, k]))
                    pivot = i;
            if (!(Math.Abs(m[pivot, k]) > 0))
                return false;
            if (pivot != k)
            {
                for (int c = 0; c < n; c++)
                    (m[k, c], m[pivot, c]) = (m[pivot, c], m[k, c]);
                (y[k], y[pivot]) = (y[pivot], y[k]);
            }
            for (int i = k + 1; i < n; i++)
            {
                var f = m[i, k] / m[k, k];
                for (int c = k; c < n; c++)
                    m[i, c] -= f * m[k, c];
                y[i] -= f * y[k];
            }
        }
        for (int k = n - 1; k >= 0; k--)
        {
            var s = y[k];
            for (int c = k + 1; c < n; c++)
                s -= m[k, c] * x[c];
            x[k] = s / m[k, k];
        }
        return x.All(double.IsFinite);
    }

    /// <summary>
    /// A piece refitted through its points moved onto its runs' faces, at its own parameters: a B-spline interpolating them
    /// at its basis's Greville points (a point at each joint of its runs moved onto both faces), in a space holding the
    /// piece's own curve exactly where it is a line or a B-spline or Bézier (the piece's knots and weights, its degree at
    /// least 3: only the move is approximated), else of degree 5; refined where a point between the sites strays further
    /// than <see cref="SnapWithin"/> of the hold from its face or further than the hold from the piece's own curve, at most
    /// <see cref="MostSnapRefinements"/> times. Null where it doesn't settle (the piece is then left as given).
    /// </summary>
    private static (Piece Piece, double Largest, Point3D At, double Scale)? Refitted(Section loop, EndRuns runs, int index, Point3D start, Point3D end, FaceCache cache, double holds)
    {
        var piece = loop.Pieces[index];
        var (lo, hi) = (Math.Min(piece.T0, piece.T1), Math.Max(piece.T0, piece.T1));
        var forward = piece.T1 >= piece.T0;
        double T(double s) => s <= 0 ? lo : s >= 1 ? hi : lo + s * (hi - lo);
        // The fraction of the piece (from where the loft enters it) at s
        double F(double s) => forward ? s : 1 - s;
        // Where a vertex moved along the piece (a corner of the section moved onto both its sides, square to neither), the
        // piece's points are first slid along it by that much, blended evenly from one end to the other, so its speed
        // stays even (a line's stays a line run evenly) rather than bunching at its ends; then moved square onto the face
        var (a, b) = (forward ? start : end, forward ? end : start);
        var slideA = (a - piece.At(lo)).Dot(Along(lo));
        var slideB = (b - piece.At(hi)).Dot(Along(hi));
        Vector3D Along(double t) => piece.Curve.Derivative(t, 1).Normalized();
        Point3D Slid(double s) => piece.At(T(s)) + Along(T(s)) * ((1 - s) * slideA + s * slideB);
        // The joints between its runs, as s, each moved onto both faces
        var stretches = runs.Pieces[index];
        var joints = new List<(double S, Point3D Q)>();
        for (int k = 1; k < stretches.Count; k++)
        {
            var f = stretches[k].From;
            var s = forward ? f : 1 - f;
            var q = Joint(loop, stretches[k - 1].Face, stretches[k].Face, Slid(s), piece.Tangent(T(s)), true, cache, holds);
            if (q is not { } moved)
                return null;
            joints.Add((s, moved));
        }
        if (Space(piece, lo, hi, [.. joints.Select(j => j.S)]) is not { } space)
            return null;
        for (int round = 0; round <= MostSnapRefinements; round++)
        {
            var basis = space.Basis;
            var sites = basis.Greville();
            var n = sites.Length;
            sites[0] = 0;
            sites[^1] = 1;
            // The site nearest each joint placed on it, where that keeps the sites in order
            var fixedAt = new Dictionary<int, Point3D>();
            foreach (var (s, q) in joints)
            {
                var nearest = 1;
                for (int k = 1; k + 1 < n; k++)
                    if (Math.Abs(sites[k] - s) < Math.Abs(sites[nearest] - s))
                        nearest = k;
                if (n > 2 && s > sites[nearest - 1] && s < sites[nearest + 1] && !fixedAt.ContainsKey(nearest))
                {
                    sites[nearest] = s;
                    fixedAt[nearest] = q;
                }
            }
            var rows = new double[n][];
            var rhs = new H4[n];
            for (int k = 0; k < n; k++)
            {
                rows[k] = basis.Row(sites[k], 0);
                var w = space.Evaluate(sites[k]).W;
                Point3D? q = k == 0 ? (forward ? start : end) : k == n - 1 ? (forward ? end : start)
                    : fixedAt.TryGetValue(k, out var j) ? j
                    : Moved(loop, RunAt(runs, index, F(sites[k])).Face, Slid(sites[k]), piece.Tangent(T(sites[k])), cache, holds);
                if (q is not { } target)
                    return null;
                rhs[k] = H4.Of(target, w);
            }
            if (LoftLu.Of(rows) is not { } lu)
                return null;
            var solved = lu.Solve(rhs);
            var poles = new H4[n];
            for (int k = 0; k < n; k++)
                poles[k] = new H4(solved[k].X, solved[k].Y, solved[k].Z, space.Poles[k].W);
            // The ends exactly the shared vertices
            poles[0] = H4.Of(forward ? start : end, space.Poles[0].W);
            poles[^1] = H4.Of(forward ? end : start, space.Poles[^1].W);
            var fit = new HCurve(space.Degree, [.. space.Knots], poles);
            // Checked between the sites (and at them): from the face, and from the piece's own curve
            var failing = new HashSet<int>();
            var largest = (Largest: 0.0, At: default(Point3D));
            for (int k = 0; k + 1 < n; k++)
                for (int e = 0; e < 4; e++)
                {
                    var s = sites[k] + (sites[k + 1] - sites[k]) * e / 4;
                    var q = fit.PointAt(s);
                    var p = piece.At(T(s));
                    var apart = q.DistanceTo(p);
                    var gap = FaceHeld(RunAt(runs, index, F(s)).Face, q, cache, holds).Gap;
                    if (apart > largest.Largest)
                        largest = (apart, p);
                    // Within a hundredth of the hold of a joint the faces' run-on parts are read alike (either face holds it)
                    if (!(apart <= holds) || !(gap <= SnapWithin * holds) && !NearJoint(s))
                        failing.Add(basis.Span(Math.Min(s, 1 - 1e-15)));
                }
            // The far end (its vertex) too, for the largest move (review 3's N1: where it moved most, the samples above
            // stopped a quarter gap short of it and read about 1% under); it is the moved vertex itself, checked where moved
            if (fit.PointAt(1).DistanceTo(piece.At(T(1))) is var far && far > largest.Largest)
                largest = (far, piece.At(T(1)));
            if (failing.Count == 0)
            {
                var curve = Unmapped(fit, lo, hi);
                var made = Edge.FromCurve(curve);
                if (!made.IsSuccess)
                    return null;
                // The move measured (decision 98702): on every span of the fit and of the piece given (its knots carried
                // into s), at the degree plus two places a span (four at least), every local largest above rounding's level
                // refined by Brent's method between its neighbors; the moved vertex as above
                var (pieceKnots, pieceEach) = DenseMeasure.Stretches(piece.Basis, new Interval(lo, hi));
                var scale = Math.Max(DenseMeasure.ScaleOf(piece.Basis, [start, end]),
                                     poles.Max(h => h.W != 0 ? Math.Max(Math.Abs(h.Point.X), Math.Max(Math.Abs(h.Point.Y), Math.Abs(h.Point.Z))) : 0));
                var measureSites = DenseMeasure.Sites(0, 1, space.Knots.Concat(pieceKnots.Select(t => forward ? (t - lo) / (hi - lo) : (hi - t) / (hi - lo)))
                                                               .Concat(sites), Math.Max(Math.Max(4, space.Degree + 2), pieceEach));
                var (apartMost, apartAt) = DenseMeasure.LargestAt(x => fit.PointAt(x).DistanceTo(piece.At(T(x))), measureSites, Figure.RoundingAllowance(0, scale));
                if (apartMost > largest.Largest)
                    largest = (apartMost, piece.At(T(apartAt)));
                return (new Piece { Edge = piece.Edge, Curve = made.Value.ToCurve(), Basis = curve, Kind = PieceKind.Spline, T0 = piece.T0, T1 = piece.T1 }.Measured(), largest.Largest, largest.At, scale);
            }
            if (round == MostSnapRefinements)
                break;
            space.InsertKnots([.. failing.Order().Select(x => Halving(space.Knots[x], space.Knots[x + 1], [.. joints.Select(j => j.S)]))]);
        }
        return null;

        bool NearJoint(double s)
        {
            foreach (var (js, _) in joints)
                if (piece.At(T(s)).DistanceTo(piece.At(T(js))) <= 1e-2 * holds)
                    return true;
            return false;
        }
    }

    /// <summary>
    /// The space a piece is refitted in, on s in [0, 1] (the piece's parameter lo to hi, linearly): the piece's own curve,
    /// exactly, where it is a line or a B-spline or Bézier (so its weights and knots), raised to degree 3 at least; else
    /// (a conic, an offset curve) a degree-5 space of 16 even spans. At least 8 spans either way.
    /// </summary>
    private static HCurve? Space(Piece piece, double lo, double hi, double[] joints)
    {
        var basis = piece.Basis is TrimmedCurve3D trimmed ? trimmed.BasisCurve : piece.Basis;
        HCurve space;
        switch (piece.Kind)
        {
            case PieceKind.Line:
                space = new HCurve(1, [0, 0, 1, 1], [H4.Of(piece.At(lo), 1), H4.Of(piece.At(hi), 1)]);
                break;
            case PieceKind.Spline when basis is BSplineCurve3D or BezierCurve3D:
            {
                var spline = basis as BSplineCurve3D;
                if (spline is null && basis.ToBSpline() is { IsSuccess: true } converted)
                    spline = converted.Value;
                if (spline is null)
                    return null;
                if (spline.IsPeriodic)
                    spline = spline.WithNonPeriodic();
                space = HCurve.Of(spline.Segmented(lo, hi), false);
                break;
            }
            default:
                space = new HCurve(5, [0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 1, 1], [.. Enumerable.Repeat(new H4(0, 0, 0, 1), 6)]);
                space.InsertKnots([.. Enumerable.Range(1, 15).Select(k => Halving((k - 1) / 16.0, (k + 1) / 16.0, joints))]);
                break;
        }
        if (space.Degree < 3)
            space = HCurve.Of(space.ToBSpline().WithDegree(3), false);
        // At least 8 spans: each span longer than an eighth halved
        for (int round = 0; round < 4; round++)
        {
            var (values, _) = LoftBasis.DistinctKnots(space.Knots);
            var halves = new List<double>();
            for (int k = 0; k + 1 < values.Length; k++)
                if (values[k + 1] - values[k] > 1.0 / 8 + 1e-12)
                    halves.Add(Halving(values[k], values[k + 1], joints));
            if (halves.Count == 0)
                break;
            space.InsertKnots(halves);
        }
        return space;
    }

    /// <summary>
    /// Where a span from a to b of a refitted piece is cut: its middle, or, where a joint of the piece's runs lies within a
    /// quarter of the span of it, the middle of the longer part beside the joint. A knot a hair from a joint leaves a sliver
    /// span where the loft's columns are cut at the joint (a square's side across two faces, its knot 1e-9 off their
    /// joint, refused as its curvature couldn't be fitted there), and the faces join smoothly at a joint, so the fit needs
    /// no knot there.
    /// </summary>
    private static double Halving(double a, double b, double[] joints)
    {
        var middle = (a + b) / 2;
        foreach (var j in joints)
            if (j > a && j < b && Math.Abs(j - middle) < (b - a) / 4)
                return j - a > b - j ? (a + j) / 2 : (j + b) / 2;
        return middle;
    }

    /// <summary>A refitted curve on s in [0, 1] as the kernel's B-spline on the piece's own parameters lo to hi.</summary>
    private static BSplineCurve3D Unmapped(HCurve fit, double lo, double hi)
    {
        var (values, multiplicities) = LoftBasis.DistinctKnots(fit.Knots);
        var knots = values.Select(s => s <= 0 ? lo : s >= 1 ? hi : lo + s * (hi - lo)).ToArray();
        var points = fit.Poles.Select(p => p.Point).ToArray();
        return fit.IsRational
            ? new BSplineCurve3D(points, knots, multiplicities, fit.Degree, weights: [.. fit.Poles.Select(p => p.W)])
            : new BSplineCurve3D(points, knots, multiplicities, fit.Degree);
    }
}
