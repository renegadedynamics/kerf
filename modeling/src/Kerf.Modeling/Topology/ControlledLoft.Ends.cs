using System.Collections.Immutable;
using System.Globalization;

namespace Kerf.Modeling;

// The loft's tapered and curvature-continuous ends (L5, decisions 89701 to 89706): the leaning planes a taper follows,
// the second derivative a Curvature end asks, and the measure of how closely the loft bends as the faces do.
internal static partial class ControlledLoft
{
    // How closely a Curvature end must follow its faces' bending: the difference in normal curvature in any direction the
    // loft sets, over the larger of the face's largest principal curvature and one over the section's size (decision 89706)
    private const double CurvatureTolerance = 1e-6;

    // A curvature end's fields are refined to this share of the tolerance, so an independent measure, which agrees with
    // the loft's own to about 1%, finds it within the tolerance too (decision 89709, review 3 of L5)
    private const double CurvatureRefined = 0.98 * CurvatureTolerance;

    /// <summary>
    /// What an end with a field of directions leaves along at a point p of its section, whose tangent there is given: the
    /// unit direction square to the section in the surface it carries on (a face, or a taper's leaning plane), pointing the
    /// loft's way, that surface's normal there, and the face (null for a taper). <paramref name="hint"/> is the face to try
    /// first.
    /// </summary>
    private delegate ((Vector3D Across, Vector3D Normal) Pick, Face? Face) Leaving(Point3D p, Vector3D tangent, Face? hint);

    /// <summary>What a Tangent or Curvature end leaves along: the faces given, as <see cref="Across(Section, ImmutableArray{Face}, Point3D, Vector3D, Face?, FaceCache)"/> finds them.</summary>
    private static Leaving Faced(Section section, ImmutableArray<Face> faces, FaceCache cache) =>
        (p, tangent, hint) => Across(section, faces, p, tangent, hint, cache);

    /// <summary>Whether an end is a <see cref="SectionCondition.Perpendicular"/> with a taper (decision 89701).</summary>
    private static bool Tapered(SectionCondition end) => end is SectionCondition.Perpendicular p && p.Taper.Radians != 0;

    /// <summary>
    /// A taper's leaning planes (decision 89701): at each point the loft leaves square to the section's edge, leaning off the
    /// section's normal by the taper, into the face the section bounds where the taper is positive (for a hole's loop, away
    /// from the hole): narrowing away from the section, as <see cref="ModelExtrudeOptions.Taper"/> narrows an extrusion. At
    /// the last section, away from it is back along the loft, so there the lean is turned round. The plane holds the edge's
    /// tangent and that direction.
    /// </summary>
    private static Leaving Leaning(Section section, bool first, Kerf.Geometry.Angle taper)
    {
        var (cos, sin) = (Math.Cos(taper.Radians), Math.Sin(taper.Radians));
        var normal = section.Normal.Normalized();
        // Every loop runs anticlockwise about the loft's way, so the tangent × the normal points out of the loop: out of
        // the face for its outer wire, into the face (out of the hole) for a hole's
        var inward = section.Hole >= 0 ? 1.0 : -1.0;
        var lean = (first ? 1.0 : -1.0) * sin * inward;
        return (p, tangent, hint) =>
        {
            var t = tangent.Normalized();
            var outward = t.Cross(normal);
            outward -= normal * outward.Dot(normal);
            var direction = (cos * normal + lean * outward.Normalized()).Normalized();
            return ((direction, t.Cross(direction).Normalized()), null);
        };
    }

    /// <summary>
    /// A Curvature end's second derivative across each column (decision 89702): its part square to the face the column
    /// carries on is the face's own bending in the loft's direction there, II(S_v, S_v), so the loft's normal curvature
    /// across the section is the face's; its part along the face, which no curvature sees, is none (blended at the column's
    /// ends to the breakpoints' own). At each breakpoint, made once and shared by the columns either side so their edge
    /// between them is one curve: at a corner, where the two faces' tangent planes cross, the one vector square to the
    /// shared line that meets both faces' bending; where they meet smoothly, both faces' bending, refused where they differ
    /// (decision 89704).
    /// </summary>
    private static void CurvatureFields(Section section, int s, int row, SectionCondition.Curvature curvature, Column[] columns, Point3D[,] points, FaceCache cache, Action<int> remake)
    {
        var count = columns.Length;
        var open = section.Open;
        // The face each column carries on, from its middle: either side of a breakpoint where two faces meet smoothly, each
        // column's own, so both are seen
        var hints = columns.Select(c => Across(section, curvature.Faces, c.Curves[s].PointAt(0.5), c.Curves[s].TangentAt(0.5), null, cache).Face).ToArray();
        var atBreak = new Vector3D[open ? count + 1 : count];
        for (int j = 0; j < atBreak.Length; j++)
        {
            var (b, a) = (open ? Math.Max(j - 1, 0) : (j + count - 1) % count, open ? Math.Min(j, count - 1) : j);
            // The loft's derivative at the breakpoint, as the column after it (or, at an open section's last, before it) has it
            var (column, u) = open && j == count ? (columns[count - 1], 1.0) : (columns[a], 0.0);
            var curve = column.Curves[s];
            var sv = curve.Basis.Evaluate(column.Derivatives[s]!, u).Spatial / curve.Evaluate(u).W;
            var p = points[row, j];
            var before = Across(section, curvature.Faces, p, columns[b].Curves[s].TangentAt(open && j == 0 ? 0 : 1), hints[b], cache).Face;
            var after = Across(section, curvature.Faces, p, columns[a].Curves[s].TangentAt(open && j == count ? 1 : 0), hints[a], cache).Face;
            var bendBefore = Bending(before, p, sv, section, cache);
            var bendAfter = Bending(after, p, sv, section, cache);
            var (normalBefore, normalAfter) = (bendBefore.Normal, bendAfter.Normal);
            if (normalBefore.Cross(normalAfter).Magnitude > 1e-6)
            {
                // A corner: x·n₁ = c₁ and x·n₂ = c₂, x in the plane of the two normals
                var (n1, n2) = (bendBefore.Normal, bendAfter.Normal);
                var k = n1.Dot(n2);
                var det = 1 - k * k;
                var (c1, c2) = ((bendBefore.Value - k * bendAfter.Value) / det, (bendAfter.Value - k * bendBefore.Value) / det);
                atBreak[j] = c1 * n1 + c2 * n2;
                continue;
            }
            // One face, or two meeting smoothly: each one's bending as a vector along its own normal (so faces turned
            // opposite ways compare alike)
            var (x, y) = (bendBefore.Value * bendBefore.Normal, bendAfter.Value * bendAfter.Normal);
            var scale = Math.Max(Math.Max(Math.Abs(bendBefore.Value), Math.Abs(bendAfter.Value)), sv.Dot(sv) / section.Size);
            if (!SameFace(before, after) && !((x - y).Magnitude <= CurvatureTolerance * scale))
            {
                // Each per mm, along the first face's normal
                var square = sv.Dot(sv);
                var bentAfter = bendAfter.Value * Math.Sign(normalBefore.Dot(normalAfter));
                throw Refusal(ModelingDiagnostics.LoftFacesCurvatureDiffer, string.Create(CultureInfo.InvariantCulture,
                    $"Two of the faces section {s + 1} should be curvature-continuous to meet smoothly at ({p.X:G6}, {p.Y:G6}, {p.Z:G6}) but bend differently across the section there ({bendBefore.Value / square:G4} and {bentAfter / square:G4} per mm), so no surface leaving that point can follow both: make the end Tangent, or give faces that are curvature-continuous to each other there."),
                    [("section", s), ("x", p.X), ("y", p.Y), ("z", p.Z), ("curvature-before", bendBefore.Value / square), ("curvature-after", bentAfter / square)],
                    [section.Given, (Shape)before, (Shape)after]);
            }
            atBreak[j] = 0.5 * (x + y);
        }
        for (int j = 0; j < count; j++)
        {
            var column = j;
            CurvatureField(section, s, curvature, columns[j], j, atBreak[j], atBreak[open ? j + 1 : (j + 1) % count], cache, () => remake(column));
        }
    }

    // How many rounds of refinement in a row may fail to halve a curvature end's largest difference before it is refused
    // (decision 89707): smooth faces' differences shrink as a power of the span once it is fine enough, but the first
    // rounds may not halve them; one whose curvature jumps or turns sharply inside a column doesn't, and would only end
    // after every round, at great cost
    private const int Stalls = 2;

    // Whether a Curvature end's searches (the gate's and the fields') take each span's own points alone where the proof
    // decides the end, sparing L5 round 7's points in the faces' parameters and its splits (decision 90206): on, by the
    // owner's ruling (decision 90211). The search alone then under-reads a face whose parameter runs unevenly by up to 17
    // times, so where it was spared the report's CurvatureFromRequested is the larger of what it read and the proof's
    // bound (SearchSpared), never below the true difference
    private const bool SpareSearch = true;

    /// <summary>
    /// How many rounds in a row have stalled, with this round's largest difference against the last's (decision 89709): a
    /// round that doesn't bring it below 0.6 of the last's stalls. Where the faces' curvature jumps it doesn't shrink at
    /// all (it grows, on the C1-knot face); where its slope jumps, as at a joint between faces meeting with equal
    /// curvature, it halves each round and does converge, as a straight-sided B-spline side's does through 0.52 and 0.40.
    /// </summary>
    private static int Stalled(double worst, double before, int stalled) => worst <= 0.6 * before ? 0 : stalled + 1;

    /// <summary>
    /// Where along a section's curve across a column the faces it carries on change from one to another (decision 89709):
    /// found at 64 even points, each change then placed by bisection to where the face before it stops holding the curve
    /// (to a thousandth of the tolerance a face holds a point to, so a span doesn't run past the joint by that much).
    /// </summary>
    private static List<double> Joints(Section section, ImmutableArray<Face> faces, HCurve curve, FaceCache cache)
    {
        const int points = 64;
        // How near a knot the curve has a joint is taken to be that knot: a thousandth of the column, well inside the
        // 64 points' spacing, and well past the 3e-5 a tangent face carries on by in review 3's one-edge slot
        const double beside = 1e-3;
        var joints = new List<double>();
        if (faces.Length < 2)
            return joints;
        var holds = 1e-6 * Math.Max(1, section.Size);
        var exact = 1e-9 * Math.Max(1, section.Size);
        var (knots, _) = LoftBasis.DistinctKnots(curve.Knots);
        // The 64 points, and either side of each corner of the faces on the curve: a face narrower than the points' spacing
        // lies between two of them, and its corners on the section say where (review 9 of L5)
        var samples = Enumerable.Range(0, points).Select(i => (i + 0.5) / points).ToList();
        var corners = FaceCorners(faces, curve, holds, cache);
        for (int c = 0; c < corners.Count; c++)
            if (corners[c] > 1e-6 && corners[c] < 1 - 1e-6)
            {
                var (before, after) = CornerSides(curve, corners, c, holds);
                samples.AddRange([before, after]);
            }
        samples.Sort();
        var face = Across(section, faces, curve.PointAt(samples[0]), curve.TangentAt(samples[0]), null, cache).Face;
        for (int i = 1; i < samples.Count; i++)
        {
            var u = samples[i];
            var next = Across(section, faces, curve.PointAt(u), curve.TangentAt(u), face, cache).Face;
            if (SameFace(next, face))
                continue;
            // Not a joint where the face after holds the point before too, inside its boundary: the face before only
            // carried on tangent to it there, within the hold distance (an arc leaving a line, on a small part). One that
            // holds it only past its boundary meets it there: a face narrower than the hold distance between two others
            // is a joint either side (review 10's S1)
            if (FaceHeld(next, curve.PointAt(samples[i - 1]), cache, holds) is { Gap: var gap, Beside: 0 } && gap <= holds)
            {
                face = next;
                continue;
            }
            var (lo, hi) = (samples[i - 1], u);
            for (int k = 0; k < 52 && hi - lo > 1e-12; k++)
            {
                var mid = (lo + hi) / 2;
                if (FaceNormal(face, curve.PointAt(mid), cache, exact).Gap <= exact)
                    lo = mid;
                else
                    hi = mid;
            }
            // Where the curve already has a knot (a section edge of its own breaking at the faces' joint), that knot is
            // the joint: a face that carries on tangent past it holds the curve a little way on, so the bisection lands
            // beside it, and a knot there would only add a sliver span (review 3 of L5)
            if (lo > 1e-6 && lo < 1 - 1e-6 && (joints.Count == 0 || lo - joints[^1] > 1e-6)
                && !Array.Exists(knots, k => Math.Abs(k - lo) <= beside))
                joints.Add(lo);
            face = next;
        }
        return joints;
    }

    private static bool SameFace(Face a, Face b) => ShapeComparer.Same.Equals((Shape)a, (Shape)b);

    // How far either side of a corner of the faces on a section its field and report look, in the column's parameter, at
    // least: and at least four times the hold distance in space (CornerSides)
    private const double CornerStep = 1e-6;

    /// <summary>
    /// Either side of corner <paramref name="i"/> of <paramref name="corners"/> (in order along the curve) on the curve:
    /// <see cref="CornerStep"/> away in its parameter, or four hold distances in space if that is more, so a face that ends
    /// there holds neither side's point but its own; but never past half the way to the next corner either side, or to the
    /// curve's end, so a face narrower than two steps along the section is looked at in its middle, not over (review 10's
    /// S1: a face a hold distance wide was its neighbors' at both of its corners' points).
    /// </summary>
    private static (double Before, double After) CornerSides(HCurve curve, IReadOnlyList<double> corners, int i, double holds)
    {
        var at = corners[i];
        var speed = curve.Evaluate(at, 1).Spatial.Magnitude / Math.Max(Math.Abs(curve.Evaluate(at).W), double.Epsilon);
        var step = Math.Min(1e-3, Math.Max(CornerStep, speed > 0 ? 4 * holds / speed : CornerStep));
        var (below, above) = (i > 0 ? corners[i - 1] : 0, i + 1 < corners.Count ? corners[i + 1] : 1);
        return (Math.Max(0, at - Math.Min(step, (at - below) / 2)), Math.Min(1, at + Math.Min(step, (above - at) / 2)));
    }

    /// <summary>
    /// <see cref="FaceCorners"/> inside a column (not at its ends), for an end carried on by two faces or more; null for one
    /// face, or none (a taper).
    /// </summary>
    private static List<double>? InnerCorners(Section section, ImmutableArray<Face> faces, HCurve curve, FaceCache cache)
    {
        if (faces.IsDefault || faces.Length < 2)
            return null;
        var inner = FaceCorners(faces, curve, 1e-6 * Math.Max(1, section.Size), cache).Where(c => c > CornerStep && c < 1 - CornerStep).ToList();
        return inner.Count > 0 ? inner : null;
    }

    /// <summary>
    /// Where along <paramref name="curve"/> the corners (vertices) of the faces lie, those within
    /// <paramref name="holds"/> of it: each the curve's parameter nearest it, from the nearest of 64 even points by golden
    /// section between their neighbors. A face's extent along a section is bounded by its corners there, which a few even
    /// points can step over (review 9 of L5).
    /// </summary>
    private static List<double> FaceCorners(ImmutableArray<Face> faces, HCurve curve, double holds, FaceCache cache)
    {
        const int points = 64;
        var found = new List<double>();
        var even = Enumerable.Range(0, points + 1).Select(i => curve.PointAt((double)i / points)).ToArray();
        // No point of the curve is nearer a corner than the nearest even point less the longest step between two
        var step = Enumerable.Range(0, points).Max(i => even[i].DistanceTo(even[i + 1]));
        var seen = new HashSet<Shape>(ShapeComparer.Same);
        foreach (var face in faces)
            foreach (var vertex in ((Shape)face).Vertices())
            {
                if (!seen.Add(vertex))
                    continue;
                var p = vertex.Point;
                var nearest = 0;
                for (int i = 1; i <= points; i++)
                    if (even[i].DistanceTo(p) < even[nearest].DistanceTo(p))
                        nearest = i;
                if (even[nearest].DistanceTo(p) > step + holds)
                    continue;
                var (a, b) = ((double)Math.Max(0, nearest - 1) / points, (double)Math.Min(points, nearest + 1) / points);
                const double g = 0.6180339887498949;
                var (c, d) = (b - g * (b - a), a + g * (b - a));
                var (fc, fd) = (curve.PointAt(c).DistanceTo(p), curve.PointAt(d).DistanceTo(p));
                while (b - a > 1e-12)
                    if (fc <= fd)
                        (b, d, fd, c, fc) = (d, c, fc, d - g * (d - a), curve.PointAt(d - g * (d - a)).DistanceTo(p));
                    else
                        (a, c, fc, d, fd) = (c, d, fd, c + g * (b - c), curve.PointAt(c + g * (b - c)).DistanceTo(p));
                var at = (a + b) / 2;
                if (curve.PointAt(at).DistanceTo(p) <= holds)
                    found.Add(at);
            }
        // In order along the curve, corners of faces not sewn together (two vertices at one point) taken once
        found.Sort();
        var distinct = new List<double>(found.Count);
        foreach (var at in found)
            if (distinct.Count == 0 || curve.PointAt(at).DistanceTo(curve.PointAt(distinct[^1])) > 1e-3 * holds)
                distinct.Add(at);
        return distinct;
    }

    /// <summary>
    /// One column's second derivative (see <see cref="CurvatureFields"/>): interpolated at the column's Greville points,
    /// times the section's weight function (S_vv = A_vv / w where w_v = w_vv = 0), its ends the breakpoints' exactly;
    /// knots inserted in every section's curve of the column, and its derivatives, until the loft's normal curvature there
    /// is the face's within the tolerance at each knot and four points of each span, measured as the end is (the bending
    /// across and the twist together, decision 89710), so the end's own measure finds it within 0.98 of the tolerance
    /// wherever it looks; where the twist comes near the tolerance in a span refined, the column's first derivative is made
    /// afresh (<paramref name="remake"/>) on the finer spans before this field; refused once refining
    /// <see cref="Stalls"/>, or after the most rounds.
    /// </summary>
    private static void CurvatureField(Section section, int s, SectionCondition.Curvature curvature, Column column, int index, Vector3D start, Vector3D finish, FaceCache cache, Action remake)
    {
        var (before, stalled) = (double.PositiveInfinity, 0);
        // Where the proof left pieces unresolved in an earlier build of this loft (decision 90205): the spans holding them
        // halved once for each build that left one there, as the search's failing spans are
        var forced = cache.Refine?.At(s != 0, section.Hole, index);
        var forcedRound = 0;
        for (int round = 0; ; round++)
        {
            var curve = column.Curves[s];
            var basis = curve.Basis;
            var first = column.Derivatives[s]!;
            var hint = Across(section, curvature.Faces, curve.PointAt(0.5), curve.TangentAt(0.5), null, cache).Face;
            // At u: the face's bending in the loft's direction (as a scalar along the face's unit normal), the normal, and
            // the scale the tolerance is taken against
            (double Want, Vector3D Normal, double Scale, Point3D At, Form Form) Asked(double u)
            {
                var p = curve.PointAt(u);
                var sv = basis.Evaluate(first, u).Spatial / curve.Evaluate(u).W;
                var face = Across(section, curvature.Faces, p, curve.TangentAt(u), hint, cache).Face;
                var form = FormOf(face, p, section, cache);
                var want = form.Of(sv, sv);
                return (want, form.Normal, Math.Max(Math.Abs(want), sv.Dot(sv) / section.Size), p, form);
            }
            var (b0, b1) = (Asked(0), Asked(1));
            var (q0, q1) = (b0.Want * b0.Normal, b1.Want * b1.Normal);
            Vector3D Target(double u)
            {
                var (want, normal, _, _, _) = Asked(u);
                var (h0, h1) = (2 * u * u * u - 3 * u * u + 1, -2 * u * u * u + 3 * u * u);
                var blended = want * normal + h0 * (start - q0) + h1 * (finish - q1);
                // Its part along the normal exactly the face's bending
                return blended + normal * (want - blended.Dot(normal));
            }
            var greville = basis.Greville();
            var n = greville.Length;
            var lu = LoftLu.Of([.. greville.Select(u => basis.Row(u, 0))])
                ?? throw Refusal(ModelingDiagnostics.LoftInexact, "A curvature end's bending couldn't be interpolated.", [], section.Given);
            var rhs = new H4[n];
            for (int i = 0; i < n; i++)
                rhs[i] = H4.OfVector(curve.Evaluate(greville[i]).W * Target(greville[i]));
            var poles = lu.Solve(rhs);
            // The ends are the breakpoints' exactly, shared with the neighboring columns
            poles[0] = H4.OfVector(curve.Evaluate(0).W * start);
            poles[^1] = H4.OfVector(curve.Evaluate(1).W * finish);
            // Checked between the Greville points: the second derivative's part along the face's normal against its bending,
            // and the loft's own measure, the bending across and the twist together, as the end will be measured (decision
            // 89710), at the same points. Where every span passes, each is searched across (decision 89725); where one
            // fails, every span within half the tolerance is refined with it (decision 89710)
            var (values, _) = LoftBasis.DistinctKnots(basis.Knots);
            var spans = values.Length - 1;
            var (offs, twists, wheres) = (new double[spans], new double[spans], new Point3D[spans]);
            double span = 0, spanTwist = 0;
            var spanWhere = curve.PointAt(0);
            double Visit(double u)
            {
                var second = basis.Evaluate(poles, u).Spatial / curve.Evaluate(u).W;
                var asked = Asked(u);
                var off = Math.Abs(second.Dot(asked.Normal) - asked.Want) / asked.Scale;
                var (p, su, sv, suu, suv) = AtRow(curve, first, basis, u);
                var normal = su.Cross(sv).Normalized();
                var loft = new Form(normal, su, sv, suu.Dot(normal), suv.Dot(normal), second.Dot(normal));
                var compared = Compared(loft, asked.Form, su, section.Size);
                off = Math.Max(off, compared.Worst);
                spanTwist = Math.Max(spanTwist, double.IsFinite(compared.Twist) ? Math.Abs(compared.Twist) : double.PositiveInfinity);
                if (!(off <= span))
                    (span, spanWhere) = (double.IsFinite(off) ? off : double.PositiveInfinity, asked.At);
                return double.IsFinite(off) ? off : double.PositiveInfinity;
            }
            for (int a = 0; a < spans; a++)
            {
                (span, spanTwist, spanWhere) = (0, 0, curve.PointAt(values[a]));
                var (lo, hi) = (values[a], values[a + 1]);
                // At the knots too, where the loft's own measure looks (decision 89710)
                for (int m = 0; m <= 4; m++)
                    Visit(lo + (hi - lo) * m / 5);
                if (a + 1 == spans)
                    Visit(hi);
                (offs[a], twists[a], wheres[a]) = (span, spanTwist, spanWhere);
            }
            // Where every span passes at those points, each is searched across (decision 89725): five evenly spaced points
            // were found to read a sixth of the largest between them, so none is taken as far from the tolerance on them
            if (!offs.Any(x => !(x <= CurvatureRefined)))
                for (int a = 0; a < spans; a++)
                {
                    (span, spanTwist, spanWhere) = (offs[a], twists[a], wheres[a]);
                    if (SpareSearch && ProofDecides(curvature.Faces, cache))
                        SpanSearched(values[a], values[a + 1], basis.Degree, Visit);
                    else
                        PiecesSearched(values[a], values[a + 1], basis.Degree, curvature.Faces, cache, 1e-6 * Math.Max(1, section.Size),
                            u => (Across(section, curvature.Faces, curve.PointAt(u), curve.TangentAt(u), hint, cache).Face, curve.PointAt(u)), Visit);
                    (offs[a], twists[a], wheres[a]) = (span, spanTwist, spanWhere);
                }
            double worst = 0;
            var where = curve.PointAt(0);
            for (int a = 0; a < spans; a++)
                if (!(offs[a] <= worst))
                    (worst, where) = (offs[a], wheres[a]);
            var failing = offs.Select(x => !(x <= NearLimit * CurvatureTolerance)).ToList();
            if (worst <= CurvatureRefined)
            {
                var pushed = forced is null ? null
                    : Enumerable.Range(0, spans).Select(a => forced.Any(f => f.Times > forcedRound && f.U >= values[a] && f.U <= values[a + 1])).ToList();
                if (pushed is null || !pushed.Contains(true))
                {
                    column.SecondDerivatives[s] = poles;
                    return;
                }
                // A round the field passed: not counted against its rounds or stalls; the first derivative made afresh on
                // the finer spans too, as the twist may be what the proof couldn't settle
                forcedRound++;
                round--;
                Inserted(column, Failing(values, pushed), s, keepFirst: false);
                remake();
                continue;
            }
            stalled = Stalled(worst, before, stalled);
            if (round >= MostRefinements || stalled >= Stalls)
                throw Refusal(ModelingDiagnostics.LoftInexact, string.Create(CultureInfo.InvariantCulture,
                    $"Section {s + 1}'s curvature end couldn't follow its faces' bending within {CurvatureTolerance:G1} near ({where.X:G6}, {where.Y:G6}, {where.Z:G6}): it strays {worst:G3} of their curvature there{(round < MostRefinements ? ", and refining doesn't bring that down fast enough to reach it, so the loft can't be shown to follow them" : "")}."),
                    [("section", s), ("largest", worst), ("tolerance", CurvatureTolerance), ("x", where.X), ("y", where.Y), ("z", where.Z)], section.Given);
            before = worst;
            // Only the spans that fail or come near, and their neighbors, halved (decision 89710). Where the twist, which the
            // first derivative sets, comes near the tolerance in one of them, refining this field alone can't bring the
            // whole within it: the first derivative is made afresh on the finer spans too, and this field after it
            var afresh = Enumerable.Range(0, spans).Any(a => failing[a] && !(twists[a] <= NearLimit * CurvatureTolerance));
            Inserted(column, Failing(values, failing), s, keepFirst: !afresh);
            if (afresh)
                remake();
        }
    }

    /// <summary>
    /// A face's bending at p in direction x, which lies in its tangent plane: its second fundamental form II(x, x) against
    /// its unit normal there (so x's normal curvature times |x|²), and that normal; a plane's is none.
    /// </summary>
    private static (double Value, Vector3D Normal) Bending(Face face, Point3D p, Vector3D x, Section section, FaceCache cache)
    {
        var form = FormOf(face, p, section, cache);
        return (form.Of(x, x), form.Normal);
    }

    /// <summary>
    /// A surface's second fundamental form at a point: its unit normal, its first derivatives (to take vectors of its
    /// tangent plane into its parameters) and the form's coefficients against the normal; a plane's is none.
    /// </summary>
    private readonly record struct Form(Vector3D Normal, Vector3D Du, Vector3D Dv, double L, double M, double N)
    {
        /// <summary>II(a, b), a and b in the tangent plane (each taken into the parameters by least squares).</summary>
        public double Of(Vector3D a, Vector3D b)
        {
            if (L == 0 && M == 0 && N == 0)
                return 0;
            var (a1, a2) = InParameters(a);
            var (b1, b2) = InParameters(b);
            return a1 * b1 * L + (a1 * b2 + a2 * b1) * M + a2 * b2 * N;
        }

        private (double, double) InParameters(Vector3D x)
        {
            var (a, b, c) = (Du.Dot(Du), Du.Dot(Dv), Dv.Dot(Dv));
            var det = a * c - b * b;
            var (rx, ry) = (Du.Dot(x), Dv.Dot(x));
            return ((c * rx - b * ry) / det, (a * ry - b * rx) / det);
        }
    }

    /// <summary>
    /// A face's second fundamental form at p, at the parameters its normal was found at there. Refused where the face has
    /// none there (it doesn't hold p): a missing value is never taken for a plane's (review 1 of L5).
    /// </summary>
    private static Form FormOf(Face face, Point3D p, Section section, FaceCache cache)
    {
        var (normal, gap, uv) = FaceNormal(face, p, cache, 1e-6 * Math.Max(1, section.Size));
        var surface = cache.Surface(face);
        if (surface.TryGetPlane(out _))
            return new(normal, default, default, 0, 0, 0);
        if (uv is not { } at)
            throw Refusal(ModelingDiagnostics.LoftInexact, string.Create(CultureInfo.InvariantCulture,
                $"Section {section.Index + 1}'s curvature end couldn't find how a face bends at ({p.X:G6}, {p.Y:G6}, {p.Z:G6}): the point is {gap:G3} mm from it."),
                [("section", section.Index), ("x", p.X), ("y", p.Y), ("z", p.Z), ("distance", gap)], [section.Given, (Shape)face]);
        var d = surface.Derivatives(at.U, at.V, 2);
        return new(normal, d.DerivativeU, d.DerivativeV, d.DerivativeUU.Dot(normal), d.DerivativeUV.Dot(normal), d.DerivativeVV.Dot(normal));
    }

    /// <summary>
    /// The loft's form against a face's at a point of the section's edge, in the frame of the edge's unit tangent t and
    /// x = n × t in the loft's tangent plane, each over the larger of the face's largest principal curvature there and one
    /// over the section's size: the twist II(t, x) and across II(x, x) differences, the worst normal curvature
    /// difference over every direction from those two (the largest eigenvalue of the difference form with its along
    /// entry none: along the edge, both are the section's own curve's, which the loft doesn't set), and that along entry
    /// II(t, t)'s difference, reported but never refused.
    /// </summary>
    private static (double Twist, double Across, double Worst, double Along) Compared(Form loft, Form face, Vector3D tangent, double size)
    {
        var sign = face.Normal.Dot(loft.Normal) < 0 ? -1.0 : 1.0;
        var t = tangent.Normalized();
        var x = loft.Normal.Cross(t).Normalized();
        var (ftt, ftx, fxx) = (sign * face.Of(t, t), sign * face.Of(t, x), sign * face.Of(x, x));
        var principal = Math.Abs(ftt + fxx) / 2 + Math.Sqrt((ftt - fxx) * (ftt - fxx) / 4 + ftx * ftx);
        var scale = Math.Max(principal, 1 / size);
        var (twist, across) = ((loft.Of(t, x) - ftx) / scale, (loft.Of(x, x) - fxx) / scale);
        return (twist, across, Math.Abs(across) / 2 + Math.Sqrt(across * across / 4 + twist * twist), (loft.Of(t, t) - ftt) / scale);
    }

    /// <summary>How far the loft's twist strays from a face's at a point of a curvature end's section (see <see cref="Compared"/>).</summary>
    private delegate double Twisting(Point3D p, Vector3D su, Vector3D sv, Vector3D suu, Vector3D suv, Face face);

    /// <summary>
    /// A curvature end's twist measure for its tangent field (review 1 of L5): the loft's normal must turn along the
    /// section as the faces' do, so its form oblique to the edge is theirs; that is set by the first derivative alone.
    /// </summary>
    private static Twisting Twisted(Section section, FaceCache cache) => (p, su, sv, suu, suv, face) =>
    {
        // Where the row's derivatives are parallel or none (review 1 of lane FD: a face of weight 1e-2, 1e-2 across, 1e5
        // out, made su × sv exactly none), the loft's normal there isn't defined: unmeasured, so the span fails and is
        // refined as one that strays, and refused (Untwisted) if refining doesn't settle it, never an exception
        var cross = su.Cross(sv);
        if (!(cross.Magnitude > 1e-280))
            return double.PositiveInfinity;
        var normal = cross.Normalized();
        var loft = new Form(normal, su, sv, suu.Dot(normal), suv.Dot(normal), 0);
        return Math.Abs(Compared(loft, FormOf(face, p, section, cache), su, section.Size).Twist);
    };

    /// <summary>
    /// The loft's point and derivatives at a section's row from the section's curve and its first derivative field
    /// (homogeneous, its weight's derivative none), at u: S, S_u, S_v, S_uu, S_uv (The NURBS Book, eq. 4.20).
    /// </summary>
    private static (Point3D P, Vector3D Su, Vector3D Sv, Vector3D Suu, Vector3D Suv) AtRow(HCurve curve, H4[] first, LoftBasis basis, double u)
    {
        var (c0, c1, c2) = (curve.Evaluate(u), curve.Evaluate(u, 1), curve.Evaluate(u, 2));
        var (d0, d1) = (basis.Evaluate(first, u), basis.Evaluate(first, u, 1));
        var w = c0.W;
        var point = c0.Point;
        var s0 = new Vector3D(point.X, point.Y, point.Z);
        var su = (c1.Spatial - c1.W * s0) / w;
        var suu = (c2.Spatial - 2 * c1.W * su - c2.W * s0) / w;
        var sv = (d0.Spatial - d0.W * s0) / w;
        var suv = (d1.Spatial - c1.W * sv - d0.W * su - d1.W * s0) / w;
        return (point, su, sv, suu, suv);
    }

    private static ModelingException Untwisted(Section section, int s, double worst, Point3D where) =>
        Refusal(ModelingDiagnostics.LoftInexact, string.Create(CultureInfo.InvariantCulture,
            $"Section {s + 1}'s curvature end couldn't turn its surface along the section as its faces turn near ({where.X:G6}, {where.Y:G6}, {where.Z:G6}) within {CurvatureTolerance:G1}: its curvature oblique to the section strays {worst:G3} of theirs there, and refining doesn't bring it within."),
            [("section", s), ("largest", worst), ("tolerance", CurvatureTolerance), ("x", where.X), ("y", where.Y), ("z", where.Z)], section.Given);

    /// <summary>
    /// A column's surface and its first and second derivatives at (u, v), from its homogeneous poles (The NURBS Book,
    /// eq. 4.20, to second order).
    /// </summary>
    private static (Point3D S, Vector3D Su, Vector3D Sv, Vector3D Suu, Vector3D Suv, Vector3D Svv) Evaluate2(H4[,] grid, LoftBasis uBasis, LoftBasis vBasis, double u, double v)
    {
        var (us, vs) = (uBasis.Span(u), vBasis.Span(v));
        var du = uBasis.Derivatives(us, u, 2);
        var dv = vBasis.Derivatives(vs, v, 2);
        var h = new H4[3, 3];
        for (int a = 0; a <= uBasis.Degree; a++)
            for (int b = 0; b <= vBasis.Degree; b++)
            {
                var pole = grid[us - uBasis.Degree + a, vs - vBasis.Degree + b];
                for (int k = 0; k <= 2; k++)
                    for (int l = 0; k + l <= 2; l++)
                        h[k, l] += (du[k, a] * dv[l, b]) * pole;
            }
        var w = h[0, 0].W;
        var point = h[0, 0].Point;
        var s0 = new Vector3D(point.X, point.Y, point.Z);
        var su = (h[1, 0].Spatial - h[1, 0].W * s0) / w;
        var sv = (h[0, 1].Spatial - h[0, 1].W * s0) / w;
        var suu = (h[2, 0].Spatial - 2 * h[1, 0].W * su - h[2, 0].W * s0) / w;
        var suv = (h[1, 1].Spatial - h[1, 0].W * sv - h[0, 1].W * su - h[1, 1].W * s0) / w;
        var svv = (h[0, 2].Spatial - 2 * h[0, 1].W * sv - h[0, 2].W * s0) / w;
        return (point, su, sv, suu, suv, svv);
    }

    /// <summary>
    /// <see cref="CurvatureFromRequested(Section, ImmutableArray{Face}, Column[], double, FaceCache, EndProof)"/> over every loop, each
    /// loop's columns against its own section (<paramref name="loopSection"/>; null for one loop).
    /// </summary>
    /// <remarks>
    /// Then proved (decision 90201, <see cref="ColumnsProved"/>): the largest of the proof's samples joins the search's;
    /// where the proof couldn't settle a piece and nothing measured is past the tolerance, the loft is refused with
    /// loft-not-proved, naming the place. Proved is false where a face isn't read (its pieces are searched only).
    /// </remarks>
    private static (double Largest, Point3D At, double Along, Point3D AlongAt, bool Proved, double Bound) CurvatureFromRequested(Section section, ImmutableArray<Face> faces, Column[] columns, double v, double band, FaceCache cache, Func<Column, Section>? loopSection)
    {
        var proof = new EndProof { Origin = new Vector3D(section.Centroid.X, section.Centroid.Y, section.Centroid.Z), Band = band };
        var (largest, at, along, alongAt) = (0.0, section.Centroid, 0.0, section.Centroid);
        IEnumerable<Grouped> groups = loopSection is null ? [new Grouped(section, columns)] : columns.GroupBy(loopSection).Select(g => new Grouped(g.Key, [.. g]));
        foreach (var group in groups)
        {
            var here = CurvatureFromRequested(group.Section, faces, group.Columns, v, cache, proof);
            if (!(here.Largest <= largest))
                (largest, at) = (here.Largest, here.At);
            if (!(here.Along <= along))
                (along, alongAt) = (here.Along, here.AlongAt);
        }
        // Unresolved where a finer field would bring the bound down, or a point found past the tolerance that the search
        // missed: the places refined and the loft built again, a bounded number of times (decision 90205), before it is
        // refused (loft-not-proved, or loft-inexact)
        if ((proof.Exceeded || proof.Unresolved is not null && proof.Refinable) && cache.Refine is { Last: false } && proof.Places.Count > 0)
            throw new ProofUnresolved(proof.Places);
        // Out of the loft's time for its proofs (decision 90211): refused, saying the limit and how to raise it
        if (proof is { OutOfTime: true, Unresolved: { } late } && largest <= CurvatureTolerance && cache.Refine?.Clock is { } clock)
            throw Refusal(ModelingDiagnostics.LoftNotProved, string.Create(CultureInfo.InvariantCulture,
                $"Section {section.Index + 1}'s curvature end couldn't be proved to bend as its faces do within {CurvatureTolerance:G1}: the proof reached the loft's time limit of {clock.Limit.TotalSeconds:0.###} s near ({late.X:G6}, {late.Y:G6}, {late.Z:G6}) before it finished. No point measured strays past the tolerance (the largest {largest:G3}), but the loft can't be shown to follow its faces in that time, so it is refused. Raise ModelLoftOptions.TimeLimit (Timeout.InfiniteTimeSpan for none) to let the proof finish."),
                [("section", section.Index), ("x", late.X), ("y", late.Y), ("z", late.Z), ("largest", largest), ("tolerance", CurvatureTolerance), ("time-limit", clock.Limit.TotalSeconds), ("pieces", proof.Pieces)], section.Given);
        if (proof.Unresolved is { } place && largest <= CurvatureTolerance)
            throw Refusal(ModelingDiagnostics.LoftNotProved, string.Create(CultureInfo.InvariantCulture,
                $"Section {section.Index + 1}'s curvature end couldn't be proved to bend as its faces do within {CurvatureTolerance:G1} near ({place.X:G6}, {place.Y:G6}, {place.Z:G6}): {proof.UnresolvedWhy}. No point measured strays past the tolerance (the largest {largest:G3}), but the loft can't be shown to follow its faces there, so it is refused.{FootAdvice(proof)}"),
                [("section", section.Index), ("x", place.X), ("y", place.Y), ("z", place.Z), ("largest", largest), ("tolerance", CurvatureTolerance), ("bound", proof.UnresolvedBound), ("pieces", proof.Pieces)], section.Given);
        return (largest, at, along, alongAt, proof.Proved && largest <= CurvatureTolerance, proof.Bound);
    }

    private readonly record struct Grouped(Section Section, Column[] Columns);

    /// <summary>
    /// What the user can do where loft-not-proved's first unresolved piece is one whose foot on the face couldn't be
    /// placed (<see cref="FootUnplaced"/>; decision 90213's class): the section off a face whose parameter runs very
    /// unevenly there (a near stop of its stretch). Since decision 90215 a section within the hold of a B-spline or Bézier
    /// face is brought onto it (within 1e-4 of the hold, where the proof places the foot: stage 9 measured 1e-3 of the hold
    /// proved on the hardest faces), so this is reached only where the section wasn't moved there: a piece whose runs
    /// aren't all on such faces, or whose fit onto the face didn't settle. No measured refusal carries it (round 11: the G2
    /// probe's 64, the parabolic, lift and sizing sweeps, the seam and rational families, M1); pieces still meet
    /// <see cref="FootUnplaced"/> inside the proof (383 in the families) and are halved and proved.
    /// </summary>
    private static string FootAdvice(EndProof proof) => proof.UnresolvedWhy.StartsWith(FootUnplaced, StringComparison.Ordinal)
        ? " This typically comes of the section lying off the face, on a stretch where the face's parameter runs very unevenly, where the proof can't place the face's nearest points closely enough; the loft brings a section within its tolerance onto a B-spline or Bézier face, but couldn't here. Putting the section on the face, or giving a face whose parameter runs more evenly there, may let it be proved."
        : "";

    /// <summary>
    /// How closely a Curvature end's surfaces bend as its faces do, searched across every span of each column
    /// (<see cref="SpanSearched"/>, decision 89725): at each point, the loft's second fundamental form from its own
    /// derivatives against the face's (the face the column carries on), in every direction it sets
    /// (<see cref="Compared"/>). The largest, and
    /// where; and the largest difference along the section's edge, which the loft doesn't set, and where.
    /// </summary>
    private static (double Largest, Point3D At, double Along, Point3D AlongAt) CurvatureFromRequested(Section section, ImmutableArray<Face> faces, Column[] columns, double v, FaceCache cache, EndProof proof)
    {
        double largest = 0, along = 0, span = 0;
        var (at, alongAt, spanAt) = (section.Centroid, section.Centroid, section.Centroid);
        var decides = SpareSearch && ProofDecides(faces, cache);
        if (decides)
            cache.SearchSpared[v == 0 ? 0 : 1] = true;
        foreach (var column in columns)
        {
            if (column.Collapsed.Length > 0 && column.Collapsed[v == 0 ? 0 : ^1])
                continue;
            var middle = Evaluate2(column.Grid, column.Basis, column.VBasis, 0.5, v);
            var hint = Across(section, faces, middle.S, middle.Su, null, cache).Face;
            var holds = 1e-6 * Math.Max(1, section.Size);
            // Another face holds the point, for the along term, within a millionth of the section's size: relative, as the
            // far-origin gate is (review 7's NIT), but never under the edges' own tolerance, within which every face beside
            // a section's edge holds it
            var alongHolds = Math.Max(1e-6 * section.Size, EdgeTolerance);
            // At a knot the loft is taken from one side and the section's curve may break there (a C1 joint of its own,
            // where its curvature along itself jumps), so the along term is taken against whichever face holding the
            // point agrees best: the one on the loft's side (review 3 of L5). The difference across and oblique to the
            // section, which is refused, is taken as everywhere else
            double Visit(double u, bool knot = false)
            {
                var (p, su, sv, suu, suv, svv) = Evaluate2(column.Grid, column.Basis, column.VBasis, u, v);
                var normal = su.Cross(sv).Normalized();
                var loft = new Form(normal, su, sv, suu.Dot(normal), suv.Dot(normal), svv.Dot(normal));
                var face = Across(section, faces, p, su, hint, cache).Face;
                var compared = Compared(loft, FormOf(face, p, section, cache), su, section.Size);
                if (!(compared.Worst <= span))
                    (span, spanAt) = (double.IsFinite(compared.Worst) ? compared.Worst : double.PositiveInfinity, p);
                var edge = Math.Abs(compared.Along);
                // At a knot, and anywhere the along term is off (the search can come within the faces' hold of a joint
                // inside a span, where either face holds the point: review 6 of L5)
                if (knot || !(edge <= 1e-6))
                    foreach (var other in Carried(section, faces, p, alongHolds, cache))
                        if (!SameFace(other, face) && FaceNormal(other, p, cache, alongHolds) is { Gap: var gap } && gap <= alongHolds)
                            edge = Math.Min(edge, Math.Abs(Compared(loft, FormOf(other, p, section, cache), su, section.Size).Along));
                if (!(edge <= along))
                    (along, alongAt) = (double.IsFinite(edge) ? edge : double.PositiveInfinity, p);
                return double.IsFinite(compared.Worst) ? compared.Worst : double.PositiveInfinity;
            }
            var (knots, _) = LoftBasis.DistinctKnots(column.Basis.Knots);
            for (int a = 0; a + 1 < knots.Length; a++)
            {
                span = 0;
                var (lo, hi) = (knots[a], knots[a + 1]);
                // Searched across every span, whatever a few points read: the measure is the loft's last word on the end,
                // and between evenly spaced points it was found up to six times larger (reviews 5 and 6 of L5, decision 89725)
                // Where the search is spared and the proof decides the end (every face read), the span's own points: the proof
                // bounds every point after, and refuses a point past the tolerance the search would have found (decision 90206)
                if (decides)
                    SpanSearched(lo, hi, column.Basis.Degree, u => Visit(u, knot: u == lo || u == hi));
                else
                    PiecesSearched(lo, hi, column.Basis.Degree, faces, cache, holds, u =>
                    {
                        var (p, su, _, _, _, _) = Evaluate2(column.Grid, column.Basis, column.VBasis, u, v);
                        return (Across(section, faces, p, su, hint, cache).Face, p);
                    }, u => Visit(u, knot: u == lo || u == hi));
                if (!(span <= largest))
                    (largest, at) = (span, spanAt);
            }
        }
        // The final word (decision 90201): proved at every point, where the search found nothing past the tolerance; a
        // point the proof measured past it is the largest
        if (largest <= CurvatureTolerance)
        {
            ColumnsProved(section, faces, columns, v, cache, proof);
            if (proof.Exceeded && !(proof.Sampled <= largest))
                (largest, at) = (proof.Sampled, proof.SampledAt);
        }
        return (largest, at, along, alongAt);
    }
}
