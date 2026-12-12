using System.Collections.Immutable;
using System.Globalization;

namespace Kerf.Modeling;

// The loft's tapered and curvature-continuous ends (L5, decisions 89701 to 89706): the leaning planes a taper follows,
// the second derivative a Curvature end asks, and the measure of how closely the loft bends as the faces do.
internal static partial class ControlledLoft
{
    // How closely a Curvature end must follow its faces' bending across the section: the difference in normal curvature
    // over the larger of the face's curvature and one over the section's size (decision 89706)
    private const double CurvatureTolerance = 1e-6;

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
    private static void CurvatureFields(Section section, int s, int row, SectionCondition.Curvature curvature, Column[] columns, Point3D[,] points, FaceCache cache)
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
            var bendBefore = Bending(before, p, sv, cache);
            var bendAfter = Bending(after, p, sv, cache);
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
            CurvatureField(section, s, curvature, columns[j], atBreak[j], atBreak[open ? j + 1 : (j + 1) % count], cache);
    }

    private static bool SameFace(Face a, Face b) => ShapeComparer.Same.Equals((Shape)a, (Shape)b);

    /// <summary>
    /// One column's second derivative (see <see cref="CurvatureFields"/>): interpolated at the column's Greville points,
    /// times the section's weight function (S_vv = A_vv / w where w_v = w_vv = 0), its ends the breakpoints' exactly;
    /// knots inserted in every section's curve of the column, and its derivatives, until the loft's normal curvature there
    /// is the face's within the tolerance at four points of each span.
    /// </summary>
    private static void CurvatureField(Section section, int s, SectionCondition.Curvature curvature, Column column, Vector3D start, Vector3D finish, FaceCache cache)
    {
        for (int round = 0; ; round++)
        {
            var curve = column.Curves[s];
            var basis = curve.Basis;
            var first = column.Derivatives[s]!;
            var hint = Across(section, curvature.Faces, curve.PointAt(0.5), curve.TangentAt(0.5), null, cache).Face;
            // At u: the face's bending in the loft's direction (as a scalar along the face's unit normal), the normal, and
            // the scale the tolerance is taken against
            (double Want, Vector3D Normal, double Scale, Point3D At) Asked(double u)
            {
                var p = curve.PointAt(u);
                var sv = basis.Evaluate(first, u).Spatial / curve.Evaluate(u).W;
                var face = Across(section, curvature.Faces, p, curve.TangentAt(u), hint, cache).Face;
                var (want, normal) = Bending(face, p, sv, cache);
                return (want, normal, Math.Max(Math.Abs(want), sv.Dot(sv) / section.Size), p);
            }
            var (b0, b1) = (Asked(0), Asked(1));
            var (q0, q1) = (b0.Want * b0.Normal, b1.Want * b1.Normal);
            Vector3D Target(double u)
            {
                var (want, normal, _, _) = Asked(u);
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
            // Checked between the Greville points: the second derivative's part along the face's normal against its bending
            var (values, _) = LoftBasis.DistinctKnots(basis.Knots);
            double worst = 0;
            var where = curve.PointAt(0);
            for (int a = 0; a + 1 < values.Length; a++)
                for (int m = 1; m <= 4; m++)
                {
                    var u = values[a] + (values[a + 1] - values[a]) * m / 5;
                    var second = basis.Evaluate(poles, u).Spatial / curve.Evaluate(u).W;
                    var asked = Asked(u);
                    var off = Math.Abs(second.Dot(asked.Normal) - asked.Want) / asked.Scale;
                    if (!(off <= worst))
                        (worst, where) = (double.IsFinite(off) ? off : double.PositiveInfinity, asked.At);
                }
            if (worst <= CurvatureTolerance)
            {
                column.SecondDerivatives[s] = poles;
                return;
            }
            if (round >= MostRefinements)
                throw Refusal(ModelingDiagnostics.LoftInexact, string.Create(CultureInfo.InvariantCulture,
                    $"Section {s + 1}'s curvature end couldn't follow its faces' bending within {CurvatureTolerance:G1} near ({where.X:G6}, {where.Y:G6}, {where.Z:G6}): it strays {worst:G3} of their curvature there."),
                    [("section", s), ("largest", worst), ("tolerance", CurvatureTolerance), ("x", where.X), ("y", where.Y), ("z", where.Z)], section.Given);
            Halved(column, values, s, keepFirst: true);
        }
    }

    /// <summary>
    /// A face's bending at p in direction x, which lies in its tangent plane: its second fundamental form II(x, x) against
    /// its unit normal there (so x's normal curvature times |x|²), and that normal; a plane's is none.
    /// </summary>
    private static (double Value, Vector3D Normal) Bending(Face face, Point3D p, Vector3D x, FaceCache cache)
    {
        var (normal, _) = FaceNormal(face, p, cache);
        var surface = face.ToSurface().ValueOrFailure();
        if (surface.TryGetPlane(out _) || !cache.Last.TryGetValue(face, out var uv))
            return (0, normal);
        var d = surface.Derivatives(uv.U, uv.V, 2);
        var (fu, fv) = (d.DerivativeU, d.DerivativeV);
        // x in the face's parameters, by least squares (it lies in the tangent plane to the tolerance)
        var (a, b, c) = (fu.Dot(fu), fu.Dot(fv), fv.Dot(fv));
        var det = a * c - b * b;
        var (rx, ry) = (fu.Dot(x), fv.Dot(x));
        var (alpha, beta) = ((c * rx - b * ry) / det, (a * ry - b * rx) / det);
        var value = alpha * alpha * d.DerivativeUU.Dot(normal) + 2 * alpha * beta * d.DerivativeUV.Dot(normal) + beta * beta * d.DerivativeVV.Dot(normal);
        return (value, normal);
    }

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
    /// <see cref="CurvatureDifference(Section, ImmutableArray{Face}, Column[], double, FaceCache)"/> over every loop, each
    /// loop's columns against its own section (<paramref name="loopSection"/>; null for one loop).
    /// </summary>
    private static (double Largest, Point3D At) CurvatureDifference(Section section, ImmutableArray<Face> faces, Column[] columns, double v, FaceCache cache, Func<Column, Section>? loopSection)
    {
        if (loopSection is null)
            return CurvatureDifference(section, faces, columns, v, cache);
        var (largest, at) = (0.0, section.Centroid);
        foreach (var group in columns.GroupBy(loopSection))
        {
            var (here, where) = CurvatureDifference(group.Key, faces, [.. group], v, cache);
            if (!(here <= largest))
                (largest, at) = (here, where);
        }
        return (largest, at);
    }

    /// <summary>
    /// How closely a Curvature end's surfaces bend as its faces do, at nine points across each column: at each, the loft's
    /// normal curvature in its tangent plane square to the section's edge, against the face's in the same direction (the
    /// face the column carries on), over the larger of the face's and one over the section's size. The largest, and where.
    /// </summary>
    private static (double Largest, Point3D At) CurvatureDifference(Section section, ImmutableArray<Face> faces, Column[] columns, double v, FaceCache cache)
    {
        double largest = 0;
        var at = section.Centroid;
        foreach (var column in columns)
        {
            if (column.Collapsed.Length > 0 && column.Collapsed[v == 0 ? 0 : ^1])
                continue;
            var middle = Evaluate2(column.Grid, column.Basis, column.VBasis, 0.5, v);
            var hint = Across(section, faces, middle.S, middle.Su, null, cache).Face;
            for (int m = 0; m <= 8; m++)
            {
                var (p, su, sv, suu, suv, svv) = Evaluate2(column.Grid, column.Basis, column.VBasis, m / 8.0, v);
                var normal = su.Cross(sv).Normalized();
                var x = normal.Cross(su).Normalized();
                // x in the surface's parameters
                var (a, b, c) = (su.Dot(su), su.Dot(sv), sv.Dot(sv));
                var det = a * c - b * b;
                var (rx, ry) = (su.Dot(x), sv.Dot(x));
                var (alpha, beta) = ((c * rx - b * ry) / det, (a * ry - b * rx) / det);
                var loft = alpha * alpha * suu.Dot(normal) + 2 * alpha * beta * suv.Dot(normal) + beta * beta * svv.Dot(normal);
                var face = Across(section, faces, p, su, hint, cache).Face;
                var (bend, faceNormal) = Bending(face, p, x, cache);
                if (faceNormal.Dot(normal) < 0)
                    bend = -bend;
                var off = Math.Abs(loft - bend) / Math.Max(Math.Abs(bend), 1 / section.Size);
                if (!(off <= largest))
                    (largest, at) = (double.IsFinite(off) ? off : double.PositiveInfinity, p);
            }
        }
        return (largest, at);
    }
}
