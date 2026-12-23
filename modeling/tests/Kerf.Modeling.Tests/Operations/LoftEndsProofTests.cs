// A Curvature end proved at every point of its section, not only where it is searched (decisions 3207 to 3209): on
// planes, spheres, cylinders, cones and tori in closed form, at scales 1e-3, 1 and 1e4, and 1e-3 and 1 at 1e5 from the origin, each
// bound at least what an independent measure finds at 1,001 points of each edge (5,001 in the PR's runs) (the face's form at its own projected
// foot, in closed form where the face's geometry is known (spheres, cylinders, cones, tori, the parabolic Bézier faces), else
// from the surfaces' own evaluators) less that measure's own rounding allowance, and within the tolerance.
using Kerf.Construction;
using Kerf.Measurement;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class LoftEndsProofTests
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static readonly Vector3D Up = new(0, 0, 1);

    private static Wire CircleAt(Point3D c, double r) =>
        ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(c, new Vector3D(1, 0, 0), Up), r)).Value]).Value;

    private static Wire RectAt(Point3D c, double w, double h) =>
        ShapeFactory.Polygon([P(c.X + w / 2, c.Y + h / 2, c.Z), P(c.X - w / 2, c.Y + h / 2, c.Z), P(c.X - w / 2, c.Y - h / 2, c.Z), P(c.X + w / 2, c.Y - h / 2, c.Z)], closed: true).Value;

    // A part cut by a plane: the part above it, and the cut face's outer wire
    internal static (List<Face> Faces, Wire Cut) Cut(Part part, Point3D origin, Vector3D normal)
    {
        var above = Split(part, Frame3D.At(origin, normal.Cross(new Vector3D(0, 1, 0)).Magnitude > 1e-9 ? normal.Cross(new Vector3D(0, 1, 0)) : new Vector3D(1, 0, 0), normal), Keep.Top).Value;
        var n = normal.Normalized();
        var cut = above.Faces().Where(f => f.ToSurface().Value.TryGetPlane(out var pl)
            && Math.Abs(pl.Axis.Direction.X * n.X + pl.Axis.Direction.Y * n.Y + pl.Axis.Direction.Z * n.Z) > 1 - 1e-9
            && Math.Abs((f.Center() - origin).Dot(n)) < 1e-6 * (1 + origin.DistanceTo(P(0, 0, 0))))
            .OrderByDescending(f => f.OuterWire().Value.Edges().Sum(e => e.Length)).First();
        return (above.Faces().ToList(), cut.OuterWire().Value);
    }

    /// <summary>A section's size as the loft takes it: its furthest point from its centre (here of 400 points an edge).</summary>
    internal static double SizeOf(Wire section)
    {
        var points = section.Edges().SelectMany(e => Enumerable.Range(0, 400).Select(i => e.PositionAt(i / 400.0))).ToList();
        var centre = new Point3D(points.Average(q => q.X), points.Average(q => q.Y), points.Average(q => q.Z));
        return points.Max(q => q.DistanceTo(centre));
    }

    /// <summary>
    /// What the proof bounds, measured independently at <paramref name="points"/> + 1 points of each edge of the section:
    /// the loft's face and the face its run carries on (decision 3279, from <paramref name="runs"/>: the run whose stretch
    /// holds the point, or either run's where the point lies within a step of their joint, the lesser), each form from its
    /// own surface at its own projected foot, in the frame of the edge's tangent t and x = n × t; the larger eigenvalue's
    /// size of the twist and across differences' form (the along entry none, decision 3260) over the larger of the face's
    /// largest principal curvature and one over <paramref name="size"/>. With no runs (one face), that face.
    /// Also the measure's own rounding allowance (decision 3214; the largest over the points measured): the proof bounds
    /// the true value, and since 3214 can bound it closer than this double measure reads it (box ends 6.8e-29 against
    /// 5.8e-17), so a bound is compared with a measured value plus this allowance. Derived from the measure's arithmetic:
    /// each form entry is Σ x_a·y_b·(S_ab·n) with (x_1, x_2) from the metric's inverse, so its rounding is within a few
    /// units in the last place of M = Σ |x_a||y_b||S_ab| (the derivatives' full size, not their normal part, which
    /// cancels) times the metric's conditioning κ = (ac + b²)/(ac − b²); and the evaluator's S_ab are sums of poles of
    /// the coordinates' size, so where they cancel (a flat face: S_ab·n about 0) their rounding is of that size over the
    /// section's squared, (|p| + size)/size² in curvature (p the point in the measure's frame). The measured value is at
    /// most |dxx| + |dtx|, so its rounding is within the four entries' (loft and face, across and twist) over the
    /// denominator. <see cref="AllowanceUlps"/> units of that sum: a few hundred u of the curvatures involved, scaled
    /// with them (about 1e-13 relative), not a flat absolute figure.
    /// </summary>
    internal static double Independent(Shape loft, IEnumerable<Face> faces, Wire section, double size, int points = 1000, IReadOnlyList<LoftReport.EndRun>? runs = null, Vector3D by = default, ClosedForm? exact = null)
        => IndependentWithAllowance(loft, faces, section, size, points, runs, by, exact).Worst;

    /// <summary>
    /// A face's surface in closed form (review 1's S3): F(x) = 0 for x the point less <paramref name="Centre"/>, with F's
    /// gradient and Hessian (<c>Hessian(x, a, b)</c> = aᵀ∇²F(x)b). Its normal is ∇F/|∇F| and its second fundamental form
    /// on tangent vectors −aᵀ∇²F b/|∇F|, so the independent measure needn't read the face's own derivatives (the
    /// evaluator, ill-conditioned on high-degree Bézier faces, that it should check rather than lean on).
    /// </summary>
    internal sealed record ClosedForm(Point3D Centre, Func<Vector3D, double> F, Func<Vector3D, Vector3D> Gradient, Func<Vector3D, Vector3D, Vector3D, double> Hessian)
    {
        public static ClosedForm Sphere(Point3D centre, double r) => new(centre, x => x.Dot(x) - r * r, x => x * 2, (x, a, b) => 2 * a.Dot(b));

        /// <summary>About the z axis through the centre.</summary>
        public static ClosedForm Cylinder(Point3D centre, double r) =>
            new(centre, x => x.X * x.X + x.Y * x.Y - r * r, x => new Vector3D(2 * x.X, 2 * x.Y, 0), (x, a, b) => 2 * (a.X * b.X + a.Y * b.Y));

        /// <summary>About the z axis through its apex, its radius <paramref name="k"/>·|z|.</summary>
        public static ClosedForm Cone(Point3D apex, double k) =>
            new(apex, x => x.X * x.X + x.Y * x.Y - k * k * x.Z * x.Z, x => new Vector3D(2 * x.X, 2 * x.Y, -2 * k * k * x.Z), (x, a, b) => 2 * (a.X * b.X + a.Y * b.Y - k * k * a.Z * b.Z));

        /// <summary>About the z axis: (|x|² + R² − r²)² − 4R²(x² + y²).</summary>
        public static ClosedForm Torus(Point3D centre, double major, double minor) => new(centre,
            x => Math.Pow(x.Dot(x) + major * major - minor * minor, 2) - 4 * major * major * (x.X * x.X + x.Y * x.Y),
            x => x * (4 * (x.Dot(x) + major * major - minor * minor)) - new Vector3D(x.X, x.Y, 0) * (8 * major * major),
            (x, a, b) => 4 * (x.Dot(x) + major * major - minor * minor) * a.Dot(b) + 8 * a.Dot(x) * b.Dot(x) - 8 * major * major * (a.X * b.X + a.Y * b.Y));

        /// <summary>z = y²/(25s): <see cref="Bunched"/>'s face with no bump, whatever its power and weights, at scale s.</summary>
        public static ClosedForm Parabolic(Point3D centre, double s) =>
            new(centre, x => x.Y * x.Y / (25 * s) - x.Z, x => new Vector3D(0, 2 * x.Y / (25 * s), -1), (x, a, b) => 2 / (25 * s) * a.Y * b.Y);
    }

    /// <summary>
    /// A foot on a loft's face put on the face's edge where it lies beside it (decision 3222): each parameter within 1e-6
    /// of its range from a finite bound of the face's parameter domain (its <c>Bounds</c>) is put on that bound. A foot found to 1e-10 of the size lies
    /// up to about 1e-9 of the parameter inside the face, and where a Curvature end's tangent is short (a small weight) the
    /// curvature across the section changes about as 1/w³ per unit distance from it: read there, the measure saw the face
    /// beside the end (1.5e-5 at w = 0.01 and scale 1e-3, where the exact value on the edge is 6e-12), not the edge where
    /// G2 is claimed and proved. The independent measures (this one, and the loft's own in-path check of a shortened end)
    /// share this rule.
    /// </summary>
    internal static (double U, double V) OnEdge((Kerf.Geometry.Interval U, Kerf.Geometry.Interval V) bounds, double u, double v)
    {
        var (bu, bv) = bounds;
        static double On(double x, Kerf.Geometry.Interval range)
        {
            if (!double.IsFinite(range.Minimum) || !double.IsFinite(range.Maximum))
                return x;
            var share = 1e-6 * (range.Maximum - range.Minimum);
            return Math.Abs(x - range.Minimum) <= share ? range.Minimum : Math.Abs(x - range.Maximum) <= share ? range.Maximum : x;
        }
        return (On(u, bu), On(v, bv));
    }

    /// <summary>The units in the last place, of the forms' magnitudes, allowed for the independent measure's rounding.</summary>
    internal const double AllowanceUlps = 256;

    /// <inheritdoc cref="Independent"/>
    internal static (double Worst, double Allowance) IndependentWithAllowance(Shape loft, IEnumerable<Face> faces, Wire section, double size, int points = 1000, IReadOnlyList<LoftReport.EndRun>? runs = null, Vector3D by = default, ClosedForm? exact = null)
    {
        // Feet found to 1e-10 of the size: ParametersOf's default (1e-7 mm) is 1e-4 of a 1e-3 section, which read 1.4e-7 at
        // s = 1e-6 where the true value is 4e-13 (review 1's S3). Not 1e-12: far out (the box's sides at 1e-3, 1e5 out) the
        // feet then follow the faces' stored rounding and read 3.9e-13 against a true 6e-16, past the rounding allowance
        var footing = 1e-10 * size;
        // The closed form's centre in the measure's frame (moved by `by` far from the origin; the sum exact where they are
        // close, as there)
        var centre = exact is null ? default : new Vector3D(exact.Centre.X + by.X, exact.Centre.Y + by.Y, exact.Centre.Z + by.Z);
        double worst = 0, allowance = 0;
        var measured = 0;
        var sides = loft.Faces().Where(f => !f.ToSurface().Value.TryGetPlane(out _)).ToList();
        var targets = faces.ToList();
        var hold = 1e-6 * Math.Max(1, size);
        foreach (var edge in section.Edges())
        {
            var samples = Enumerable.Range(0, points + 1).Select(i => edge.PositionAt(i / (double)points)).ToArray();
            // Each run on this edge: its ends' places among the samples (its ends within the hold of the edge's polyline)
            var onEdge = new List<(int Face, int Lo, int Hi)>();
            foreach (var run in runs ?? [])
            {
                var (from, to) = (run.From + by, run.To + by);
                (int At, double Distance) Place(Point3D q)
                {
                    var (at, best) = (0, double.PositiveInfinity);
                    for (int i = 0; i <= points; i++)
                        if (samples[i].DistanceTo(q) < best)
                            (at, best) = (i, samples[i].DistanceTo(q));
                    var step = Enumerable.Range(Math.Max(0, at - 1), Math.Min(points, at + 1) - Math.Max(0, at - 1)).Select(i => samples[i].DistanceTo(samples[i + 1])).DefaultIfEmpty(0).Max();
                    return (at, best - step);
                }
                var (a, b) = (Place(from), Place(to));
                // A run from a point back to it is the whole of a closed edge
                if (a.Distance <= hold && b.Distance <= hold)
                    onEdge.Add(from.DistanceTo(to) <= hold && samples[0].DistanceTo(samples[^1]) <= hold ? (run.Face, 0, points) : (run.Face, Math.Min(a.At, b.At), Math.Max(a.At, b.At)));
            }
            for (int i = 0; i <= points; i++)
            {
                var p = samples[i];
                var tangent = edge.TangentAt(i / (double)points);
                (Func<Vector3D, Vector3D, double> Form, Vector3D Normal, double Gap, Func<Vector3D, Vector3D, double> Size, Point3D Foot) At(Face f, Point3D q, bool target = false)
                {
                    var (uv, gap) = f.ParametersOf(q, footing);
                    var surface = f.ToSurface().Value;
                    var (fu, fv) = (uv.X, uv.Y);
                    // On the loft's edge, not beside it (decision 3222)
                    if (!target)
                        (fu, fv) = OnEdge(surface.Bounds, fu, fv);
                    var d = surface.Derivatives(fu, fv, 2);
                    if (target && exact is not null && !surface.TryGetPlane(out _))
                    {
                        // The foot on the closed form: the face's own foot, two Newton steps onto F = 0; that it lies within
                        // 1e-9 of the size of it checks the closed form is the face's
                        var y0 = new Vector3D(d.Point.X, d.Point.Y, d.Point.Z) - centre;
                        var y = y0;
                        for (int k = 0; k < 2; k++)
                        {
                            var gk = exact.Gradient(y);
                            y -= gk * (exact.F(y) / gk.Dot(gk));
                        }
                        Assert.True((y - y0).Magnitude <= 1e-9 * size, $"the closed form is {(y - y0).Magnitude:G3} off the face");
                        var grad = exact.Gradient(y);
                        var length = grad.Magnitude;
                        var normal = grad * (1 / length);
                        Vector3D Tangent(Vector3D a) => a - normal * a.Dot(normal);
                        double Exact(Vector3D a, Vector3D b) => -exact.Hessian(y, Tangent(a), Tangent(b)) / length;
                        double ExactSize(Vector3D a, Vector3D b) => (Math.Abs(exact.Hessian(y, Tangent(a), Tangent(a))) + Math.Abs(exact.Hessian(y, Tangent(b), Tangent(b))) + Math.Abs(exact.Hessian(y, Tangent(a), Tangent(b)))) / length;
                        return (Exact, normal, gap, ExactSize, d.Point);
                    }
                    var nd = surface.Normal(fu, fv);
                    var n = new Vector3D(nd.X, nd.Y, nd.Z);
                    var (a, b, c) = (d.DerivativeU.Dot(d.DerivativeU), d.DerivativeU.Dot(d.DerivativeV), d.DerivativeV.Dot(d.DerivativeV));
                    var det = a * c - b * b;
                    (double, double) In(Vector3D x)
                    {
                        var (rx, ry) = (d.DerivativeU.Dot(x), d.DerivativeV.Dot(x));
                        return ((c * rx - b * ry) / det, (a * ry - b * rx) / det);
                    }
                    double Form(Vector3D x, Vector3D y)
                    {
                        var ((x1, x2), (y1, y2)) = (In(x), In(y));
                        return x1 * y1 * d.DerivativeUU.Dot(n) + (x1 * y2 + x2 * y1) * d.DerivativeUV.Dot(n) + x2 * y2 * d.DerivativeVV.Dot(n);
                    }
                    // The size Form's rounding is taken from: Σ |x_a||y_b||S_ab| times the metric's conditioning
                    double Size(Vector3D x, Vector3D y)
                    {
                        var ((x1, x2), (y1, y2)) = (In(x), In(y));
                        var kappa = (a * c + b * b) / det;
                        return kappa * (Math.Abs(x1 * y1) * d.DerivativeUU.Magnitude + (Math.Abs(x1 * y2) + Math.Abs(x2 * y1)) * d.DerivativeUV.Magnitude
                            + Math.Abs(x2 * y2) * d.DerivativeVV.Magnitude);
                    }
                    return (Form, n, gap, Size, d.Point);
                }
                foreach (var side in sides)
                {
                    // The loft's edge is within the hold of the section given: where the loft brought the section onto its
                    // faces (decision 3221) it lies up to the hold off it, and is measured there, against the faces at its foot
                    var l = At(side, p);
                    if (!(l.Gap < hold))
                        continue;
                    // The run's face: strictly inside a run's stretch, its face alone; at a joint (a sample at a run's end), the
                    // faces of the runs either side
                    var inside = onEdge.Where(r => i > r.Lo && i < r.Hi).Select(r => r.Face).Distinct().ToList();
                    var carried = runs is null ? Enumerable.Range(0, targets.Count).ToList()
                        : inside.Count > 0 ? inside : onEdge.Where(r => i >= r.Lo && i <= r.Hi).Select(r => r.Face).Distinct().ToList();
                    var held = carried.Select(k => (Face: targets[k], At: At(targets[k], l.Foot, true))).Where(t => t.At.Gap < hold).ToList();
                    if (held.Count == 0)
                        continue;
                    // At a corner the side beyond it holds the point too, the edge running square into it: not its edge
                    var along = tangent - l.Normal * tangent.Dot(l.Normal);
                    if (!(along.Magnitude > 0.5 * tangent.Magnitude))
                        continue;
                    var t = along.Normalized();
                    var x = l.Normal.Cross(t).Normalized();
                    double Difference((Func<Vector3D, Vector3D, double> Form, Vector3D Normal, double Gap, Func<Vector3D, Vector3D, double> Size, Point3D Foot) face)
                    {
                        var sign = Math.Sign(face.Normal.Dot(l.Normal));
                        var (ftt, ftx, fxx) = (sign * face.Form(t, t), sign * face.Form(t, x), sign * face.Form(x, x));
                        var (dtx, dxx) = (l.Form(t, x) - ftx, l.Form(x, x) - fxx);
                        var principal = Math.Abs(ftt + fxx) / 2 + Math.Sqrt((ftt - fxx) * (ftt - fxx) / 4 + ftx * ftx);
                        var denominator = Math.Max(principal, 1 / size);
                        var sizes = l.Size(t, x) + l.Size(x, x) + face.Size(t, x) + face.Size(x, x) + 4 * (new Vector3D(p.X, p.Y, p.Z).Magnitude + size) / (size * size);
                        allowance = Math.Max(allowance, AllowanceUlps * 1.1102230246251565e-16 * sizes / denominator);
                        return (Math.Abs(dxx) / 2 + Math.Sqrt(dxx * dxx / 4 + dtx * dtx)) / denominator;
                    }
                    worst = Math.Max(worst, held.Min(h => Difference(h.At)));
                    measured++;
                }
            }
        }
        Assert.True(measured >= points, $"only {measured} points measured");
        return (worst, allowance);
    }

    /// <summary>
    /// A loft's Curvature start, proved: its bound within the tolerance, and with the measures' rounding allowance (see
    /// <see cref="Independent"/>) at least its own largest and the independent measure's. The bound is of the true value;
    /// the search's largest is the same double arithmetic of the same forms, so it takes the same allowance.
    /// </summary>
    internal static LoftReport.EndReport Proved(LoftedPart made, IEnumerable<Face> faces, Wire section, double size, int points = 1000, ClosedForm? exact = null)
    {
        Assert.True(made.Part.IsValid);
        return Proved(made.Part, made.Report, faces, section, size, points, exact);
    }

    /// <summary>As <see cref="Proved(LoftedPart, IEnumerable{Face}, Wire, double, int)"/>, for any loft's shape and report.</summary>
    internal static LoftReport.EndReport Proved(Shape made, LoftReport report, IEnumerable<Face> faces, Wire section, double size, int points = 1000, ClosedForm? exact = null)
    {
        var start = report.Start!;
        Assert.True(start.Proved, "not proved");
        var bound = start.CurvatureFromRequestedBound!.Value.Value;
        Assert.InRange(bound, 0, 1e-6);
        // Proved (decision 98203: the Taylor models' rounding audited); the search Measured (decision 97601)
        Assert.Equal(FigureBasis.Proved, start.CurvatureFromRequestedBound!.Value.Basis);
        // Where the search was spared and the proved bound is larger, the figure is that bound, Proved (decision 3217)
        var read = start.CurvatureFromRequested!.Value;
        Assert.True(read.Basis == FigureBasis.Measured || (read.Basis == FigureBasis.Proved && read.Value == bound), $"{read}");
        Assert.Equal(FigureBasis.Measured, start.CurvatureAlongSection!.Value.Basis);
        // Far from the origin (ten sizes and more) the search reads the poles before they were stored, at their coordinates'
        // rounding, and the independent measure is taken in a frame moved to the section (exactly: each coordinate's
        // difference from one near it is exact), else that rounding swamps it too
        var o = section.Edges().First().PositionAt(0);
        var far = new Vector3D(o.X, o.Y, o.Z).Magnitude > 10 * size;
        var by = new Vector3D(-o.X, -o.Y, -o.Z);
        var (independent, allowance) = far
            ? IndependentWithAllowance(made.Translated(by, true), faces.Select(f => f.Translated(by, true)).ToList(), section.Translated(by, true), size, points, NullIfEmpty(start.Runs), by, exact)
            : IndependentWithAllowance(made, faces, section, size, points, NullIfEmpty(start.Runs), exact: exact);
        if (!far)
            Assert.True(bound + allowance >= start.CurvatureFromRequested!.Value.Value, $"bound {bound:G3} (+ rounding {allowance:G3}) under the largest measured {start.CurvatureFromRequested?.Value:G3}");
        Assert.True(bound + allowance >= independent, $"bound {bound:G3} (+ rounding {allowance:G3}) under the independent measure {independent:G3}");
        return start;
    }

    private static IReadOnlyList<LoftReport.EndRun>? NullIfEmpty(System.Collections.Immutable.ImmutableArray<LoftReport.EndRun> runs) => runs.IsDefaultOrEmpty ? null : runs;

    public static TheoryData<string, double, double> Elementary()
    {
        var data = new TheoryData<string, double, double>();
        foreach (var kind in new[] { "sphere", "box", "cylinder", "cone", "torus" })
        {
            foreach (var s in new[] { 1e-3, 1, 1e4 })
                data.Add(kind, s, 0);
            data.Add(kind, 1e-3, 1e5);
            data.Add(kind, 1, 1e5);
        }
        return data;
    }

    [Theory]
    [MemberData(nameof(Elementary))]
    public void Curvature_onto_elementary_faces_is_proved_at_every_point(string kind, double s, double offset)
    {
        Point3D Q(double x, double y, double z) => P(offset + s * x, s * y, s * z);
        var place = Placement.FromFrame(Frame3D.At(Q(0, 0, 0), new Vector3D(1, 0, 0), Up));
        var (part, origin, normal, top) = kind switch
        {
            // A dome's rim to a square; a box's sides to a smaller square (planes, corners); a cylinder, a cone cut at a
            // slant (the section an ellipse, the faces bending across it and twisting along it); a torus's outer rim
            "sphere" => ((Part)new Sphere(10 * s, placement: place), Q(0, 0, 6), Up, (Shape)RectAt(Q(0, 0, 20), 8 * s, 8 * s)),
            "box" => (new Box(20 * s, 20 * s, 10 * s, placement: place), Q(0, 0, 0), Up, RectAt(Q(0, 0, 20), 10 * s, 10 * s)),
            "cylinder" => (new Cylinder(10 * s, 40 * s, placement: place), Q(0, 0, 5), new Vector3D(0, -0.4, 1), CircleAt(Q(0, 0, 40), 6 * s)),
            "cone" => (new Cone(10 * s, 4 * s, 20 * s, placement: place), Q(0, 0, 0), new Vector3D(0.3, 0, 1), CircleAt(Q(0, 0, 20), 3 * s)),
            _ => (new Torus(10 * s, 3 * s, placement: place), Q(0, 0, 1.5), Up, CircleAt(Q(0, 0, 12), 9 * s)),
        };
        var (faces, section) = Cut(part, origin, normal);
        var size = SizeOf(section);
        var made = Loft([section, top], new ModelLoftOptions { Start = new SectionCondition.Curvature(faces) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        // The curved face in closed form (the parts centred: the cone's radius 7s − 0.3z, its apex at z = 70s/3). Not far
        // from the origin: there the face is stored at its coordinates' rounding (2e-11 off the closed form at 1e5)
        var exact = offset != 0 ? null : kind switch
        {
            "sphere" => ClosedForm.Sphere(Q(0, 0, 0), 10 * s),
            "cylinder" => ClosedForm.Cylinder(Q(0, 0, 0), 10 * s),
            "cone" => ClosedForm.Cone(Q(0, 0, 70 / 3.0), 0.3),
            "torus" => ClosedForm.Torus(Q(0, 0, 0), 10 * s, 3 * s),
            _ => null,
        };
        Proved(made.Value, faces, section, size, exact: exact);
    }

    [Fact]
    public void An_end_without_a_curvature_condition_reports_no_proof()
    {
        var (faces, section) = Cut(new Sphere(10), P(0, 0, 6), Up);
        var made = Loft([section, CircleAt(P(0, 0, 20), 4)], new ModelLoftOptions { Start = new SectionCondition.Tangent(faces) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Null(made.Value.Report.Start!.Proved);
        Assert.Null(made.Value.Report.Start!.CurvatureFromRequestedBound);
    }
    // Stage 3 (decisions 3208 and 3210): B-spline and Bézier faces, patch by patch

    private static Wire Line(Point3D a, Point3D b) => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(a, b).Value]).Value;

    [Theory]
    [InlineData(LoftInterpolation.Smooth, false)]
    [InlineData(LoftInterpolation.NoOvershoot, false)]
    [InlineData(LoftInterpolation.Smooth, true)]
    public void Curvature_onto_a_lofts_own_faces_is_proved_across_their_join_and_seam(LoftInterpolation rule, bool turned)
    {
        // A loft's side, two B-spline faces closed round a circle, not periodic; the section that circle, and turned half a
        // radian so its seam lies inside a face and it crosses the faces' join away from its own ends (review 8's N1)
        var ellipse = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.At(P(0, 0, -20), new Vector3D(1, 0, 0), Up), 10, 7))).Value]).Value;
        var faces = Loft([ellipse, CircleAt(P(0, 0, 0), 8)], new ModelLoftOptions()).Value.Part.Faces().Where(f => !f.ToSurface().Value.TryGetPlane(out _)).ToList();
        var section = turned
            ? ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(P(0, 0, 0), new Vector3D(Math.Cos(0.5), Math.Sin(0.5), 0), Up), 8)).Value]).Value
            : CircleAt(P(0, 0, 0), 8);
        var made = Loft([section, RectAt(P(0, 0, 20), 8, 8)], new ModelLoftOptions { Interpolation = rule, Start = new SectionCondition.Curvature(faces) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Proved(made.Value, faces, section, 8);
    }

    // Review 8's bezface: a degree-20 Bézier face whose parameter is bunched (by a power) about a narrow bump in its
    // bending across a straight section
    // (L5 r16's rational-w faces: weights 10^(w(1 − |2i/n − 1|)), 1 at the ends and 10^w in the middle)
    internal static Face Bunched(double power, double middle, double bump, double weight = 0, int degree = 20, double width = 0.7, double scale = 1, double offset = 0)
    {
        Point3D P(double x, double y, double z) => new(offset + scale * x, scale * y, scale * z);
        double length = 10, across = 5;
        var points = new Point3D[(degree + 1) * 3];
        var weights = new double[(degree + 1) * 3];
        for (int i = 0; i <= degree; i++)
        {
            var sg = 2.0 * i / degree - 1;
            var x = sg < 0 ? length * middle * (1 - Math.Pow(-sg, power)) : length * middle + length * (1 - middle) * Math.Pow(sg, power);
            var c = 1 + bump * Math.Exp(-0.5 * Math.Pow((i - degree / 2.0) / width, 2));
            (points[i * 3], points[i * 3 + 1], points[i * 3 + 2]) = (P(x, 0, 0), P(x, across / 2, 0), P(x, across, c));
            for (int j = 0; j < 3; j++)
                weights[i * 3 + j] = Math.Pow(10, weight * (1 - Math.Abs(sg)));
        }
        var surface = weight == 0 ? new BezierSurface(new Grid<Point3D>(points, degree + 1, 3)) : new BezierSurface(new Grid<Point3D>(points, degree + 1, 3), new Grid<double>(weights, degree + 1, 3));
        return ShapeFactory.FromSurface(surface, null, null, null, true).Value;
    }

    [Theory]
    [InlineData(13, 0.37, 5e-6, true)]
    [InlineData(1, 0.5, 1.5e-5, true)]
    [InlineData(13, 0.37, 1.5e-5, false)]
    [InlineData(13, 0.613, 1e-5, false)]
    public void Curvature_onto_a_bunched_Bezier_face_is_proved_or_refused_never_built_past_the_tolerance(double power, double middle, double bump, bool builds)
    {
        // The two that built silently wrong before the proof (1.52e-6 and 1.01e-6 reading 1.02e-7 and 6.5e-8) are refused;
        // the others proved, bound at least the independent measure (theirs 5.9e-7 and 5.0e-7)
        var face = Bunched(power, middle, bump);
        var section = Line(P(0, 0, 0), P(10, 0, 0));
        var made = SurfaceLoft([section, Line(P(0, -8, 64 / 25.0), P(10, -8, 64 / 25.0))], new ModelLoftOptions { Start = new SectionCondition.Curvature([face]) });
        if (!builds)
        {
            Assert.False(made.IsSuccess, "built");
            Assert.Equal(ModelingDiagnostics.LoftInexact, made.Error!.Code);
            return;
        }
        Assert.True(made.IsSuccess, made.Error?.Message);
        Proved(made.Value.Surface, made.Value.Report, [face], section, 5);
    }

    [Fact]
    public void A_proof_left_unresolved_is_refined_and_the_loft_built_again_until_proved()
    {
        // Decision 3211: where a Curvature end's proof leaves pieces unresolved with a finite bound, the loft is built
        // again, the Curvature field refined where they were, and proved. No loft of the families is unresolved that way
        // at its first build, so a test seam stops the halving at once (depth 0): the unbunched Bézier face's first build
        // then leaves its pieces unresolved, bounds finite, and the field refined there brings them within the tolerance
        var face = Bunched(1, 0.5, 1.5e-5);
        var section = Line(P(0, 0, 0), P(10, 0, 0));
        Result<LoftedSurface> Made() => SurfaceLoft([section, Line(P(0, -8, 64 / 25.0), P(10, -8, 64 / 25.0))], new ModelLoftOptions { Start = new SectionCondition.Curvature([face]) });
        var first = Made();
        Assert.True(first.IsSuccess, first.Error?.Message);
        Result<LoftedSurface> again;
        ControlledLoft.ProofDepthForTests.Value = 0;
        try
        {
            again = Made();
        }
        finally
        {
            ControlledLoft.ProofDepthForTests.Value = null;
        }
        Assert.True(again.IsSuccess, again.Error?.Message);
        Proved(again.Value.Surface, again.Value.Report, [face], section, 5);
        // Built again refined: more poles, and closer to the face than the loft proved at its first build
        Assert.True(again.Value.Report.PoleCount > first.Value.Report.PoleCount, $"{again.Value.Report.PoleCount} poles, {first.Value.Report.PoleCount} at once");
        Assert.True(again.Value.Report.Start!.CurvatureFromRequested?.Value < first.Value.Report.Start!.CurvatureFromRequested?.Value);
    }

    [Theory]
    [InlineData("plane")]
    [InlineData("mixed")]
    [InlineData("notch")]
    public void A_narrow_face_between_plane_faces_along_the_section_is_followed_on_its_run_and_proved(string sides)
    {
        // Review 9 of L5: a Bézier sliver bending 3e-6 of 1/size more than its neighbors across the section, tangent and G2
        // to them, between planes (or a plane and a flat patch, or in a plane's notch). A plane holds every point of its
        // plane, so the search took the plane there and built a flat plate reading 0; proved against every face that might
        // hold each piece, it was refused. Its runs decided by the faces' edges (decision 3279), the sliver's stretch is its
        // own, the loft follows it there, and the proof bounds each piece against its run's face
        double length = 10, height = 5, w = 0.1, x0 = 5;
        var (xl, xr) = (x0 - w / 2, x0 + w / 2);
        var yb = sides == "notch" ? 1.0 : height;
        var a = 3e-6 * 0.2 * yb * yb / (2 * 0.3125);
        var points = new Point3D[7 * 3];
        for (int i = 0; i <= 6; i++)
        {
            var x = xl + w * i / 6;
            (points[i * 3], points[i * 3 + 1], points[i * 3 + 2]) = (P(x, 0, 0), P(x, yb / 2, 0), P(x, yb, i == 3 ? a : 0));
        }
        var sliver = ShapeFactory.FromSurface(new BezierSurface(new Grid<Point3D>(points, 7, 3)), null, null, null, true).Value;
        var plane = new Plane3D(P(0, 0, 0), new Direction3D(0, 0, 1));
        Face Flat(params (double X, double Y)[] corners) =>
            ShapeFactory.FromPlane(plane, ShapeFactory.Polygon([.. corners.Select(c => P(c.X, c.Y, 0))], closed: true).Value).Value;
        Face Patch(double l, double r) => ShapeFactory.FromSurface(new BezierSurface(new Grid<Point3D>(new[] { P(l, 0, 0), P(l, height, 0), P(r, 0, 0), P(r, height, 0) }, 2, 2)), null, null, null, true).Value;
        List<Face> faces = sides switch
        {
            "notch" => [Flat((0, 0), (xl, 0), (xl, yb), (xr, yb), (xr, 0), (length, 0), (length, height), (0, height)), sliver],
            "mixed" => [Flat((0, 0), (xl, 0), (xl, height), (0, height)), sliver, Patch(xr, length)],
            _ => [Flat((0, 0), (xl, 0), (xl, height), (0, height)), sliver, Flat((xr, 0), (length, 0), (length, height), (xr, height))],
        };
        var section = Line(P(0, 0, 0), P(length, 0, 0));
        var made = SurfaceLoft([section, Line(P(0, -8, 0), P(length, -8, 0))], new ModelLoftOptions { Start = new SectionCondition.Curvature(faces) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var start = Proved(made.Value.Surface, made.Value.Report, faces, section, length / 2);
        Assert.Contains(start.Runs, run => run.Face == 1 && Math.Abs(run.From.X - xl) < 1e-6 && Math.Abs(run.To.X - xr) < 1e-6);
    }

    [Theory]
    [InlineData(5.0)]
    [InlineData(114.5)]
    public void Curvature_onto_a_closed_face_with_a_tiny_arc_cell_is_proved(double at)
    {
        // L5 r16's seam-small: a closed (not periodic) rational B-spline tube round the circle of radius 5, its arcs C0
        // rational quadratics, one of them 0.2 degrees long at `at` but 0.6 of the face's parameter, its least stretch 0.029
        // against 3.7 in the cells beside it; the tiny arc's middle pole column bent out 4e-6 at its foot. Stage 4's proof
        // refused it (decision 3208): a foot's box widened by the path's stretch reached the tiny cell, whose stretch
        // couldn't place the foot within it; and past the seam (at 114.5) the next cell was found again at the knot line
        // shifted by the period, so the box seemed to meet too many cells
        double radius = 5, depth = 5, arc = 0.2;
        var cuts = new List<double> { 0 };
        for (var a = 90.0; a < at - 1e-9; a += 90)
            cuts.Add(a);
        cuts.Add(at);
        cuts.Add(at + arc);
        for (var a = at + arc + 90; a < 360 - 1e-9; a += 90)
            cuts.Add(a);
        cuts.Add(360);
        cuts = [.. cuts.Distinct().Order()];
        var arcs = cuts.Count - 1;
        var tiny = cuts.IndexOf(at);
        var knots = new List<double> { 0 };
        for (int k = 0; k < arcs; k++)
            knots.Add(knots[^1] + (k == tiny ? 0.6 : 0.4 / (arcs - 1)));
        knots[^1] = 1;
        var count = 2 * arcs + 1;
        var points = new Point3D[count * 3];
        var weights = new double[count * 3];
        for (int i = 0; i < count; i++)
        {
            var k = Math.Min(i / 2, arcs - 1);
            var (a0, a1) = (cuts[k] * Math.PI / 180, cuts[k + 1] * Math.PI / 180);
            var (angle, r, w) = i == count - 1 ? (0.0, radius, 1.0) : i % 2 == 0 ? (a0, radius, 1.0) : ((a0 + a1) / 2, radius / Math.Cos((a1 - a0) / 2), Math.Cos((a1 - a0) / 2));
            for (int j = 0; j < 3; j++)
            {
                var f = 1 + (j == 2 && i == 2 * tiny + 1 ? 4e-6 : 0) / radius;
                points[i * 3 + j] = P(r * f * Math.Cos(angle), r * f * Math.Sin(angle), -depth * j / 2);
                weights[i * 3 + j] = w;
            }
        }
        var surface = new BSplineSurface(new Grid<Point3D>(points, count, 3), [.. knots], [0.0, 1.0], [3, .. Enumerable.Repeat(2, arcs - 1), 3], [3, 3], 2, 2, false, false, new Grid<double>(weights, count, 3));
        var face = ShapeFactory.FromSurface(surface, null, null, null, true).Value;
        var section = CircleAt(P(0, 0, 0), radius);
        var made = Loft([section, CircleAt(P(0, 0, 10), radius)], new ModelLoftOptions { Start = new SectionCondition.Curvature([face]) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Proved(made.Value, [face], section, radius);
    }

    [Theory]
    [InlineData(2, 1, 0.37, 5e-6)]
    [InlineData(2, 5, 0.5, 0)]
    public void Curvature_onto_a_rational_Bezier_face_is_proved_from_its_corner(double weight, double power, double middle, double bump)
    {
        // L5 r16's rational-w2: the section starts at the face's corner. Past its edge the face's surface runs on, and there,
        // where its weights fall, it loops back within 3e-8 of the corner (u = −0.159): a foot found from the last piece's
        // (elsewhere along the section) settled there and was kept, the face then shown off the piece (decision 3208)
        var face = Bunched(power, middle, bump, weight);
        var section = Line(P(0, 0, 0), P(10, 0, 0));
        var made = SurfaceLoft([section, Line(P(0, -8, 64 / 25.0), P(10, -8, 64 / 25.0))], new ModelLoftOptions { Start = new SectionCondition.Curvature([face]) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Proved(made.Value.Surface, made.Value.Report, [face], section, 5, exact: bump == 0 ? ClosedForm.Parabolic(P(0, 0, 0), 1) : null);
    }

    [Theory]
    [InlineData(1, 0.5, 1e-3, 1e5)]
    [InlineData(1, 0.5, 1e-3, 1e3)]
    [InlineData(5, 0.37, 1, 1e5)]
    public void Curvature_onto_a_rational_Bezier_face_far_from_the_origin_is_proved(double power, double middle, double scale, double offset)
    {
        // Stage 4d's FAM sweep, rational-w2 far out: the feet were sought from the loft's points as the surface evaluates
        // them, rounded at the coordinates' size (1e-11 at 1e5); across a tiny piece the path fitted through those feet
        // swung off the loft by as much, and e = 2.2·gap/σ with it, the bound stuck at 4.22e-5 (1e5 out at 1e-3; 1.3e-6 at
        // 1e3) and 2.15e-6 (1e5 out at 1): refused loft-not-proved where it is 1.6e-7 and 9.2e-7 at the origin. The feet
        // are now sought from the row's points in the proof's frame (decision 3215)
        Point3D Q(double x, double y, double z) => new(offset + scale * x, scale * y, scale * z);
        var face = Bunched(power, middle, 0, 2, scale: scale, offset: offset);
        var section = Line(Q(0, 0, 0), Q(10, 0, 0));
        var made = SurfaceLoft([section, Line(Q(0, -8, 64 / 25.0), Q(10, -8, 64 / 25.0))], new ModelLoftOptions { Start = new SectionCondition.Curvature([face]) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Proved(made.Value.Surface, made.Value.Report, [face], section, 5 * scale, exact: ClosedForm.Parabolic(Q(0, 0, 0), scale));
    }

    [Theory]
    [InlineData(0.03, 1, 0)]
    [InlineData(0.1, 1, 0)]
    [InlineData(0.4, 1, 0)]
    [InlineData(0.9, 1, 0)]
    [InlineData(0.4, 1e-3, 1e4)]
    [InlineData(0.9, 1e-3, 1e4)]
    public void Curvature_onto_a_patch_face_with_its_section_just_off_the_face_is_proved(double lift, double scale, double offset)
    {
        // Review 1's B1: z = y²/25 exactly, the section raised a fraction of the hold (1e-6 of the size, 5, and a micron at
        // least) off it. Integration builds these, its independent measure 1e-16 against the closed form; the proof
        // refused them loft-not-proved (lift 0.1 and over): the foot's box e = 2.2δ/σ took the section's offset from the face
        // in δ and didn't narrow as the pieces were halved. The foot is now placed from the tangential residual too
        // (decision 3216)
        Point3D Q(double x, double y, double z) => new(offset + scale * x, scale * y, scale * z);
        var face = Bunched(1, 0.37, 0, scale: scale, offset: offset);
        var z = lift * 1e-6 * Math.Max(1, 5 * scale);
        var section = Line(P(offset, 0, z), P(offset + 10 * scale, 0, z));
        foreach (var rule in new[] { LoftInterpolation.Smooth, LoftInterpolation.NoOvershoot })
        {
            var made = SurfaceLoft([section, Line(Q(0, -8, 64 / 25.0), Q(10, -8, 64 / 25.0))],
                new ModelLoftOptions { Interpolation = rule, Start = new SectionCondition.Curvature([face]) });
            Assert.True(made.IsSuccess, made.Error?.Message);
            Proved(made.Value.Surface, made.Value.Report, [face], section, 5 * scale, exact: ClosedForm.Parabolic(Q(0, 0, 0), scale));
        }
    }

    [Theory]
    [InlineData(9, 20, 1e-3, 1e4, 0.4)]
    [InlineData(9, 20, 1e-3, 1e4, 0.9)]
    [InlineData(21, 25, 1, 0, 0.4)]
    [InlineData(21, 25, 1, 0, 0.9)]
    public void Curvature_onto_a_bunched_patch_face_with_its_section_well_off_the_face_is_proved(double power, int degree, double scale, double offset, double lift)
    {
        // Ruling 3's 32 (review 1's parabolic sweep): integration builds these right (closed form 1e-14 and under), the
        // proof refused them loft-not-proved: the section 0.4-0.9 of the hold off a face bunched to a near stop (stretch
        // 6e-5 along it at 1e-3, 1e4 out; degree 25 by the power 21), where g = Jᵀ(Φ − S) has a near-singular Jacobian
        // within the foot's first box, so neither Narrower nor Krawczyk's test on that box places the foot. It is now
        // placed by Krawczyk's operator from a small box about the path, the rest of the first box shown to hold no zero
        // of g (decision 3218). Built under the default work budget (decision 97503), which no machine's load changes
        Point3D Q(double x, double y, double z) => new(offset + scale * x, scale * y, scale * z);
        var face = Bunched(power, 0.37, 0, degree: degree, scale: scale, offset: offset);
        var z = lift * 1e-6 * Math.Max(1, 5 * scale);
        var section = Line(P(offset, 0, z), P(offset + 10 * scale, 0, z));
        foreach (var rule in new[] { LoftInterpolation.Smooth, LoftInterpolation.NoOvershoot })
        {
            var made = SurfaceLoft([section, Line(Q(0, -8, 64 / 25.0), Q(10, -8, 64 / 25.0))],
                new ModelLoftOptions { Interpolation = rule, Start = new SectionCondition.Curvature([face]) });
            Assert.True(made.IsSuccess, made.Error?.Message);
            Proved(made.Value.Surface, made.Value.Report, [face], section, 5 * scale, exact: ClosedForm.Parabolic(Q(0, 0, 0), scale));
        }
    }

    [Theory]
    [InlineData(29, 25, 1, 0, 0.4, LoftInterpolation.Smooth)]
    [InlineData(29, 25, 1e-3, 0, 0.01, LoftInterpolation.Smooth)]
    [InlineData(29, 25, 1e-3, 0, 0.1, LoftInterpolation.NoOvershoot)]
    [InlineData(29, 25, 1e-3, 0, 0.4, LoftInterpolation.Smooth)]
    [InlineData(21, 25, 1e-4, 1e4, 0.1, LoftInterpolation.Smooth)]
    [InlineData(13, 20, 1e-3, 1e4, 0.4, LoftInterpolation.Smooth)]
    public void A_section_off_a_bunched_patch_face_is_brought_onto_it_and_proved(double power, int degree, double scale, double offset, double lift, LoftInterpolation rule)
    {
        // The class 3219 refused (stage 8's sizing: a section a hundredth to 0.4 of the hold off a face bunched to a near
        // stop, small or far out, where 3208's existence box for the face's foot can't be closed; integration builds them
        // right). The section is now brought onto the face, within a ten-thousandth of the hold (decision 3221), the move
        // reported, and the loft proved against the face's closed form
        Point3D Q(double x, double y, double z) => new(offset + scale * x, scale * y, scale * z);
        var face = Bunched(power, 0.37, 0, degree: degree, scale: scale, offset: offset);
        var z = lift * 1e-6 * Math.Max(1, 5 * scale);
        var section = Line(P(offset, 0, z), P(offset + 10 * scale, 0, z));
        var made = SurfaceLoft([section, Line(Q(0, -8, 64 / 25.0), Q(10, -8, 64 / 25.0))],
            new ModelLoftOptions { Interpolation = rule, Start = new SectionCondition.Curvature([face]) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var start = Proved(made.Value.Surface, made.Value.Report, [face], section, 5 * scale, exact: ClosedForm.Parabolic(Q(0, 0, 0), scale));
        // The straight section is moved to its foot: straight down by the lift
        Assert.InRange(start.SectionMoved!.Value.Value, 0.99 * z, 1.01 * z);
        // Measured on every span, every peak refined (decision 98702): not below a dense measure, the loft's edge along the
        // section at 4001 places, each place's distance from the section given (no more than its move at the same place)
        Assert.Equal(FigureBasis.Measured, start.SectionMoved!.Value.Basis);
        var given = (Shape)section;
        var moved = made.Value.Surface.Edges().MinBy(e => given.DistanceTo(e.PositionAt(0.5)))!;
        var dense = Enumerable.Range(0, 4001).Max(i => given.DistanceTo(moved.PositionAt(i / 4000.0, PositionMode.Parameter)));
        Console.WriteLine($"moved: stated {start.SectionMoved}, dense {dense:G6}");
        Assert.True(start.SectionMoved!.Value.Value >= dense, $"{start.SectionMoved} below {dense:G17}");
        Assert.NotNull(start.SectionMovedAt);
        Assert.Equal(0, start.SectionMovedAt!.Value.Y, 1e-9);
    }

    [Fact]
    public void A_section_on_its_patch_face_or_past_the_hold_from_it_is_not_moved()
    {
        // On the face (within a ten-thousandth of the hold) the section is left exactly as given and the report says 0;
        // past the hold it is refused off its face as before: the loft never moves a section further than the hold
        var face = Bunched(29, 0.37, 0, degree: 25);
        Result<LoftedSurface> Made(double z) => SurfaceLoft([Line(P(0, 0, z), P(10, 0, z)), Line(P(0, -8, 64 / 25.0), P(10, -8, 64 / 25.0))],
            new ModelLoftOptions { Start = new SectionCondition.Curvature([face]) });
        var on = Made(0);
        Assert.True(on.IsSuccess, on.Error?.Message);
        Assert.Equal(0, on.Value.Report.Start!.SectionMoved?.Value);
        // Nothing moved: an exact 0 (decision 97601)
        Assert.Equal(new Figure(0, FigureBasis.Exact), on.Value.Report.Start!.SectionMoved);
        Assert.Null(on.Value.Report.Start!.SectionMovedAt);
        var off = Made(1.5 * 5e-6);
        Assert.False(off.IsSuccess);
        Assert.Equal(ModelingDiagnostics.LoftFaceOffSection, off.Error!.Code);
    }

    [Theory]
    [InlineData(5e-8)]
    [InlineData(1.5e-8)]
    public void A_section_off_its_patch_face_with_rails_is_not_moved_and_is_built_and_proved_as_before(double lift)
    {
        // Review 3's B1: a planar section lifted off a biquadratic Bezier face z = x^2/100 + y^2/25, with rails drawn from
        // its ends as given. Moving the section onto the face would leave the rails missing it (5e-8 is past RailMeets) or
        // pinning the loft off the moved edge (1.5e-8: refused 0.0046 from the condition). Where rails are given the
        // section is left as given (decision 3221), so the loft is built and proved as on integration
        var poles = new Point3D[9];
        double[] zx = [0, 0, 1], zy = [0, 0, 4];
        for (int i = 0; i < 3; i++)
            for (int j = 0; j < 3; j++)
                poles[i * 3 + j] = P(5 * i, 5 * j, zx[i] + zy[j]);
        var face = ShapeFactory.FromSurface(new BSplineSurface(new Grid<Point3D>(poles, 3, 3), [0, 1], [0, 1], [3, 3], [3, 3], 2, 2), null, null, null, true).Value;
        static Wire Curve(params Point3D[] p) => ShapeFactory.FromEdgesInAnyOrder([new Bezier(p).Edges().First()]).Value;
        var section = Curve(P(0, 0, lift), P(5, 0, lift), P(10, 0, 1 + lift));
        var top = Curve(P(0, -8, 2.56), P(5, -8, 2.56), P(10, -8, 3.56));
        var rails = new[] { 0.0, 10.0 }.Select(x => new LoftRail(new Bezier(P(x, 0, x * x / 100 + lift), P(x, -4, x * x / 100), P(x, -8, 2.56 + x * x / 100))));
        var made = SurfaceLoft([section, top], new ModelLoftOptions { Start = new SectionCondition.Curvature([face]), Rails = [.. rails] });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var start = made.Value.Report.Start!;
        Assert.Equal(0.0, start.SectionMoved?.Value);
        Assert.Null(start.SectionMovedAt);
        Assert.True(start.Proved, "not proved");
        Assert.True(start.CurvatureFromRequested?.Value >= start.CurvatureFromRequestedBound?.Value, $"reported {start.CurvatureFromRequested?.Value:G3} under the bound {start.CurvatureFromRequestedBound?.Value:G3}");
        // As integration measured: 2.4e-9 and 7.9e-9 from the condition
        Assert.InRange(start.CurvatureFromRequested!.Value.Value, 0, 1e-8);
    }

    [Theory]
    [InlineData(0.01)]
    [InlineData(0)]
    public void A_square_section_off_its_patch_faces_is_brought_onto_them_corners_and_all_and_capped(double lift)
    {
        // LoftEndsTests' square end of a square-to-circle loft's B-spline sides, meeting square at its corners: the square
        // drawn a fraction of the hold wider is brought back within its plane onto the sides (each corner onto both sides
        // meeting there), so the solid's cap stays flat and the loft is valid and proved (decision 3221). On the faces (0) it is
        // left as given. (From 0.03 of the hold the square's corner is refused off the faces when its runs are chosen, on the
        // section given, as before: not moved)
        var square = RectAt(P(0, 0, 0), 20, 20);
        var sides = Loft([square, CircleAt(P(0, 0, 15), 9), CircleAt(P(0, 0, 20), 8)], new ModelLoftOptions()).Value.Part.Faces()
            .Where(f => !f.ToSurface().Value.TryGetPlane(out _)).ToList();
        var hold = 1e-6 * Math.Sqrt(200);
        var wider = RectAt(P(0, 0, 0), 20 + 2 * lift * hold, 20 + 2 * lift * hold);
        var made = Loft([wider, CircleAt(P(0, 0, -20), 7)], new ModelLoftOptions { Start = new SectionCondition.Curvature(sides) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var start = Proved(made.Value, sides, wider, 20);
        // Each side moved square to itself, the corners along their diagonals
        Assert.InRange(start.SectionMoved!.Value.Value, 0.99 * lift * hold, 1.01 * Math.Sqrt(2) * lift * hold);
    }

    [Theory]
    [InlineData(0.4)]
    [InlineData(0.2)]
    [InlineData(0.3)]
    [InlineData(0.41)]
    [InlineData(0.8)]
    public void A_closed_section_off_a_periodic_patch_face_is_brought_onto_it_and_capped(double lift)
    {
        // A periodic B-spline tube (8 poles round, oval), its rim at z = 0 the section, drawn moved a fraction of the hold
        // across its plane: brought back onto the face within the plane, seam and all, the solid capped and proved. (Without the snap
        // 19cf2dc75 refused it loft-not-proved after a minute. The rim given on the face itself, and 0.05 of the hold
        // off, is refused before the proof, its oblique curvature not fitted near (−6.46, 6.30, 0): not this decision's)
        // The circle's vertex lands on the rim a hair (3e-8 of a face) from a knot of it. The face that starts there started
        // with a span as thin as the hair, which turned over in it or not by the last bits of the platform's sines: at 0.4 the
        // loft was refused as folding on Linux and built on Windows, and at the other four it was refused on Windows. The
        // breakpoint is now put at the knot (decision 99701)
        var (face, tube) = PeriodicTube();
        var rim = tube.VIsoCurve(1);
        var given = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(rim).Value]).Value;
        var hold = 1e-6 * 10;
        var section = (Wire)given.Translated(new Vector3D(lift * hold, 0, 0), true);
        var made = Loft([section, CircleAt(P(0, 0, 30), 10)], new ModelLoftOptions { Start = new SectionCondition.Curvature([face]) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var start = Proved(made.Value, [face], section, 10);
        Assert.InRange(start.SectionMoved!.Value.Value, 1e-3 * lift * hold, 1.01 * lift * hold);
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(1e3)]
    [InlineData(1e4)]
    public void A_seam_moved_to_a_knot_is_reported_where_the_solid_has_it(double scale)
    {
        // Decision 99701 puts the breakpoint a hair from the spline's knot at the knot, and the report still said where the
        // pairing had chosen it: 4.4e-5 mm from the solid's vertex at 10 mm, 0.044 mm at 1e4 mm (review 1 of the lane)
        double[] radii = [1.03, 0.95, 0.99, 1.06, 0.97, 1.02, 0.94, 1.05];
        var poles = radii.Select((r, i) => P(10 * scale * r * Math.Cos(Math.PI / 4 * i), 10 * scale * r * Math.Sin(Math.PI / 4 * i), 20 * scale)).ToArray();
        var spline = new BSplineCurve3D(poles, [.. Enumerable.Range(0, 9).Select(k => (double)k)], [.. Enumerable.Repeat(1, 9)], 3, true);
        var section = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(spline).Value]).Value;
        LoftedPart Made(double turn)
        {
            var made = Loft([ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(P(0, 0, 0), new Vector3D(Math.Cos(turn), Math.Sin(turn), 0), Up), 8 * scale)).Value]).Value, section], new ModelLoftOptions());
            Assert.True(made.IsSuccess, made.Error?.Message);
            return made.Value;
        }
        // The turn of the circle that puts the seam chosen on the spline a hair from the knot at 3: found from turns that put it
        // 1e-3 and 2e-3 of a span either side (nearer, but not within the hair, the loft is refused), by the cubic through them
        double Seam(double turn) => DenseMeasure.ParameterNear(spline, new Interval(0, 8), Made(turn).Report.Seams[1]) - 3;
        var knot = spline.Evaluate(3);
        double x0 = Math.Atan2(knot.Y, knot.X) + 0.02, x1 = x0 + 0.01, y0 = Seam(x0), y1 = Seam(x1);
        double Next(double want) => x1 - (y1 - want) * (x1 - x0) / (y1 - y0);
        for (int i = 0; i < 20 && Math.Abs(y1 - 2e-3) > 1e-6; i++)
        {
            double x2 = Next(2e-3);
            (x0, y0, x1, y1) = (x1, y1, x2, Seam(x2));
        }
        Assert.InRange(y1, 1.9e-3, 2.1e-3);
        (double Turn, double At)[] known = [.. new[] { 1e-3, -1e-3, -2e-3 }.Select(want => Next(want)).Select(x => (x, Seam(x))), (x1, y1)];
        double Turn(double want) => known.Sum(a => known.Where(b => b != a).Aggregate(a.Turn, (product, b) => product * (want - b.At) / (a.At - b.At)));
        foreach (double hair in new[] { 5e-6, 1e-6, -5e-6 })     // of a span: 6e-7 and 1e-7 of the way round, about
        {
            var made = Made(Turn(hair));
            var ends = made.Part.Vertices().Select(v => v.Point).ToList();
            Assert.True(made.Report.Seams[1].DistanceTo(knot) <= 1e-9 * scale, $"{hair}: the seam {made.Report.Seams[1].DistanceTo(knot):G3} mm from the knot");
            foreach (var at in made.Report.Seams.Concat(made.Report.Connectors.SelectMany(c => new[] { c.From, c.To })))
                Assert.True(ends.Min(q => q.DistanceTo(at)) <= 1e-9 * scale, $"{hair}: {ends.Min(q => q.DistanceTo(at)):G3} mm from a vertex");
        }
    }

    // A periodic cubic B-spline tube round the z axis from z = −10 to 0, its 8 poles round at radii 10 ± 5%, narrowing down
    private static (Face Face, BSplineSurface Surface) PeriodicTube()
    {
        const int round = 8;
        var poles = new Point3D[round * 4];
        for (int i = 0; i < round; i++)
            for (int j = 0; j < 4; j++)
            {
                var angle = 2 * Math.PI * i / round;
                var r = 10 * (1 + 0.05 * Math.Cos(2 * angle)) * (1 - 0.05 * (3 - j));
                poles[i * 4 + j] = P(r * Math.Cos(angle), r * Math.Sin(angle), -10 + 10 * j / 3.0);
            }
        var surface = new BSplineSurface(new Grid<Point3D>(poles, round, 4), [.. Enumerable.Range(0, round + 1).Select(k => (double)k)], [0, 1],
            [.. Enumerable.Repeat(1, round + 1)], [4, 4], 3, 3, uPeriodic: true);
        return (ShapeFactory.FromSurface(surface, null, null, null, true).Value, surface);
    }

    [Fact]
    public void Curvature_onto_a_degree_25_face_bunched_at_its_bump_is_proved()
    {
        // L5 r16's bez25: a degree-25 Bézier face bunched by the power 21 about its bump (stretch 3.5e-4 there). The
        // a-priori rounding slack of the face's cell models (1.2e-12 in position) over that stretch put the foot 3e-9 apart
        // in its parameter, and the bound had a floor at 1.0e-6 (true 7.6e-7): refused loft-not-proved at any budget. With
        // the cell and loft models' coefficients formed in double-double balls (decision 3214) it is proved
        var face = Bunched(21, 0.37, 1e-5, degree: 25, width: 0.5);
        var section = Line(P(0, 0, 0), P(10, 0, 0));
        var made = SurfaceLoft([section, Line(P(0, -8, 64 / 25.0), P(10, -8, 64 / 25.0))], new ModelLoftOptions { Start = new SectionCondition.Curvature([face]) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Proved(made.Value.Surface, made.Value.Report, [face], section, 5);
    }

    [Fact]
    public void A_proof_past_its_work_budget_is_refused_naming_it_and_proved_within_the_default()
    {
        // Decision 97503 (the owner, in place of 3217's time limit): the proofs' work is budgeted, counted not timed, so a
        // loft whose proof would run on is refused loft-not-proved, the message naming the budget and how to raise it, the
        // same on every machine. The degree-20 face bunched by the power 13 takes its proof a few hundred milliseconds; a
        // millionth of the budget refuses it, and the default proves it
        var face = Bunched(13, 0.37, 0);
        var section = Line(P(0, 0, 0), P(10, 0, 0));
        Result<LoftedSurface> Made(double scale) => SurfaceLoft([section, Line(P(0, -8, 64 / 25.0), P(10, -8, 64 / 25.0))],
            new ModelLoftOptions { Start = new SectionCondition.Curvature([face]), WorkLimitScale = scale });
        var spent = Made(1e-6);
        Assert.False(spent.IsSuccess);
        Assert.Equal(ModelingDiagnostics.LoftNotProved, spent.Error!.Code);
        Assert.Contains("work budget", spent.Error.Message);
        Assert.Contains("Raise ModelLoftOptions.WorkLimitScale", spent.Error.Message);
        var limit = spent.Error.Values.Single(x => x.Name == "work-limit").Value;
        var work = spent.Error.Values.Single(x => x.Name == "work").Value;
        Assert.Equal(Math.Ceiling(ControlledLoft.ProofWorkBudget * 1e-6), limit);
        Assert.True(work > limit, $"{work} > {limit}");
        // Counted, not timed: the same refusal, to the unit, every time
        var again = Made(1e-6);
        Assert.Equal(spent.Error.Message, again.Error!.Message);
        Assert.Equal(1.0, new ModelLoftOptions().WorkLimitScale);
        var given = Made(new ModelLoftOptions().WorkLimitScale);
        Assert.True(given.IsSuccess, given.Error?.Message);
        Proved(given.Value.Surface, given.Value.Report, [face], section, 5, exact: ClosedForm.Parabolic(P(0, 0, 0), 1));
    }

    [Fact]
    public void A_work_limit_scale_must_be_positive_and_finite()
    {
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => new ModelLoftOptions { WorkLimitScale = 0 });
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => new ModelLoftOptions { WorkLimitScale = -1 });
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => new ModelLoftOptions { WorkLimitScale = double.NaN });
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => new ModelLoftOptions { WorkLimitScale = double.PositiveInfinity });
        Assert.Equal(4.0, new ModelLoftOptions { WorkLimitScale = 4 }.WorkLimitScale);
    }

    [Fact]
    public void Where_the_search_is_spared_the_figure_reported_is_never_below_the_proved_bound()
    {
        // Decision 3217 (the owner): where every face is read the proof decides the end and the search is spared (its
        // points in the faces' parameters and its splits); the figure reported, CurvatureFromRequested, is then the larger
        // of the search's and the bound, so never below the true difference. The degree-20 face bunched by the power 13:
        // the search alone reads 4e-16, the bound 9.6e-7
        var face = Bunched(13, 0.37, 0);
        var section = Line(P(0, 0, 0), P(10, 0, 0));
        var made = SurfaceLoft([section, Line(P(0, -8, 64 / 25.0), P(10, -8, 64 / 25.0))], new ModelLoftOptions { Start = new SectionCondition.Curvature([face]) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var start = Proved(made.Value.Surface, made.Value.Report, [face], section, 5, exact: ClosedForm.Parabolic(P(0, 0, 0), 1));
        Assert.True(start.CurvatureFromRequested?.Value >= start.CurvatureFromRequestedBound?.Value, $"reported {start.CurvatureFromRequested?.Value:G3} under the bound {start.CurvatureFromRequestedBound?.Value:G3}");
    }

    [Theory]
    [InlineData(9.0, 0.4)]
    [InlineData(13.0, 0.9)]
    public void A_section_just_off_an_unevenly_bunched_face_far_out_is_found_on_it(double power, double lift)
    {
        // Integration builds these (closed-form independent measure 1e-14); the branch refused them
        // loft-face-off-section, "3.17e-6 mm from face 1" for a section 4e-7 off it: a refined build's field search met a
        // point whose 12 Newton steps from the last foot hadn't settled on the face's flat stretch, and far from the origin
        // the gap allowed for a foot (1e-9 of the distance, 1e-5 at 1e4 out) let that unsettled foot stand (decision 3217).
        // The proof still can't settle these (loft-not-proved: the section's offset is 8e-5 of this small face, against
        // the flat stretch of its parameter), a known limit, so only the false off-the-face finding is checked here
        Point3D Q(double x, double y, double z) => new(1e4 + 1e-3 * x, 1e-3 * y, 1e-3 * z);
        var face = Bunched(power, 0.37, 0, scale: 1e-3, offset: 1e4);
        var z = lift * 1e-6;
        var section = Line(P(1e4, 0, z), P(1e4 + 1e-2, 0, z));
        var made = SurfaceLoft([section, Line(Q(0, -8, 64 / 25.0), Q(10, -8, 64 / 25.0))], new ModelLoftOptions { Start = new SectionCondition.Curvature([face]) });
        Assert.NotEqual(ModelingDiagnostics.LoftFaceOffSection, made.Error?.Code);
    }
}
