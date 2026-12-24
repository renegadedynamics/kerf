// The loft's tapered and curvature-continuous ends (L5, decisions 3255 to 3260): Perpendicular's taper (the take-off or
// draft angle) and SectionCondition.Curvature (G2 to faces), at one end and both, with 2, 3 and 5 sections, with holes and
// rails, at scales 1e-3 and 1e4; G2 checked by an independent measure of both surfaces' curvature across the section
// edge, from their own evaluators, at many points; and the refusals.
using Kerf.Construction;
using Kerf.Measurement;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;

public class LoftEndsTests
{
    internal static Point3D P(double x, double y, double z) => new(x, y, z);

    internal static readonly Vector3D Up = new(0, 0, 1);

    internal static Frame3D Level(double z) => Frame3D.At(P(0, 0, z), new Vector3D(1, 0, 0), Up);

    internal static Wire Circle(double r, double z) => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Level(z), r)).Value]).Value;

    private static Wire Rect(double w, double h, double z) =>
        ShapeFactory.Polygon([P(w / 2, h / 2, z), P(-w / 2, h / 2, z), P(-w / 2, -h / 2, z), P(w / 2, -h / 2, z)], closed: true).Value;

    private static Wire Arc(double r, double z) =>
        ShapeFactory.FromEdges([ShapeFactory.Arc(new Circle3D(Level(z), r), Kerf.Geometry.Angle.FromDegrees(0), Kerf.Geometry.Angle.FromDegrees(180)).Value]).Value;

    private static Face Holed(Wire outer, params Wire[] holes) => ShapeFactory.FromWires(outer, holes, fix: true).Value;

    private static Kerf.Geometry.Angle Degrees(double d) => Kerf.Geometry.Angle.FromDegrees(d);

    private static LoftedPart Built(IEnumerable<Shape> sections, ModelLoftOptions options)
    {
        var made = Loft(sections, options);
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Part.IsValid);
        // Every curvature end built is proved (decision 3207)
        foreach (var end in new[] { made.Value.Report.Start, made.Value.Report.End })
            if (end?.CurvatureFromRequested is not null)
                Assert.True(end.Proved, "a curvature end built but not proved");
        return made.Value;
    }

    private static Diagnostic Refused(IEnumerable<Shape> sections, ModelLoftOptions options, [System.Runtime.CompilerServices.CallerLineNumber] int line = 0)
    {
        var made = Loft(sections, options);
        Assert.False(made.IsSuccess, $"built, at line {line}");
        return made.Error!;
    }

    internal static double Value(Diagnostic d, string name) => d.Values.Single(x => x.Name == name).Value;

    // A part cut by a plane: the part above it (or below, with `below`), and the cut face's outer wire (a section lying on
    // the part's faces)
    internal static (Part Above, Wire Cut) Cut(Part part, Point3D origin, Vector3D normal, bool below = false)
    {
        var above = Split(part, Frame3D.At(origin, normal.Cross(new Vector3D(0, 1, 0)).Magnitude > 1e-9 ? normal.Cross(new Vector3D(0, 1, 0)) : new Vector3D(1, 0, 0), normal), below ? Keep.Bottom : Keep.Top).Value;
        var n = normal.Normalized();
        var cut = above.Faces().Single(f => f.ToSurface().Value.TryGetPlane(out var pl)
            && Math.Abs(pl.Axis.Direction.X * n.X + pl.Axis.Direction.Y * n.Y + pl.Axis.Direction.Z * n.Z) > 1 - 1e-9
            && Math.Abs((f.Center() - origin).Dot(n)) < 1e-6 * (1 + origin.DistanceTo(P(0, 0, 0))));
        return (above, cut.OuterWire().Value);
    }

    /// <summary>
    /// G2 measured independently of the loft's own measure: at 41 points of each edge of the section, the loft's face and
    /// the face it carries on (the one whose tangent plane it shares), each surface's second fundamental form in the frame
    /// of the edge's tangent t and x = n × t, from the surfaces' own second derivatives; the largest normal curvature
    /// difference in any direction (the largest eigenvalue of the difference of the two forms, along, oblique and across)
    /// over the larger of the face's largest principal curvature and one over <paramref name="size"/>, and the largest
    /// angle between their tangent planes.
    /// </summary>
    internal static (double Curvature, double Angle) Across(Shape loft, IEnumerable<Face> faces, Wire section, Vector3D planeNormal, double size, int points = 40,
        IEnumerable<(Point3D At, Vector3D Tangent)>? at = null)
    {
        double worst = 0, angle = 0;
        var sides = loft.Faces().Where(f => !f.ToSurface().Value.TryGetPlane(out _)).ToList();
        var targets = faces.ToList();
        var measured = 0;
        // Evenly along each edge, or at the points given (with the section's tangent there)
        var pointsAt = at ?? section.Edges().SelectMany(edge => Enumerable.Range(0, points + 1).Select(i => (edge.PositionAt(i / (double)points), edge.TangentAt(i / (double)points))));
        foreach (var (p, tangent) in pointsAt)
        {
            (Func<Vector3D, Vector3D, double> Form, Vector3D Normal, double Gap) At(Face f)
            {
                var (uv, gap) = f.ParametersOf(p);
                var surface = f.ToSurface().Value;
                var d = surface.Derivatives(uv.X, uv.Y, 2);
                var nd = surface.Normal(uv.X, uv.Y);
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
                return (Form, n, gap);
            }
            foreach (var side in sides)
            {
                var l = At(side);
                if (!(l.Gap < 1e-6 * size))
                    continue;
                // The face carried on: one that holds the point, not lying in the section's plane, nearest in angle;
                // where two hold it alike (where faces meet smoothly, the section's own curvature may jump), the one
                // the loft's side follows there
                var held = targets.Select(f => (Face: f, At: At(f)))
                    .Where(t => t.At.Gap < 1e-6 * size && Math.Abs(Math.Abs(t.At.Normal.Dot(planeNormal)) - 1) > 1e-6)
                    .Select(t => (t.Face, t.At, Angle: Math.Atan2(l.Normal.Cross(t.At.Normal).Magnitude, Math.Abs(l.Normal.Dot(t.At.Normal)))))
                    .ToList();
                Assert.NotEmpty(held);
                var nearest = held.Min(h => h.Angle);
                angle = Math.Max(angle, nearest);
                var t = (tangent - l.Normal * tangent.Dot(l.Normal)).Normalized();
                var x = l.Normal.Cross(t).Normalized();
                double Difference((Func<Vector3D, Vector3D, double> Form, Vector3D Normal, double Gap) face)
                {
                    var sign = Math.Sign(face.Normal.Dot(l.Normal));
                    var (ftt, ftx, fxx) = (sign * face.Form(t, t), sign * face.Form(t, x), sign * face.Form(x, x));
                    var (dtt, dtx, dxx) = (l.Form(t, t) - ftt, l.Form(t, x) - ftx, l.Form(x, x) - fxx);
                    var principal = Math.Abs(ftt + fxx) / 2 + Math.Sqrt((ftt - fxx) * (ftt - fxx) / 4 + ftx * ftx);
                    var difference = Math.Abs(dtt + dxx) / 2 + Math.Sqrt((dtt - dxx) * (dtt - dxx) / 4 + dtx * dtx);
                    return difference / Math.Max(principal, 1 / size);
                }
                worst = Math.Max(worst, held.Where(h => h.Angle <= Math.Max(nearest, 1e-6)).Min(h => Difference(h.At)));
                measured++;
            }
        }
        Assert.True(measured >= 40, $"only {measured} points measured");
        return (worst, angle);
    }

    // A sphere of radius 10 cut at z = 6, the part below the cut (the loft leaving it upward carries it on), its rim a circle
    // of radius 8; and a sphere of radius 5 about z = 23 cut at z = 20, the part above, its rim a circle of radius 4 (the
    // loft arriving into it); both scaled. Before review 10 the dome was the cap above its rim, which the loft runs on over
    // (decision 3275): the same sphere at the rim, so the same loft
    private static (List<Face> Faces, Wire Rim) Dome(double s) { var (part, rim) = Cut(new Sphere(10 * s), P(0, 0, 6 * s), Up, below: true); return (part.Faces().ToList(), rim); }

    private static (List<Face> Faces, Wire Rim) Cap(double s)
    {
        var (part, rim) = Cut(new Sphere(5 * s, placement: Placement.FromFrame(Frame3D.At(P(0, 0, 23 * s), new Vector3D(1, 0, 0), Up))), P(0, 0, 20 * s), Up);
        return (part.Faces().ToList(), rim);
    }

    internal static Wire Scaled(double r, double z, double s) => Circle(r * s, z * s);

    // ---- Curvature ----

    [Theory]
    [InlineData(1.0, 2)]
    [InlineData(1.0, 3)]
    [InlineData(1.0, 5)]
    [InlineData(1e-3, 2)]
    [InlineData(1e-3, 5)]
    [InlineData(1e4, 2)]
    [InlineData(1e4, 3)]
    public void Curvature_matches_a_sphere_across_its_section(double s, int count)
    {
        var (dome, rim) = Dome(s);
        var middles = new[] { (7.0, 10.0), (6.0, 14.0), (5.0, 17.0) };
        List<Shape> sections = [rim, .. middles.Take(count - 2).Select(m => (Shape)Scaled(m.Item1, m.Item2, s)), Scaled(4, 20, s)];
        var made = Built(sections, new ModelLoftOptions { Start = new SectionCondition.Curvature(dome) });
        Assert.InRange(made.Report.Start!.AngleFromRequested!.Value.Radians, 0, 1e-7);
        Assert.InRange(made.Report.Start.CurvatureFromRequested!.Value.Value, 0, 1e-6);
        // Along the edge, the sphere's own circle: the same to rounding, reported
        Assert.InRange(made.Report.Start.CurvatureAlongSection!.Value.Value, 0, 1e-9);
        Assert.NotNull(made.Report.Start.CurvatureFromRequestedAt);
        var (curvature, angle) = Across(made.Part, dome, rim, Up, 8 * s);
        Assert.InRange(curvature, 0, 1e-6);
        Assert.InRange(angle, 0, 1e-7);
        Assert.Null(made.Report.End!.CurvatureFromRequested);
        // Tangent alone meets the plane but not the bending: the measure tells them apart (the sphere's curvature, 0.1/mm,
        // against the loft's)
        var tangent = Built(sections, new ModelLoftOptions { Start = new SectionCondition.Tangent(dome) });
        Assert.Null(tangent.Report.Start!.CurvatureFromRequested);
        Assert.Null(tangent.Report.Start!.CurvatureAlongSection);
        Assert.True(Across(tangent.Part, dome, rim, Up, 8 * s).Curvature > 0.1);
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(1e-3)]
    [InlineData(1e4)]
    public void Curvature_at_both_ends_of_two_sections_gives_cubics_with_two_knots(double s)
    {
        var (dome, rim) = Dome(s);
        var (cap, top) = Cap(s);
        var made = Built([rim, top], new ModelLoftOptions { Start = new SectionCondition.Curvature(dome), End = new SectionCondition.Curvature(cap) });
        Assert.Equal(3, made.Report.LargestDegree.V);
        foreach (var face in made.Part.Faces())
            if (face.TryGetSurface(out var surface) && surface is BSplineSurface b)
            {
                var knots = b.VKnotSequence.Distinct().ToList();
                Assert.Equal(4, knots.Count);
                var (lo, hi) = (knots[0], knots[^1]);
                Assert.Equal(1.0 / 3, (knots[1] - lo) / (hi - lo), 12);
                Assert.Equal(2.0 / 3, (knots[2] - lo) / (hi - lo), 12);
            }
        Assert.InRange(Across(made.Part, dome, rim, Up, 8 * s).Curvature, 0, 1e-6);
        Assert.InRange(Across(made.Part, cap, top, Up, 4 * s).Curvature, 0, 1e-6);
        Assert.InRange(made.Report.End!.CurvatureFromRequested!.Value.Value, 0, 1e-6);
        // And with three sections, and one end G2 and the other G1 or square
        var three = Built([rim, Scaled(5, 12, s), top], new ModelLoftOptions { Start = new SectionCondition.Curvature(dome), End = new SectionCondition.Curvature(cap) });
        Assert.InRange(Across(three.Part, cap, top, Up, 4 * s).Curvature, 0, 1e-6);
        foreach (var end in new SectionCondition[] { new SectionCondition.Tangent(cap), new SectionCondition.Perpendicular(), new SectionCondition.Free() })
        {
            var mixed = Built([rim, top], new ModelLoftOptions { Start = new SectionCondition.Curvature(dome), End = end });
            Assert.InRange(Across(mixed.Part, dome, rim, Up, 8 * s).Curvature, 0, 1e-6);
            Assert.InRange(mixed.Report.End!.AngleFromRequested?.Radians ?? 0, 0, 1e-7);
        }
        // At the end only
        var last = Built([Scaled(6, 8, s), top], new ModelLoftOptions { End = new SectionCondition.Curvature(cap, 0.5) });
        Assert.InRange(Across(last.Part, cap, top, Up, 4 * s).Curvature, 0, 1e-6);
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(1e-3)]
    [InlineData(1e4)]
    public void Curvature_to_slanted_cylinders_a_spline_face_box_corners_and_holes(double s)
    {
        // A cylinder cut at a slant: the loft leaves the ellipse leaning, so the cylinder bends across it
        var slant = new Vector3D(0, -0.4, 1);
        var (cylinder, oval) = Cut(new Cylinder(10 * s, 40 * s), P(0, 0, 5 * s), slant, below: true);
        var leaning = Built([oval, Scaled(6, 40, s)], new ModelLoftOptions { Start = new SectionCondition.Curvature(cylinder.Faces()) });
        Assert.InRange(Across(leaning.Part, cylinder.Faces(), oval, slant.Normalized(), 12 * s).Curvature, 0, 1e-6);
        // A loft's own B-spline side, bent
        var ellipse = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Level(0), 12 * s, 5 * s))).Value]).Value;
        var first = Built([ellipse, Scaled(10, 10, s), Scaled(8, 20, s)], new ModelLoftOptions()).Part;
        var next = Built([Scaled(8, 20, s), Scaled(6, 30, s), Scaled(5, 40, s)], new ModelLoftOptions { Start = new SectionCondition.Curvature(first.Faces()) });
        Assert.InRange(Across(next.Part, first.Faces(), Scaled(8, 20, s), Up, 8 * s).Curvature, 0, 1e-6);
        // A box's sides, with corners
        var box = Extrude(ShapeFactory.FromWires(Rect(20 * s, 20 * s, 0), [], fix: true).Value, 10 * s).Value;
        var boxed = Built([Rect(20 * s, 20 * s, 10 * s), Rect(10 * s, 10 * s, 30 * s)], new ModelLoftOptions { Start = new SectionCondition.Curvature(box.Faces()) });
        Assert.InRange(Across(boxed.Part, box.Faces(), Rect(20 * s, 20 * s, 10 * s), Up, 14 * s).Curvature, 0, 1e-6);
        // A tube cut at a slant: its hole carried through with the bore's bending
        var tube = Extrude(Holed(Scaled(10, 0, s), Scaled(4, 0, s)), 40 * s).Value;
        var (cutTube, _) = Cut(tube, P(0, 0, 5 * s), slant, below: true);
        var face = cutTube.Faces().Single(f => f.ToSurface().Value.TryGetPlane(out var pl) && Math.Abs(pl.Axis.Direction.Z) < 1 - 1e-9 && f.InnerWires().Count() == 1);
        var bored = Built([face, Holed(Scaled(7, 40, s), Scaled(3, 40, s))], new ModelLoftOptions { Start = new SectionCondition.Curvature(cutTube.Faces(), 0.5) });
        Assert.InRange(bored.Report.Start!.CurvatureFromRequested!.Value.Value, 0, 1e-6);
        Assert.InRange(Across(bored.Part, cutTube.Faces(), face.InnerWires().Single(), slant.Normalized(), 12 * s).Curvature, 0, 1e-6);
        Assert.InRange(Across(bored.Part, cutTube.Faces(), face.OuterWire().Value, slant.Normalized(), 12 * s).Curvature, 0, 1e-6);
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(1e-3)]
    [InlineData(1e4)]
    public void Curvature_holds_in_every_direction_on_spline_faces_and_at_corners(double s)
    {
        // Review 1 of L5: G2 chained onto a loft's B-spline side, which matched across the edge but not oblique to it (its
        // twist, 1.4e-6 of the face's curvature); now refined until it does, measured on the made surfaces both ways
        var ellipse = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Level(0), 12 * s, 5 * s))).Value]).Value;
        var first = Built([ellipse, Scaled(10, 10, s), Scaled(8, 20, s)], new ModelLoftOptions()).Part;
        var chained = Built([Scaled(8, 20, s), Scaled(6, 30, s), Scaled(5, 40, s)], new ModelLoftOptions { Start = new SectionCondition.Curvature(first.Faces()) });
        Assert.InRange(chained.Report.Start!.CurvatureFromRequested!.Value.Value, 0, 1e-6);
        Assert.NotNull(chained.Report.Start!.CurvatureAlongSection);
        Assert.InRange(Across(chained.Part, first.Faces(), Scaled(8, 20, s), Up, 8 * s).Curvature, 0, 1e-6);
        // A straight-sided B-spline side, whose first round of refinement doesn't halve the difference (1.5e-3, then
        // 7.8e-4, then 3.1e-4) though it converges after: it isn't refused as stalled
        var straight = Built([ellipse, Scaled(8, 20, s)], new ModelLoftOptions { End = new SectionCondition.Perpendicular() }).Part;
        var onward = Built([Scaled(8, 20, s), Scaled(6, 30, s), Scaled(5, 40, s)], new ModelLoftOptions { Start = new SectionCondition.Curvature(straight.Faces()) });
        Assert.InRange(Across(onward.Part, straight.Faces(), Scaled(8, 20, s), Up, 8 * s).Curvature, 0, 1e-6);
        // The square end of a square-to-circle loft's sides, its corners included, which was refused at 1.31e-6
        var square = Rect(20 * s, 20 * s, 0);
        var sides = Built([square, Scaled(9, 15, s), Scaled(8, 20, s)], new ModelLoftOptions()).Part;
        var down = Built([square, Scaled(7, -20, s)], new ModelLoftOptions { Start = new SectionCondition.Curvature(sides.Faces()) });
        Assert.InRange(down.Report.Start!.CurvatureFromRequested!.Value.Value, 0, 1e-6);
        Assert.InRange(Across(down.Part, sides.Faces(), square, Up, 20 * s).Curvature, 0, 1e-6);
    }

    [Theory]
    [InlineData(11.087855824775927, 4.171391295348942, 10.80949362172256, 5.074628001113715, 22.20459609395107, 1.0467643763622103, false, 1e-3)]
    [InlineData(10.713609439653162, 4.65236587666551, 9.514394876786692, 6.180318308146819, 22.224733763013376, 1.1673280748852193, true, 1.0)]
    // Review 3 of L5, its sweep's seed 11, k = 39: 9.94e-7 reported, 1.002e-6 measured independently, before the curvature
    // field was refined against the loft's own measure, both terms together (decision 3264)
    [InlineData(15.940107002826458, 8.83914195785259, 9.82757007089796, 6.18994545060673, 25.75561992626433, 0.7731870635287776, true, 1.0)]
    public void Curvature_chained_onto_a_loft_holds_between_its_measured_points(double a, double b, double r1, double r2, double h, double weight, bool noOvershoot, double s)
    {
        // Review 2 of L5, its sweep's seeds 4 and 39: G2 chained onto an ellipse-to-circle loft's side, measured at 1000
        // points of the edge, against the section's size as the loft takes it (the largest distance from its centroid)
        var ellipse = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Frame3D.At(P(0, 0, 0), new Vector3D(1, 0, 0), Up), Math.Max(a, b) * s, Math.Min(a, b) * s))).Value]).Value;
        var first = Built([ellipse, Scaled(r1, h / 2, s), Scaled(r2, h, s)], new ModelLoftOptions { Interpolation = noOvershoot ? LoftInterpolation.NoOvershoot : LoftInterpolation.Smooth }).Part;
        var made = Built([Scaled(r2, h, s), Scaled(r2 * 0.7, h + 12, s)], new ModelLoftOptions { Start = new SectionCondition.Curvature(first.Faces(), weight) });
        Assert.InRange(made.Report.Start!.CurvatureFromRequested!.Value.Value, 0, 1e-6);
        var (curvature, angle) = Across(made.Part, first.Faces(), Scaled(r2, h, s), Up, r2 * s, points: 1000);
        Assert.InRange(curvature, 0, 1e-6);
        Assert.InRange(angle, 0, 1e-7);
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(1e-3)]
    [InlineData(1e4)]
    public void Curvature_with_NoOvershoot_takes_a_quintic_end_span(double s)
    {
        // Decision 3265: every span the monotone cubic raised to degree 5 exactly, the end span's first three poles set by
        // the section, its derivative and its second derivative, so G2 is exact; 2, 3 and 5 sections, one end and both
        var (dome, rim) = Dome(s);
        var (cap, top) = Cap(s);
        var start = new ModelLoftOptions { Interpolation = LoftInterpolation.NoOvershoot, Start = new SectionCondition.Curvature(dome) };
        foreach (var sections in new List<Shape>[] { [rim, Scaled(4, 20, s)], [rim, Scaled(6, 12, s), Scaled(4, 20, s)], [rim, Scaled(7, 10, s), Scaled(6, 14, s), Scaled(5, 17, s), Scaled(4, 20, s)] })
        {
            var made = Built(sections, start);
            Assert.Equal(5, made.Report.LargestDegree.V);
            Assert.InRange(made.Report.Start!.AngleFromRequested!.Value.Radians, 0, 1e-12);
            // The figure reported is the proof's bound where the search is spared (decision 3217): within the tolerance
            // and at least the bound; the loft's own bending, measured independently, is exact to rounding
            Assert.InRange(made.Report.Start.CurvatureFromRequested!.Value.Value, made.Report.Start.CurvatureFromRequestedBound!.Value.Value, 1e-6);
            var (curvature, angle) = Across(made.Part, dome, rim, Up, 8 * s);
            Assert.InRange(curvature, 0, 1e-12);
            Assert.InRange(angle, 0, 1e-12);
            // Its sections shrink as the loft rises and the dome bends in: the overshoot is none, proved from the poles
            // where they keep between their sections, else measured; never claimed proved where it isn't
            Assert.InRange(made.Report.Overshoot.Largest.Value, 0, 1e-9);
        }
        // The middle section as it is gives poles that keep between it and its neighbors: proved
        Assert.True(Built([rim, Scaled(6, 12, s), Scaled(4, 20, s)], start).Report.Overshoot.Proved);
        // Both ends, two sections (a full quintic Hermite) and three; the cap's bending carries the loft out, measured and
        // warned, and not proved
        foreach (var sections in new List<Shape>[] { [rim, top], [rim, Scaled(5, 12, s), top] })
        {
            var made = Loft(sections, start with { End = new SectionCondition.Curvature(cap) });
            Assert.True(made.IsSuccess, made.Error?.Message);
            Assert.True(made.Value.Part.IsValid);
            Assert.Equal(5, made.Value.Report.LargestDegree.V);
            Assert.InRange(Across(made.Value.Part, dome, rim, Up, 8 * s).Curvature, 0, 1e-12);
            Assert.InRange(Across(made.Value.Part, cap, top, Up, 4 * s).Curvature, 0, 1e-12);
            // The proof's bound where the search is spared (decision 3217); the loft's bending itself is exact, above
            Assert.InRange(made.Value.Report.End!.CurvatureFromRequested!.Value.Value, made.Value.Report.End.CurvatureFromRequestedBound!.Value.Value, 1e-6);
            Assert.False(made.Value.Report.Overshoot.Proved);
            Assert.True(made.Value.Report.Overshoot.Largest.Value > 0.1);
            var warning = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftOvershoot);
            // No weight is promised to keep a quintic end span within its sections
            Assert.DoesNotContain(warning.Values, v => v.Name.StartsWith("largest-", StringComparison.Ordinal) && v.Name.EndsWith("weight-without-overshoot", StringComparison.Ordinal));
        }
        // At the end only, at half weight
        var last = Built([Scaled(6, 8, s), top], new ModelLoftOptions { Interpolation = LoftInterpolation.NoOvershoot, End = new SectionCondition.Curvature(cap, 0.5) });
        Assert.InRange(Across(last.Part, cap, top, Up, 4 * s).Curvature, 0, 1e-12);
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(1e-3)]
    [InlineData(1e4)]
    public void Curvature_with_NoOvershoot_warns_naming_the_end_and_a_weight_proved(double s)
    {
        // Review 4, S1 (decision 3267): at weight 2 the dome's quintic end span carries the loft 21% of its size past its
        // sections; the warning names the curvature end, and the largest of a half, a quarter and a tenth of its weight at
        // which the loft is proved within them: a quarter, 0.5
        var (dome, rim) = Dome(s);
        var made = Loft([rim, Scaled(4, 20, s)], new ModelLoftOptions { Interpolation = LoftInterpolation.NoOvershoot, Start = new SectionCondition.Curvature(dome, 2) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.InRange(made.Value.Report.Overshoot.Largest.Value, 0.2, 0.22);
        var warning = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftOvershoot);
        Assert.Contains("curvature end at section 1", warning.Message);
        var weight = Value(warning, "start-weight-proved-without-overshoot");
        Assert.Equal(0.5, weight, 12);
        var proved = Built([rim, Scaled(4, 20, s)], new ModelLoftOptions { Interpolation = LoftInterpolation.NoOvershoot, Start = new SectionCondition.Curvature(dome, weight) });
        Assert.True(proved.Report.Overshoot.Proved);
        // Decision 3595: proved, a bound of the proof's tolerance (1e-12 of max(1, size): absolute at s 0.001) and its rounding,
        // never below the dense measure's rounding allowance (decision 3515)
        Assert.Equal(FigureBasis.Proved, proved.Report.Overshoot.Largest.Basis);
        Assert.InRange(proved.Report.Overshoot.Largest.Value, 0, 1e-9);
        // A loft that is proved doesn't warn, so nothing is built again for it
        var three = Loft([rim, Scaled(6, 14, s), Scaled(4, 20, s)], new ModelLoftOptions { Interpolation = LoftInterpolation.NoOvershoot, Start = new SectionCondition.Curvature(dome, 0.5) });
        Assert.True(three.Value.Report.Overshoot.Proved);
        Assert.DoesNotContain(three.Diagnostics, d => d.Code == ModelingDiagnostics.LoftOvershoot);
    }

    [Fact]
    public void Curvature_that_refining_cannot_reach_is_refused_at_once()
    {
        // A box fused with a cylinder its side all but touches (1e-3 rad), cut at a slant: a sliver of cylinder 0.02 mm
        // long between corners all but tangent, whose twist the loft couldn't follow (4e-4 of the face's curvature,
        // silently, before review 1). Given the part above the cut, under the loft, it was refused: since review 9 for
        // its angle (2e-7 rad) beside the faces' corners, where the box's side, holding the sliver's points within the
        // hold distance past its own boundary, carried on farther. Given the part below, beyond the section (decision
        // 3275), the sliver is taken where it holds the section inside its boundary (review 10's S1), and the loft
        // follows each face, meeting the faces' corners as a box's: built, G1 to the face under each point by position
        var c = 10 * Math.Cos(1e-3);
        var fused = new Box(30, 40, 40, placement: Placement.FromFrame(Frame3D.At(P(c - 15, 0, 0), new Vector3D(1, 0, 0), Up))).Add(new Cylinder(10, 40)).Value;
        var slant = new Vector3D(0.4, 0, 1);
        var (part, cut) = Cut(fused, P(0, 0, 5), slant, below: true);
        var corner = Built([cut, Rect(20, 20, 40)], new ModelLoftOptions { Start = new SectionCondition.Curvature(part.Faces()) });
        Assert.InRange(corner.Report.Start!.AngleFromRequested!.Value.Radians, 0, 1e-7);
        Assert.InRange(corner.Report.Start.CurvatureFromRequested!.Value.Value, 0, 1e-6);
        var half = 10 * Math.Sin(1e-3);
        // The loft's sides: not its caps (level at the top, the cut's plane at the bottom)
        var sn = slant.Normalized();
        var sides = corner.Part.Faces().Where(f => !(f.ToSurface().Value.TryGetPlane(out var pl)
            && (Math.Abs(pl.Axis.Direction.Z) > 0.99 || Math.Abs(pl.Axis.Direction.X * sn.X + pl.Axis.Direction.Y * sn.Y + pl.Axis.Direction.Z * sn.Z) > 1 - 1e-9))).ToList();
        var measured = 0;
        // The section across the sliver and the box's side either side of it: on the cylinder or the plane x = c, and on
        // the cut's plane 0.4 x + z = 5
        for (int i = 0; i <= 800; i++)
        {
            var y = half * (-4 + 8.0 * i / 800);
            var onSliver = Math.Abs(y) < half * (1 - 1e-6);
            if (!onSliver && !(Math.Abs(y) > half * (1 + 1e-6)))
                continue;
            var x = onSliver ? Math.Sqrt(100 - y * y) : c;
            var p = P(x, y, 5 - 0.4 * x);
            var want = onSliver ? new Vector3D(p.X, p.Y, 0).Normalized() : new Vector3D(1, 0, 0);
            foreach (var side in sides.Where(f => f.ParametersOf(p).Gap < 1e-7))
            {
                var (uv, _) = side.ParametersOf(p);
                var nd = side.ToSurface().Value.Normal(uv.X, uv.Y);
                var n = new Vector3D(nd.X, nd.Y, nd.Z);
                Assert.InRange(Math.Atan2(n.Cross(want).Magnitude, Math.Abs(n.Dot(want))), 0, 1e-9);
                measured++;
            }
        }
        Assert.True(measured > 700, $"{measured} points measured");
        // A profile with a C1 knot (its curvature jumps), extruded and cut at a slant: refused once refining stalls (two
        // rounds in a row that don't bring the difference below 0.6 of the last's), not after every round (half a
        // gigabyte before review 1)
        var poles = new[] { P(10, 0, 0), P(10, 8, 0), P(0, 12, 0), P(-10, 8, 0), P(-10, -8, 0), P(0, -12, 0), P(10, -8, 0), P(10, 0, 0) };
        var profile = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(new BSplineCurve3D(poles, [0, 0.25, 0.5, 0.75, 1], [4, 1, 2, 1, 4], 3)).Value]).Value;
        var prism = Extrude(ShapeFactory.FromWires(profile, [], fix: true).Value, 30).Value;
        var (kinked, kinkedCut) = Cut(prism, P(0, 0, 10), new Vector3D(0.3, 0.2, 1), below: true);
        var before = GC.GetAllocatedBytesForCurrentThread();
        var jump = Refused([kinkedCut, Circle(5, 40)], new ModelLoftOptions { Start = new SectionCondition.Curvature(kinked.Faces()) });
        Assert.Equal(ModelingDiagnostics.LoftInexact, jump.Code);
        Assert.InRange(GC.GetAllocatedBytesForCurrentThread() - before, 0, 320L << 20);
    }

    [Fact]
    public void Curvature_across_a_joint_between_faces_inside_an_edge_is_refined_until_it_holds()
    {
        // Review 2 of L5: a square-to-circle loft's side, split at the circle's seam into two faces meeting with equal
        // curvature in the middle of a square's edge. Its curvature field only halves its difference each round there
        // (the curvature's slope jumps), and so reaches the tolerance at the points it is refined at: no longer refused
        // as stalled, it went on to the self-intersection check, which refuses this narrowing loft as it did before
        // review 1. Since decision 3273 each piece is split where the section changes face and searched in the face's
        // parameter too, which comes within 1.4e-5 mm of the joint and finds the field 1.48e-6 off there, which halving
        // the field's spans six times doesn't reach: refused for that instead, loudly either way
        var square = Rect(20, 20, 0);
        var sides = Built([square, Scaled(9, 15, 1), Scaled(8, 20, 1)], new ModelLoftOptions()).Part;
        var down = Refused([square, Rect(12, 12, -20)], new ModelLoftOptions { Start = new SectionCondition.Curvature(sides.Faces()) });
        if (down.Code == ModelingDiagnostics.LoftInexact)
        {
            Assert.Contains("curvature end couldn't follow its faces' bending", down.Message);
            Assert.True(Value(down, "largest") > 1e-6, down.Message);
        }
        else
            Assert.Equal(ModelingDiagnostics.LoftNotProved, down.Code);
    }

    [Theory]
    [InlineData(1.0, 1.0)]
    [InlineData(1.0, 0.5)]
    [InlineData(1e4, 1.0)]
    [InlineData(1e4, 0.5)]
    [InlineData(1e-3, 1.0)]
    public void Curvature_onto_faces_meeting_inside_a_section_edge_at_its_own_knots_builds(double s, double weight)
    {
        // Review 3 of L5: a slot given as one rational B-spline edge, its knots at the line/arc joints, on a slot prism's
        // four faces. The faces' joints lie at the curve's own knots, where a knot beside them added a sliver span and
        // the loft couldn't be proved; and along the edge, the curve's curvature jumps there (it is only C1), which the
        // report compared against the face on the other side
        var c = Math.Sqrt(0.5);
        var poles = new[] { P(-10, -5, 10), P(0, -5, 10), P(10, -5, 10), P(15, -5, 10), P(15, 0, 10), P(15, 5, 10), P(10, 5, 10), P(0, 5, 10), P(-10, 5, 10), P(-15, 5, 10), P(-15, 0, 10), P(-15, -5, 10), P(-10, -5, 10) };
        var slot = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(new BSplineCurve3D([.. poles.Select(p => P(p.X * s, p.Y * s, p.Z * s))],
            [0, 1, 2, 3, 4, 5, 6], [3, 2, 2, 2, 2, 2, 3], 2, false, [1, 1, 1, c, 1, c, 1, 1, 1, c, 1, c, 1])).Value]).Value;
        var (top, _) = Cut(Extrude(new SlotOverall(30 * s, 10 * s), 30 * s).Value, P(0, 0, 10 * s), Up, below: true);
        var made = Loft([slot, Scaled(4, 30, s)], new ModelLoftOptions { Start = new SectionCondition.Curvature(top.Faces(), weight) });
        if (s < 1)
        {
            // At 1e-3 L1's tangent field strays past 1e-7 rad on these faces (its hold distances are absolute below a
            // millimeter), as Tangent's does: refused on that, as before the joints were looked for
            Assert.Equal(ModelingDiagnostics.LoftInexact, made.Error?.Code);
            return;
        }
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Part.IsValid);
        var end = made.Value.Report.Start!;
        Assert.InRange(end.CurvatureFromRequested!.Value.Value, 0, 1e-6);
        Assert.InRange(end.CurvatureAlongSection!.Value.Value, 0, 1e-4);
        Assert.InRange(Across(made.Value.Part, top.Faces(), slot, Up, 15 * s).Curvature, 0, 1e-6);
    }

    [Fact]
    public void A_tangent_end_is_measured_as_finely_as_its_field_is_made()
    {
        // Review 1 of L5: a torus cut at a slant (its sections approximate B-splines), lofted Tangent: its field met 1e-7 rad
        // at its own points, but between the nine a column it was measured at it strayed 1.73e-7; measured at every knot
        // and the field's own points, it is refused, loudly
        var torus = new Torus(20, 5);
        var cut = Split(torus, Frame3D.At(P(0, 0, -2), new Vector3D(0, -0.15, 1).Cross(new Vector3D(0, 1, 0)), new Vector3D(0, -0.15, 1)), Keep.Bottom).Value;
        var n = new Vector3D(0, -0.15, 1).Normalized();
        var face = cut.Faces().Single(f => f.ToSurface().Value.TryGetPlane(out var pl) && Math.Abs(pl.Axis.Direction.X * n.X + pl.Axis.Direction.Y * n.Y + pl.Axis.Direction.Z * n.Z) > 1 - 1e-9);
        foreach (SectionCondition end in new SectionCondition[] { new SectionCondition.Tangent(cut.Faces()), new SectionCondition.Curvature(cut.Faces()) })
        {
            var refused = Refused([face, Holed(Circle(27, 12), Circle(14, 12))], new ModelLoftOptions { Start = end });
            Assert.Equal(ModelingDiagnostics.LoftInexact, refused.Code);
            Assert.InRange(Value(refused, "largest"), 1e-7, 1e-6);
        }
    }

    [Fact]
    public void Faces_meeting_smoothly_but_bending_differently_across_the_section_are_refused()
    {
        // A slot's sides cut at a slant: where each flat side meets a round end the two are tangent, but the loft leaves
        // leaning, and across the section the plane doesn't bend while the cylinder does
        var slot = Extrude(new SlotOverall(30, 10), 30).Value;
        var (top, cut) = Cut(slot, P(0, 0, 10), new Vector3D(0.4, 0, 1), below: true);
        var refused = Refused([cut, Circle(4, 30)], new ModelLoftOptions { Start = new SectionCondition.Curvature(top.Faces()) });
        Assert.Equal(ModelingDiagnostics.LoftFacesCurvatureDiffer, refused.Code);
        Assert.Equal(0, Value(refused, "section"));
        Assert.Equal(0, Value(refused, "curvature-before") * Value(refused, "curvature-after"));
        Assert.True(Math.Abs(Value(refused, "curvature-before") - Value(refused, "curvature-after")) > 1e-3);
        Assert.Contains("bend differently", refused.Message);
        // Cut level, the loft leaves straight up and neither bends across: built, and G2
        var (level, ring) = Cut(slot, P(0, 0, 10), Up, below: true);
        var made = Built([ring, Circle(4, 30)], new ModelLoftOptions { Start = new SectionCondition.Curvature(level.Faces()) });
        Assert.InRange(Across(made.Part, level.Faces(), ring, Up, 15).Curvature, 0, 1e-6);
        // Tangent there builds
        Built([cut, Circle(4, 30)], new ModelLoftOptions { Start = new SectionCondition.Tangent(top.Faces()) });
    }

    [Fact]
    public void A_curvature_end_s_weight_is_searched_as_a_tangent_end_s()
    {
        var (dome, rim) = Dome(1);
        var refused = Refused([rim, Circle(4, 20)], new ModelLoftOptions { Start = new SectionCondition.Curvature(dome, 2) });
        Assert.Equal(ModelingDiagnostics.LoftNotProved, refused.Code);
        var largest = Value(refused, "largest-start-weight");
        Assert.InRange(largest, 0.5, 2);
        var held = Built([rim, Circle(4, 20)], new ModelLoftOptions { Start = new SectionCondition.Curvature(dome, largest) });
        Assert.InRange(Across(held.Part, dome, rim, Up, 8).Curvature, 0, 1e-6);
        Assert.False(Loft([rim, Circle(4, 20)], new ModelLoftOptions { Start = new SectionCondition.Curvature(dome, largest * 1.05) }).IsSuccess);
        foreach (var weight in new[] { 0.2, 0.6 })
            Assert.InRange(Across(Built([rim, Circle(4, 20)], new ModelLoftOptions { Start = new SectionCondition.Curvature(dome, weight) }).Part, dome, rim, Up, 8).Curvature, 0, 1e-6);
    }

    // ---- Curvature with rails (decision 3266) ----

    // The dome's meridians from its rim (r 8, z 6) to the circle r 6 at z 8, exact arcs on the sphere, at angle phi
    private static Curve Meridian(double phi, double s)
    {
        Point3D On(double c) { var r = 10 * Math.Sqrt(1 - c * c); return P(r * Math.Cos(phi) * s, r * Math.Sin(phi) * s, 10 * c * s); }
        return new ThreePointArc(On(0.6), On(0.7), On(0.8));
    }

    private static readonly double[] Quarters = [0, Math.PI / 2, Math.PI, 3 * Math.PI / 2];

    private static ModelLoftOptions WithRails(SectionCondition start, IEnumerable<Curve> rails, LoftInterpolation rule = LoftInterpolation.Smooth) =>
        new() { Interpolation = rule, Rails = [.. rails.Select(r => new LoftRail(r))], Start = start };

    // G2 measured independently on the loft as made, its own measure agreeing, and every rail followed exactly
    private static void HoldsWithRails(LoftedPart made, IEnumerable<Face> faces, Wire section, double size)
    {
        Assert.InRange(Across(made.Part, faces, section, Up, size).Curvature, 0, 1e-6);
        Assert.InRange(made.Report.Start!.CurvatureFromRequested!.Value.Value, 0, 1e-6);
        Assert.InRange(made.Report.Start!.AngleFromRequested!.Value.Radians, 0, 1e-7);
        Assert.All(made.Report.Rails, r => Assert.InRange(r.Deviation.Value, 0, 1e-7 * Math.Max(1, size)));
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(1e-3)]
    [InlineData(1e4)]
    public void Curvature_with_rails_on_a_surface_of_revolution_builds(double s)
    {
        // Rails along the dome's meridians: each similar map carries the circle round the axis, the surface the sphere
        var (dome, rim) = Dome(s);
        var curvature = new SectionCondition.Curvature(dome);
        foreach (var rails in new[] { Quarters, [0, Math.PI] })
            HoldsWithRails(Built([rim, Circle(6 * s, 8 * s)], WithRails(curvature, rails.Select(phi => Meridian(phi, s)))), dome, rim, 8 * s);
        // NoOvershoot too, its end span a quintic (decision 3265): G2 as exactly, its overshoot measured
        HoldsWithRails(Built([rim, Circle(6 * s, 8 * s)], WithRails(curvature, Quarters.Select(phi => Meridian(phi, s)), LoftInterpolation.NoOvershoot)), dome, rim, 8 * s);
        // One rail moves the section's centre with it, so the loft leaves the dome at an angle: refused as that, naming the rail
        var one = Refused([rim, Circle(6 * s, 8 * s)], WithRails(curvature, [Meridian(0.3, s)]));
        Assert.Equal(ModelingDiagnostics.LoftRailAgainstEnd, one.Code);
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(1e-3)]
    [InlineData(1e4)]
    public void Curvature_with_rails_holds_beside_rails_unlike_the_sections(double s)
    {
        // A cylinder's side below z 0, to a square at z 30: rails to its corners leaving straight up, unbent (Béziers whose
        // first three points are in line), dissimilar maps between them; and translates of one curve carrying the circle,
        // four and one
        var cylinder = new Cylinder(10 * s, 40 * s, placement: Placement.FromFrame(Frame3D.At(P(0, 0, -20 * s), new Vector3D(1, 0, 0), Up)));
        var side = ((Shape)cylinder).Faces().Where(f => !f.ToSurface().Value.TryGetPlane(out _)).ToList();
        var curvature = new SectionCondition.Curvature(side);
        Curve Rising(double phi, Point3D to)
        {
            var (x, y) = (10 * s * Math.Cos(phi), 10 * s * Math.Sin(phi));
            return new Bezier(P(x, y, 0), P(x, y, 6 * s), P(x, y, 12 * s), to);
        }
        var corners = Quarters.Select(phi => phi + Math.PI / 4).Select(phi => Rising(phi, P(6 * s * Math.Sign(Math.Cos(phi)), 6 * s * Math.Sign(Math.Sin(phi)), 30 * s))).ToList();
        HoldsWithRails(Built([Circle(10 * s, 0), Rect(12 * s, 12 * s, 30 * s)], WithRails(curvature, corners)), side, Circle(10 * s, 0), 10 * s);
        HoldsWithRails(Built([Circle(10 * s, 0), Rect(12 * s, 12 * s, 30 * s)], WithRails(curvature, [corners[0], corners[2]])), side, Circle(10 * s, 0), 10 * s);
        var shifted = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(P(8 * s, 0, 40 * s), new Vector3D(1, 0, 0), Up), 10 * s)).Value]).Value;
        var translates = Quarters.Select(phi => (Curve)new Bezier(P(10 * s * Math.Cos(phi), 10 * s * Math.Sin(phi), 0), P(10 * s * Math.Cos(phi), 10 * s * Math.Sin(phi), 10 * s),
            P(10 * s * Math.Cos(phi), 10 * s * Math.Sin(phi), 20 * s), P(10 * s * Math.Cos(phi) + 8 * s, 10 * s * Math.Sin(phi), 40 * s))).ToList();
        HoldsWithRails(Built([Circle(10 * s, 0), shifted], WithRails(curvature, translates)), side, Circle(10 * s, 0), 10 * s);
        HoldsWithRails(Built([Circle(10 * s, 0), shifted], WithRails(curvature, [translates[1]])), side, Circle(10 * s, 0), 10 * s);
    }

    [Fact]
    public void Curvature_with_rails_corrects_the_loft_between_them()
    {
        // The dome to a square, two rails to opposite corners bending as the sphere does (Béziers): between each rail and
        // the stops at the square's other corners the loft without rails is corrected through the maps, and refined
        var (dome, rim) = Dome(1);
        Curve Bent(double phi)
        {
            var (c, si) = (Math.Cos(phi), Math.Sin(phi));
            var (p0, t, inward) = (P(8 * c, 8 * si, 6), new Vector3D(-0.6 * c, -0.6 * si, 0.8), new Vector3D(-0.8 * c, -0.8 * si, -0.6));
            return new Bezier(p0, p0 + 3 * t, p0 + 6 * t + 1.35 * inward, P(4 * Math.Sign(c), 4 * Math.Sign(si), 20));
        }
        var made = Built([rim, Rect(8, 8, 20)], WithRails(new SectionCondition.Curvature(dome), [Bent(Math.PI / 4), Bent(5 * Math.PI / 4)]));
        HoldsWithRails(made, dome, rim, 8);
        // Four corner rails, NoOvershoot: its quintic end span swung by the rails, the surface's degree along the loft
        // found to hold the slope leaving the section too (decision 3267: to positions alone it leaned 2.4e-7 rad off);
        // its overshoot warned, naming the curvature end
        var four = Loft([rim, Rect(8, 8, 20)], WithRails(new SectionCondition.Curvature(dome), [.. Quarters.Select(phi => Bent(phi + Math.PI / 4))], LoftInterpolation.NoOvershoot));
        Assert.True(four.IsSuccess, four.Error?.Message);
        Assert.True(four.Value.Part.IsValid);
        HoldsWithRails(four.Value, dome, rim, 8);
        Assert.Contains("curvature end at section 1", Assert.Single(four.Diagnostics, d => d.Code == ModelingDiagnostics.LoftOvershoot).Message);
        // The same rails at a Tangent end leave the dome bending otherwise: the correction is what holds it
        var tangent = Built([rim, Rect(8, 8, 20)], WithRails(new SectionCondition.Tangent(dome), [Bent(Math.PI / 4), Bent(5 * Math.PI / 4)]));
        Assert.True(Across(tangent.Part, dome, rim, Up, 8).Curvature > 1e-3);
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(1e-3)]
    [InlineData(1e4)]
    public void Curvature_with_rails_is_refused_where_the_rails_can_t_hold_it(double s)
    {
        var (dome, rim) = Dome(s);
        var curvature = new SectionCondition.Curvature(dome);
        // Rails leaving along the sphere but bending otherwise (check 1): refused before anything is built, naming the
        // rail and how far it is off
        Curve Off(double phi)
        {
            var (c, si) = (Math.Cos(phi), Math.Sin(phi));
            return new Bezier(P(8 * c * s, 8 * si * s, 6 * s), P(7.4 * c * s, 7.4 * si * s, 6.8 * s), P(6.3 * c * s, 6.3 * si * s, 7.4 * s), P(6 * c * s, 6 * si * s, 8 * s));
        }
        var against = Refused([rim, Circle(6 * s, 8 * s)], WithRails(curvature, Quarters.Select(Off)));
        Assert.Equal(ModelingDiagnostics.LoftRailAgainstEnd, against.Code);
        Assert.Equal(0, Value(against, "rail"));
        Assert.True(Value(against, "largest") > 1e-6);
        Assert.Contains("bends across section 1", against.Message);
        // A rail fitted to the loft's spacing (RailsByHeight) has no bending of its own to take: refused, naming the rail
        var byHeight = Refused([rim, Circle(6 * s, 8 * s)], WithRails(curvature, Quarters.Select(phi => Meridian(phi, s))) with { RailsByHeight = true });
        Assert.Equal(ModelingDiagnostics.LoftRailAgainstEnd, byHeight.Code);
        Assert.Contains("RailsByHeight", byHeight.Message);
        Assert.Equal(0, Value(byHeight, "rail"));
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(1e-3)]
    [InlineData(1e4)]
    public void Curvature_with_a_rail_drawn_as_several_curves_builds_as_one_curve(double s)
    {
        // A cylinder's side to a square, two corner rails, each a cubic Bézier: drawn whole, and split at t 0.3 into two
        // edges (the same curve, joined with the same tangent and curvature) whose join is inside the end's span. The rail's
        // bending at the end is its first piece's own, so both build and hold G2 (review 5, S2: the join was refused as a cut)
        var cylinder = new Cylinder(10 * s, 40 * s, placement: Placement.FromFrame(Frame3D.At(P(0, 0, -20 * s), new Vector3D(1, 0, 0), Up)));
        var side = ((Shape)cylinder).Faces().Where(f => !f.ToSurface().Value.TryGetPlane(out _)).ToList();
        var curvature = new SectionCondition.Curvature(side);
        Point3D[] Poles(double phi)
        {
            var (x, y) = (10 * s * Math.Cos(phi), 10 * s * Math.Sin(phi));
            return [P(x, y, 0), P(x, y, 6 * s), P(x, y, 12 * s), P(6 * s * Math.Sign(Math.Cos(phi)), 6 * s * Math.Sign(Math.Sin(phi)), 30 * s)];
        }
        Curve Split(Point3D[] q, double t)
        {
            Point3D L(Point3D a, Point3D b) => a + (b - a) * t;
            var (ab, bc, cd) = (L(q[0], q[1]), L(q[1], q[2]), L(q[2], q[3]));
            var (abc, bcd) = (L(ab, bc), L(bc, cd));
            var m = L(abc, bcd);
            return new Curve((Shape)ShapeFactory.FromEdges([new Bezier(q[0], ab, abc, m).Edges().First(), new Bezier(m, bcd, cd, q[3]).Edges().First()]).Value);
        }
        var phis = new[] { Math.PI / 4, 5 * Math.PI / 4 };
        var whole = Built([Circle(10 * s, 0), Rect(12 * s, 12 * s, 30 * s)], WithRails(curvature, phis.Select(phi => (Curve)new Bezier(Poles(phi)))));
        HoldsWithRails(whole, side, Circle(10 * s, 0), 10 * s);
        var joined = Built([Circle(10 * s, 0), Rect(12 * s, 12 * s, 30 * s)], WithRails(curvature, phis.Select(phi => Split(Poles(phi), 0.3))));
        HoldsWithRails(joined, side, Circle(10 * s, 0), 10 * s);
    }

    // A cubic Bézier rail leaving p0 on the faces along dir (made tangent to them) at speed a, its second derivative the
    // faces' bending along it, ending at end (review 5's attack rails)
    private static Curve RailOn(IList<Face> faces, Point3D p0, Vector3D dir, double a, Point3D end)
    {
        var face = faces.MinBy(f => f.ParametersOf(p0).Gap)!;
        var (uv, _) = face.ParametersOf(p0);
        var d = face.ToSurface().Value.Derivatives(uv.X, uv.Y, 2);
        var n = d.DerivativeU.Cross(d.DerivativeV).Normalized();
        var g = dir.Normalized() * a;
        var t = g - n * g.Dot(n);
        var (e, f, h) = (d.DerivativeU.Dot(d.DerivativeU), d.DerivativeU.Dot(d.DerivativeV), d.DerivativeV.Dot(d.DerivativeV));
        var det = e * h - f * f;
        var (t1, t2) = ((h * d.DerivativeU.Dot(t) - f * d.DerivativeV.Dot(t)) / det, (e * d.DerivativeV.Dot(t) - f * d.DerivativeU.Dot(t)) / det);
        var bend = t1 * t1 * d.DerivativeUU.Dot(n) + 2 * t1 * t2 * d.DerivativeUV.Dot(n) + t2 * t2 * d.DerivativeVV.Dot(n);
        var p1 = p0 + t / 3;
        return new Bezier(p0, p1, p1 + (p1 - p0) + n * bend / 6, end);
    }

    [Theory]
    // Review 6's M1: on the branch it read 9.24e-7 and was 1.13e-6 (a narrow bump across the edge between its samples)
    [InlineData(3.2, 5.140000000000001)]
    // Review 6's Q6: on integration a660daf89 it read 2.53e-7 and was 1.22e-6
    [InlineData(2.5, 5.0200000000000005)]
    public void Curvature_with_rails_measures_its_end_where_it_strays_most(double b, double a)
    {
        // A sphere of radius 10 kept below z = 6, lofted from its rim to an ellipse 6 by b at z = 20 on three rails 120°
        // apart, each leaving along the sphere at speed a, NoOvershoot: built, its own measure must find what an
        // independent one finds at 2000 points along the rim (decision 3271's search), within 1e-6
        var sphere = new Sphere(10);
        var below = Split(sphere, Frame3D.At(P(0, 0, 6), new Vector3D(1, 0, 0), Up), Keep.Bottom).Value;
        var dome = below.Faces().Where(x => !x.ToSurface().Value.TryGetPlane(out _)).ToList();
        var rim = below.Faces().Single(x => x.ToSurface().Value.TryGetPlane(out _)).OuterWire().Value;
        var top = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Level(20), 6, b))).Value]).Value;
        var rails = new[] { 0.0, 120, 240 }.Select(deg => deg * Math.PI / 180).Select(phi =>
            RailOn(dome, P(8 * Math.Cos(phi), 8 * Math.Sin(phi), 6), new Vector3D(-0.6 * Math.Cos(phi), -0.6 * Math.Sin(phi), 0.8), a, P(6 * Math.Cos(phi), b * Math.Sin(phi), 20)));
        var made = Loft([rim, top], WithRails(new SectionCondition.Curvature(dome), rails, LoftInterpolation.NoOvershoot));
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Part.IsValid);
        var own = made.Value.Report.Start!.CurvatureFromRequested!.Value.Value;
        var independent = Across(made.Value.Part, dome, rim, Up, 8, points: 2000).Curvature;
        Assert.InRange(independent, 0, 1e-6);
        Assert.InRange(own, 0, 1e-6);
        Assert.True(own >= 0.98 * independent, $"own {own:G3} reads under the independent {independent:G3}");
    }

    [Fact]
    public void Curvature_with_rails_far_from_the_origin_holds_or_is_refused_saying_so()
    {
        // The dome's lofts with rails along its meridians, moved 1e5 along x: there the surfaces' rounding is moved into
        // their curvature, so each loft either holds G2 within 1e-6 measured independently (its own measure within half
        // that, decision 3271), or is refused saying the loft lies far from the origin (review 5's S3, found after)
        const double ox = 1e5;
        Point3D Q(double x, double y, double z) => P(ox + x, y, z);
        var (above, rim) = Cut(new Sphere(10, placement: Placement.FromFrame(Frame3D.At(Q(0, 0, 0), new Vector3D(1, 0, 0), Up))), Q(0, 0, 6), Up, below: true);
        var dome = above.Faces().ToList();
        var curvature = new SectionCondition.Curvature(dome);
        var top = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(Q(0, 0, 8), new Vector3D(1, 0, 0), Up), 6)).Value]).Value;
        Curve Meridian(double phi)
        {
            Point3D On(double c) { var r = 10 * Math.Sqrt(1 - c * c); return Q(r * Math.Cos(phi), r * Math.Sin(phi), 10 * c); }
            return new ThreePointArc(On(0.6), On(0.7), On(0.8));
        }
        var (built, refused) = (0, 0);
        foreach (var (rails, rule) in new (double[], LoftInterpolation)[] { (Quarters, LoftInterpolation.Smooth), ([0, Math.PI], LoftInterpolation.Smooth),
            ([0, 2 * Math.PI / 3, 4 * Math.PI / 3], LoftInterpolation.Smooth), (Quarters, LoftInterpolation.NoOvershoot) })
        {
            var made = Loft([rim, top], WithRails(curvature, rails.Select(Meridian), rule));
            if (made.IsSuccess)
            {
                built++;
                Assert.True(made.Value.Part.IsValid);
                Assert.InRange(Across(made.Value.Part, dome, rim, Up, 8).Curvature, 0, 1e-6);
                Assert.InRange(made.Value.Report.Start!.CurvatureFromRequested!.Value.Value, 0, 0.5e-6);
            }
            else if (made.Error!.Code == ModelingDiagnostics.LoftInexact && made.Error.Message.Contains("bends across section"))
            {
                refused++;
                Assert.Contains("from the origin", made.Error.Message);
            }
            // Off Windows the last digits, 1e-11 there, may put a rail past the 1e-7 rad it may leave the dome's normal
            // plane by, which is refused first, as itself (macOS)
            else if (OperatingSystem.IsWindows() || made.Error.Code != ModelingDiagnostics.LoftRailAgainstEnd)
                Assert.Equal(ModelingDiagnostics.LoftInexact, made.Error.Code);
        }
        Assert.True(built > 0 || !OperatingSystem.IsWindows(), "none built");
    }

    // A cubic-by-quadratic B-spline face z = c(u) v² over y = 5v, x = 10u, on nu poles in u on uniform clamped knots, its
    // top row's height raised by eps about pole i0 (a Gaussian half a pole wide): a bump in how it bends across its edge
    // at v = 0, the segment (0,0,0)-(10,0,0), a few of its knot spans wide (review 7 of L5)
    private static Face Bumped(int nu, double eps, double i0)
    {
        var poles = new Point3D[nu * 3];
        for (int i = 0; i < nu; i++)
        {
            var x = 10.0 * i / (nu - 1);
            var c = 1 + eps * Math.Exp(-0.5 * Math.Pow((i - i0) / 0.5, 2));
            (poles[i * 3], poles[i * 3 + 1], poles[i * 3 + 2]) = (P(x, 0, 0), P(x, 2.5, 0), P(x, 5, c));
        }
        var knots = Enumerable.Range(0, nu - 2).Select(k => k / (double)(nu - 3)).ToArray();
        var counts = knots.Select((_, k) => k == 0 || k == knots.Length - 1 ? 4 : 1).ToArray();
        return ShapeFactory.FromSurface(new BSplineSurface(new Grid<Point3D>(poles, nu, 3), knots, [0.0, 1.0], counts, [3, 3], 3, 2), null, null, null, true).Value;
    }

    [Theory]
    // Review 7's M1: built on 2c811853e reading 2.09e-16, and 8.5e-6 measured independently (the section one span, the
    // bump between its points)
    [InlineData(400, 3e-5, 88.0, false)]
    // Review 7's Q2: read 2.37e-7, under the search's old floor of a quarter of the tolerance, and 3.91e-6; and 1.17e-7
    // against 2.12e-6
    [InlineData(120, 1.5e-5, 57.75, false)]
    [InlineData(120, 7.5e-6, 52.0, false)]
    // A bump within the tolerance: builds, reading 5.26e-7 against 5.23e-7 (2c811853e read 3.16e-8)
    [InlineData(120, 2e-6, 57.75, true)]
    public void Curvature_onto_a_spline_face_is_searched_between_its_knot_lines(int nu, double eps, double i0, bool builds)
    {
        // An open loft from the face's edge, a straight section of one span, to a parallel segment: built, an independent
        // measure at 2000 points finds it within 1e-6 and its own report reads at least 0.98 of that (decision 3272);
        // else refused, loudly, for the bending it couldn't follow
        var face = Bumped(nu, eps, i0);
        var section = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(0, 0, 0), P(10, 0, 0)).Value]).Value;
        var top = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(0, -8, 2.56), P(10, -8, 2.56)).Value]).Value;
        var made = SurfaceLoft([section, top], new ModelLoftOptions { Start = new SectionCondition.Curvature([face]) });
        if (!made.IsSuccess)
        {
            Assert.False(builds, made.Error!.Message);
            Assert.Equal(ModelingDiagnostics.LoftInexact, made.Error!.Code);
            Assert.Contains("curvature end couldn't follow its faces' bending", made.Error.Message);
            Assert.InRange(Value(made.Error, "largest"), 1e-6, 1e-4);
            return;
        }
        Assert.True(made.Value.Surface.IsValid);
        var own = made.Value.Report.Start!.CurvatureFromRequested!.Value.Value;
        var independent = Across(made.Value.Surface, [face], section, new Vector3D(0, 1, 0), 5, points: 2000).Curvature;
        Assert.InRange(independent, 0, 1e-6);
        Assert.True(own >= 0.98 * independent, $"own {own:G3} reads under the independent {independent:G3}");
    }

    // One Bézier patch of degree 20 by 2 (no knots), z = c(u) v² over y = 5v, its edge at v = 0 the segment (0,0,0)-(10,0,0):
    // its poles along the edge bunched by a 13th power about x = 3.7, so the face's parameter runs a thousand-fold and more
    // faster there than elsewhere, and its top row's height raised by eps about the middle pole (a Gaussian 0.7 of a pole
    // wide): a bump in its bending across the edge a tenth of the patch wide in its own parameter, a few hundredths of a
    // millimetre along the edge (review 8 of L5)
    private static (Face Face, BezierSurface Surface) Bunched(double eps)
    {
        const int degree = 20;
        var poles = new Point3D[(degree + 1) * 3];
        for (int i = 0; i <= degree; i++)
        {
            var s = 2.0 * i / degree - 1;
            var x = s < 0 ? 3.7 * (1 - Math.Pow(-s, 13)) : 3.7 + 6.3 * Math.Pow(s, 13);
            var c = 1 + eps * Math.Exp(-0.5 * Math.Pow((i - degree / 2.0) / 0.7, 2));
            (poles[i * 3], poles[i * 3 + 1], poles[i * 3 + 2]) = (P(x, 0, 0), P(x, 2.5, 0), P(x, 5, c));
        }
        var surface = new BezierSurface(new Grid<Point3D>(poles, degree + 1, 3));
        return (ShapeFactory.FromSurface(surface, null, null, null, true).Value, surface);
    }

    [Theory]
    // Review 8's M1: built on 84ce1a815 reading 1.02e-7, and 1.52e-6 measured independently (the points spread over the
    // loft's parameter, the face polynomial in its own)
    [InlineData(1.5e-5, false)]
    [InlineData(0.0, true)]
    public void Curvature_onto_a_face_whose_parameter_bunches_along_its_edge_is_searched_in_that_parameter(double eps, bool builds)
    {
        // An open loft from the face's edge, a straight section, to a parallel segment (decision 3273). Built, it must be
        // within 1e-6 measured independently at 2000 points spread evenly over the face's own parameter along the edge and
        // 2000 along the section, and its own report read at least 0.98 of that; else refused, loudly, for the bending it
        // couldn't follow, naming more than the tolerance
        var (face, surface) = Bunched(eps);
        var section = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(0, 0, 0), P(10, 0, 0)).Value]).Value;
        var top = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(0, -8, 2.56), P(10, -8, 2.56)).Value]).Value;
        var made = SurfaceLoft([section, top], new ModelLoftOptions { Start = new SectionCondition.Curvature([face]) });
        if (!made.IsSuccess)
        {
            Assert.False(builds, made.Error!.Message);
            Assert.Equal(ModelingDiagnostics.LoftInexact, made.Error!.Code);
            Assert.Contains("curvature end couldn't follow its faces' bending", made.Error.Message);
            Assert.InRange(Value(made.Error, "largest"), 1e-6, 1e-4);
            return;
        }
        Assert.True(made.Value.Surface.IsValid);
        var own = made.Value.Report.Start!.CurvatureFromRequested!.Value.Value;
        var inFace = Enumerable.Range(0, 2001).Select(i => (surface.Evaluate(i / 2000.0, 0), new Vector3D(1, 0, 0)));
        var independent = Math.Max(Across(made.Value.Surface, [face], section, new Vector3D(0, 1, 0), 5, at: inFace).Curvature,
            Across(made.Value.Surface, [face], section, new Vector3D(0, 1, 0), 5, points: 2000).Curvature);
        Assert.InRange(independent, 0, 1e-6);
        // Under 1e-12 both readings are rounding (eps 0 reads about 1e-15 on either), whose last bits the high-degree
        // cache moved (decision 3169): the 0.98 check means an under-read only above that
        Assert.True(own >= 0.98 * independent || independent < 1e-12, $"own {own:G3} reads under the independent {independent:G3}");
    }

    // The sphere of radius 10 kept below z = 6 and its rim, scaled by s about q (review 6's and 7's attack set)
    private static (List<Face> Faces, Wire Rim) Below(double s, Point3D q)
    {
        var sphere = new Sphere(10 * s, placement: Placement.FromFrame(Frame3D.At(q, new Vector3D(1, 0, 0), Up)));
        var below = Split(sphere, Frame3D.At(q + new Vector3D(0, 0, 6 * s), new Vector3D(1, 0, 0), Up), Keep.Bottom).Value;
        return ([.. below.Faces().Where(x => !x.ToSurface().Value.TryGetPlane(out _))], below.Faces().Single(x => x.ToSurface().Value.TryGetPlane(out _)).OuterWire().Value);
    }

    [Fact]
    public void Curvature_with_rails_on_a_small_part_off_the_origin_is_refused_saying_how_far()
    {
        // Review 7's S2: a part 1e-4 of the attack set's size, 9 mm from the origin, so ten thousand of its sizes. The
        // far-origin hold and the swing's local origin are both gated on distance over size (review 6's S1): four rails
        // leaving slowly are held to 5e-7 there and refused saying how far the loft lies; three rails to a triangle find no
        // B-spline of moderate degree, and say so with the same remedy (review 6's S3)
        const double s = 1e-4;
        Point3D Q(double x, double y, double z) => P(9 + x * s, y * s, z * s);
        var (dome, rim) = Below(s, Q(0, 0, 0));
        Curve Rail(double phi, double speed, Point3D end) =>
            RailOn(dome, Q(8 * Math.Cos(phi), 8 * Math.Sin(phi), 6), new Vector3D(-0.6 * Math.Cos(phi), -0.6 * Math.Sin(phi), 0.8), speed * s, end);
        var corners = new[] { 45.0, 135, 225, 315 }.Select(d => d * Math.PI / 180).ToArray();
        var square = ShapeFactory.Polygon([Q(4, 4, 20), Q(-4, 4, 20), Q(-4, -4, 20), Q(4, -4, 20)], closed: true).Value;
        var slow = corners.Select(c => Rail(c, 2, Q(4 * Math.Sign(Math.Cos(c)), 4 * Math.Sign(Math.Sin(c)), 20)));
        var held = Refused([rim, square], WithRails(new SectionCondition.Curvature(dome), slow));
        Assert.Equal(ModelingDiagnostics.LoftInexact, held.Code);
        Assert.Contains("bends across section 1", held.Message);
        Assert.Contains("lies 9 mm from the origin", held.Message);
        Assert.Contains("build it nearer the origin and move the part after", held.Message);
        var thirds = new[] { 30.0, 150, 270 }.Select(d => d * Math.PI / 180).ToArray();
        var triangle = ShapeFactory.Polygon([.. thirds.Select(a => Q(4 * Math.Cos(a), 4 * Math.Sin(a), 20))], closed: true).Value;
        var swung = Refused([rim, triangle], WithRails(new SectionCondition.Curvature(dome), thirds.Select(a => Rail(a, 9, Q(4 * Math.Cos(a), 4 * Math.Sin(a), 20)))));
        Assert.Equal(ModelingDiagnostics.LoftInexact, swung.Code);
        // (on macOS one is found, and refused as the four rails' is, for how it bends)
        if (OperatingSystem.IsWindows() || !swung.Message.Contains("bends across section 1", StringComparison.Ordinal))
            Assert.Contains("no B-spline of moderate degree", swung.Message);
        Assert.Contains("lies 9 mm from the origin", swung.Message);
        Assert.Contains("build it nearer the origin and move the part after", swung.Message);
    }

    [Fact]
    public void Curvature_with_rails_crossing_a_far_section_finds_the_crossing()
    {
        // Review 6's N4, by review 7's S2: two great-circle arcs of the dome's sphere, 0.4 and 0.75 rad long, through a
        // circle of the sphere at z 7.5 to a tilted quad, 1e5 from the origin. The crossing of the middle section's plane
        // is found with the coordinates' rounding allowed for, so the refusal is the honest one (the rails leave at
        // different speeds), not that a rail misses the section by 1.5e-11
        var q = P(1e5, 0, 0);
        var (dome, rim) = Below(1, q);
        Point3D Great(double phi, double alpha)
        {
            var (p0, m) = (new Vector3D(8 * Math.Cos(phi), 8 * Math.Sin(phi), 6), new Vector3D(-0.6 * Math.Cos(phi), -0.6 * Math.Sin(phi), 0.8));
            return q + (p0 * Math.Cos(alpha) + m * (10 * Math.Sin(alpha)));
        }
        Curve Arc(double phi, double run) => new ThreePointArc(Great(phi, 0), Great(phi, run / 2), Great(phi, run));
        var (c0, c2) = (Math.PI / 4, 5 * Math.PI / 4);
        var (a, b) = (Great(c0, 0.4), Great(c2, 0.75));
        var mid = a + (b - a) * 0.5;
        var h = new Vector3D(-1, 1, 0).Normalized() * 3;
        var quad = ShapeFactory.Polygon([a, mid + h, b, mid - h], closed: true).Value;
        var middle = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(q + new Vector3D(0, 0, 7.5), new Vector3D(1, 0, 0), Up), Math.Sqrt(100 - 7.5 * 7.5))).Value]).Value;
        var refused = Refused([rim, middle, quad], WithRails(new SectionCondition.Curvature(dome), [Arc(c0, 0.4), Arc(c2, 0.75)]));
        Assert.Equal(ModelingDiagnostics.LoftRailAgainstEnd, refused.Code);
        Assert.Contains("at different speeds", refused.Message);
        Assert.DoesNotContain("misses", refused.Message);
    }

    [Fact]
    public void Curvature_with_a_rail_fitted_for_uneven_crossings_is_refused_naming_it()
    {
        // Eight circles up a cylinder, evenly spaced; two straight rails, each a degree-1 B-spline through the crossings
        // whose parameter steps alternate 1 and 10 in opposite phase: the loft's spacing (their mean) is even and neither
        // rail's is, so no Möbius map chains across the sections and each is fitted (review 5, S2). A fit has no bending of
        // its own at the Curvature end: refused, naming the rail (the second: the first's alternation keeps its chained
        // Möbius map within bounds)
        var cylinder = new Cylinder(10, 40, placement: Placement.FromFrame(Frame3D.At(P(0, 0, -20), new Vector3D(1, 0, 0), Up)));
        var side = ((Shape)cylinder).Faces().Where(f => !f.ToSurface().Value.TryGetPlane(out _)).ToList();
        const int count = 8;
        var heights = Enumerable.Range(0, count).Select(i => 30.0 * i / (count - 1)).ToArray();
        Curve Alternating(double x, int phase)
        {
            var steps = new List<double> { 0 };
            for (int i = 1; i < count; i++)
                steps.Add(steps[^1] + ((i + phase) % 2 == 1 ? 1 : 10));
            List<double> knots = [0, 0, .. steps.Skip(1).Take(count - 2).Select(t => t / steps[^1]), 1, 1];
            return new BSpline(heights.Select(z => P(x, 0, z)), knots, 1);
        }
        var refused = Refused([.. heights.Select(z => (Shape)Circle(10, z))], WithRails(new SectionCondition.Curvature(side), [Alternating(10, 0), Alternating(-10, 1)]));
        Assert.Equal(ModelingDiagnostics.LoftRailAgainstEnd, refused.Code);
        Assert.Equal(1, Value(refused, "rail"));
        Assert.Equal(0, Value(refused, "section"));
        Assert.Contains("Rail 2 crosses the sections too unevenly", refused.Message);
        // At a Tangent end the fitted rails' loft folds, and each build is large (97,100 poles): the search for end weights
        // that build stops at its work limit, refused with the same code (decision 3270; it searched 9 builds, 7-14 s).
        // The limit counts poles, not time, so the outcome itself says it was reached: no clock here (review 6, N5)
        var folded = Refused([.. heights.Select(z => (Shape)Circle(10, z))], WithRails(new SectionCondition.Tangent(side), [Alternating(10, 0), Alternating(-10, 1)]));
        Assert.Equal(ConstructionDiagnostics.LoftFolds, folded.Code);
        Assert.Contains("more work than that search is allowed", folded.Message);
        Assert.DoesNotContain(folded.Values, x => x.Name == "largest-start-weight");
    }

    [Fact]
    public void Curvature_is_refused_where_it_can_t_be_built_soundly()
    {
        var (dome, rim) = Dome(1);
        var curvature = new SectionCondition.Curvature(dome);
        // Straight: no end conditions at all (NoOvershoot takes it in a quintic end span: decision 3265)
        Assert.Equal(ModelingDiagnostics.LoftOptionsConflict, Refused([rim, Circle(4, 20)], new ModelLoftOptions { Interpolation = LoftInterpolation.Straight, Start = curvature }).Code);
        // Rails are taken through their maps (decision 3266): see Curvature_with_rails_*
        // A point end has no faces
        Assert.Equal(ModelingDiagnostics.LoftOptionsConflict, Refused([rim, ShapeFactory.VertexAt(P(0, 0, 20))], new ModelLoftOptions { End = curvature }).Code);
        // A face the section isn't on
        Assert.Equal(ModelingDiagnostics.LoftFaceOffSection, Refused([Circle(8, 7), Circle(4, 20)], new ModelLoftOptions { Start = curvature }).Code);
        KerfAssert.Throws<ArgumentException>(() => new SectionCondition.Curvature([]));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => new SectionCondition.Curvature(dome, 0));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => new SectionCondition.Curvature(dome, double.NaN));
    }

    // ---- Taper ----

    // The point of the loft's sides nearest p, and its distance from the z axis
    private static (double Radius, double Z) Nearest(Part loft, Point3D p)
    {
        var best = loft.Faces().Where(f => !f.ToSurface().Value.TryGetPlane(out _)).Select(f => (Face: f, At: f.ParametersOf(p))).MinBy(x => x.At.Gap);
        var on = best.Face.ToSurface().Value.Derivatives(best.At.Parameters.X, best.At.Parameters.Y, 0).Point;
        return (Math.Sqrt(on.X * on.X + on.Y * on.Y), on.Z);
    }

    [Theory]
    [InlineData(1.0)]
    [InlineData(1e-3)]
    [InlineData(1e4)]
    public void A_taper_leans_the_loft_off_square_all_round(double s)
    {
        foreach (var deg in new[] { 10.0, -10.0, 45.0, -60.0 })
        {
            var made = Built([Scaled(10, 0, s), Scaled(8, 20, s)], new ModelLoftOptions { Start = new SectionCondition.Perpendicular(1, Degrees(deg)) });
            Assert.InRange(made.Report.Start!.AngleFromRequested!.Value.Radians, 0, 1e-7);
            // The surface leans off the section's normal by the taper all round, narrowing where positive
            Assert.Equal(Math.Abs(deg), made.Report.Start.AngleFromNormal!.Value.Degrees, 6);
            var (r, z) = Nearest(made.Part, P(10 * s, 0, 1e-3 * 20 * s));
            Assert.Equal(-Math.Tan(deg * Math.PI / 180), (r - 10 * s) / z, 2);
        }
        // At the last section, away from it is back along the loft: positive narrows the loft as it runs back from it
        var end = Built([Scaled(10, 0, s), Scaled(8, 20, s)], new ModelLoftOptions { End = new SectionCondition.Perpendicular(1, Degrees(20)) });
        var (rb, zb) = Nearest(end.Part, P(8 * s, 0, 20 * s - 1e-3 * 20 * s));
        Assert.Equal(-Math.Tan(20 * Math.PI / 180), (rb - 8 * s) / (20 * s - zb), 2);
        Assert.InRange(end.Report.End!.AngleFromRequested!.Value.Radians, 0, 1e-7);
    }

    [Fact]
    public void A_taper_on_corners_holes_and_more_sections_and_without_one_is_square_to_the_bit()
    {
        // A square: each side leans, and the corners run along the lines where neighboring sides' planes meet
        foreach (var rule in new[] { LoftInterpolation.Smooth, LoftInterpolation.NoOvershoot })
        {
            var square = Built([Rect(20, 20, 0), Rect(14, 14, 20)], new ModelLoftOptions { Interpolation = rule, Start = new SectionCondition.Perpendicular(1, Degrees(10)), End = new SectionCondition.Perpendicular(1, Degrees(-10)) });
            Assert.InRange(square.Report.Start!.AngleFromRequested!.Value.Radians, 0, 1e-7);
            Assert.InRange(square.Report.End!.AngleFromRequested!.Value.Radians, 0, 1e-7);
            foreach (var count in new[] { 3, 5 })
            {
                var sections = Enumerable.Range(0, count).Select(i => (Shape)Circle(10 - 2.0 * i / (count - 1), 20.0 * i / (count - 1))).ToList();
                var more = Built(sections, new ModelLoftOptions { Interpolation = rule, Start = new SectionCondition.Perpendicular(1, Degrees(15)), End = new SectionCondition.Perpendicular(0.5, Degrees(5)) });
                Assert.InRange(more.Report.Start!.AngleFromRequested!.Value.Radians, 0, 1e-7);
                Assert.InRange(more.Report.End!.AngleFromRequested!.Value.Radians, 0, 1e-7);
            }
        }
        // A hole leans away from the hole where the outer leans in: the solid narrows, the hole widens
        var holed = Built([Holed(Circle(20, 0), Circle(5, 0)), Holed(Circle(15, 20), Circle(4, 20))], new ModelLoftOptions { Start = new SectionCondition.Perpendicular(1, Degrees(10)) });
        Assert.InRange(holed.Report.Start!.AngleFromRequested!.Value.Radians, 0, 1e-7);
        var (rh, zh) = Nearest(holed.Part, P(5, 0, 0.02));
        Assert.Equal(Math.Tan(10 * Math.PI / 180), (rh - 5) / zh, 2);
        // No taper, or a taper of 0, is Perpendicular as before, to the bit
        var plain = Loft([Circle(10, 0), Circle(8, 20)], new ModelLoftOptions { Start = new SectionCondition.Perpendicular(1.5) }).Value.Part;
        var zero = Loft([Circle(10, 0), Circle(8, 20)], new ModelLoftOptions { Start = new SectionCondition.Perpendicular(1.5, Degrees(0)) }).Value.Part;
        Assert.Equal(LoftCatalogue.PolesHash(plain.Faces()), LoftCatalogue.PolesHash(zero.Faces()));
        Assert.Equal(new SectionCondition.Perpendicular(1.5), new SectionCondition.Perpendicular(1.5, Degrees(0)));
    }

    [Fact]
    public void Rails_flaring_as_a_taper_leans_hold_it()
    {
        // Rails leaving a circle leaning in by 15° alike (one growth about the centre) hold a 15° taper there
        var tan = Math.Tan(Math.PI / 12);
        Curve Rail(double t) => new Spline([
            new SplinePoint(P(10 * Math.Cos(t), 10 * Math.Sin(t), 0)) { Tangents = [new SplineTangent.Along(new Vector3D(-tan * Math.Cos(t), -tan * Math.Sin(t), 1))] },
            new SplinePoint(P(7 * Math.Cos(t), 7 * Math.Sin(t), 20)),
            new SplinePoint(P(8 * Math.Cos(t), 8 * Math.Sin(t), 40))]);
        var rails = new[] { 0, Math.PI / 2, Math.PI, 3 * Math.PI / 2 }.Select(t => new LoftRail(Rail(t))).ToList();
        var made = Built([Circle(10, 0), Circle(8, 40)], new ModelLoftOptions { Rails = [.. rails], Start = new SectionCondition.Perpendicular(1, Degrees(15)) });
        Assert.InRange(made.Report.Start!.AngleFromRequested!.Value.Radians, 0, 1e-7);
        // Leaning the other way, against the rails, it is refused, saying so
        var against = Refused([Circle(10, 0), Circle(8, 40)], new ModelLoftOptions { Rails = [.. rails], Start = new SectionCondition.Perpendicular(1, Degrees(-15)) });
        Assert.Equal(ModelingDiagnostics.LoftRailAgainstEnd, against.Code);
    }

    [Fact]
    public void A_taper_is_refused_where_it_has_no_face_to_lean_into()
    {
        var taper = new SectionCondition.Perpendicular(1, Degrees(10));
        // An open section bounds no face; a point has no edge
        var open = SurfaceLoft([Arc(20, 0), Arc(10, 20)], new ModelLoftOptions { Start = taper });
        Assert.False(open.IsSuccess, "an open section tapered");
        Assert.Equal(ModelingDiagnostics.LoftOptionsConflict, open.Error!.Code);
        Assert.True(SurfaceLoft([Arc(20, 0), Arc(10, 20)], new ModelLoftOptions { Start = new SectionCondition.Perpendicular() }).IsSuccess);
        Assert.Equal(ModelingDiagnostics.LoftOptionsConflict, Refused([Circle(10, 0), ShapeFactory.VertexAt(P(0, 0, 20))], new ModelLoftOptions { End = taper }).Code);
        Assert.True(Loft([Circle(10, 0), ShapeFactory.VertexAt(P(0, 0, 20))], new ModelLoftOptions { End = new SectionCondition.Perpendicular() }).IsSuccess);
        // A section that isn't planar has no normal to lean off
        var bent = ShapeFactory.FromEdgesInAnyOrder([new Spline([P(10, 0, 0), P(0, 10, 1), P(-10, 0, 0), P(0, -10, 1)], periodic: true).Edge]).Value;
        Assert.Equal(ModelingDiagnostics.NotPlanar, Refused([bent, Circle(8, 20)], new ModelLoftOptions { Start = taper }).Code);
        // Within 90° of square less 1e-3 rad
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => new SectionCondition.Perpendicular(1, Degrees(90)));
        KerfAssert.Throws<ArgumentOutOfRangeException>(() => new SectionCondition.Perpendicular(1, Degrees(-89.99)));
        Assert.Equal(-89.9, new SectionCondition.Perpendicular(1, Degrees(-89.9)).Taper.Degrees);
    }

    // Review 9 of L5: a narrow Bezier face B (degree 6 by 2) along a straight section from (0, 0, 0) to (10, 0, 0), tangent to
    // z = 0 along it and G2 to z = 0 across its own sides, bending across the section by rel of 1/5 at its middle (x0),
    // between two planes ("plane"), a plane and a flat Bezier patch ("mixed"), or filling a notch in one plane ("notch");
    // tilted by `tilt` rad about the section, it meets its neighbors at that angle. Scaled by s about the origin
    internal static (List<Face> Faces, Face B, List<Face> Flat, Wire Section, Wire Top) Sliver(string flat, double w, double s, double rel = 3e-6, double tilt = 0, double x0 = 5, double under = 5)
    {
        const double length = 10, h = 5;
        Point3D Q(double x, double y, double z) => P(x * s, y * s, z * s);
        var (xl, xr) = (x0 - w / 2, x0 + w / 2);
        var yb = flat == "notch" ? 1.0 : h;
        // B36's peak is 0.3125; the bending across, 2 A B36(u) / yb^2, is then rel / 5 there
        var a = rel * 0.2 * yb * yb / (2 * 0.3125);
        var poles = new Point3D[7 * 3];
        for (int i = 0; i <= 6; i++)
        {
            var x = xl + w * i / 6;
            (poles[i * 3], poles[i * 3 + 1], poles[i * 3 + 2]) = (Q(x, 0, 0), Q(x, yb / 2, tilt * yb / 2), Q(x, yb, tilt * yb + (i == 3 ? a : 0)));
        }
        var b = ShapeFactory.FromSurface(new BezierSurface(new Grid<Point3D>(poles, 7, 3)), null, null, null, true).Value;
        var plane = new Plane3D(Q(0, 0, 0), new Direction3D(0, 0, 1));
        Wire Outline(params (double X, double Y)[] corners) => ShapeFactory.Polygon([.. corners.Select(c => Q(c.X, c.Y, 0))], closed: true).Value;
        Face Flat(double l, double r) => ShapeFactory.FromPlane(plane, Outline((l, 0), (r, 0), (r, h), (l, h))).Value;
        Face Patch(double l, double r) =>
            ShapeFactory.FromSurface(new BezierSurface(new Grid<Point3D>(new[] { Q(l, 0, 0), Q(l, h, 0), Q(r, 0, 0), Q(r, h, 0) }, 2, 2)), null, null, null, true).Value;
        var flats = flat switch
        {
            // Under the loft, which runs from the section to y = -8: the face it would lie on, not one it carries on
            // (`under` wide)
            "under" => new List<Face> { ShapeFactory.FromPlane(plane, Outline((0, -under), (length, -under), (length, 0), (0, 0))).Value },
            "underbez" => [ShapeFactory.FromSurface(new BezierSurface(new Grid<Point3D>(new[] { Q(0, -under, 0), Q(0, 0, 0), Q(length, -under, 0), Q(length, 0, 0) }, 2, 2)), null, null, null, true).Value],
            "notch" => new List<Face> { ShapeFactory.FromPlane(plane, Outline((0, 0), (xl, 0), (xl, yb), (xr, yb), (xr, 0), (length, 0), (length, h), (0, h))).Value },
            "mixed" => [Flat(0, xl), Patch(xr, length)],
            _ => [Flat(0, xl), Flat(xr, length)],
        };
        var section = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(Q(0, 0, 0), Q(length, 0, 0)).Value]).Value;
        var top = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(Q(0, -8, 0), Q(length, -8, 0)).Value]).Value;
        return ([flats[0], b, .. flats.Skip(1)], b, flats, section, top);
    }

    [Theory]
    // Built on 0f61ca495 as a flat plate reading 0, 2.98e-6 off B measured independently: each plane held every point of
    // its plane, B's too, and was taken first. Each builds right now, B's corners on the section found however narrow it
    // is (6.4e-7 at 0.1 wide, 4.0e-7 at 1, 7.3e-7 at 3, the same at every scale); refused, it must say why
    [InlineData("plane", 0.1, 1.0, true)]
    [InlineData("plane", 1.0, 1e-3, true)]
    [InlineData("plane", 3.0, 1e4, true)]
    [InlineData("mixed", 0.1, 1e4, true)]
    [InlineData("mixed", 1.0, 1.0, true)]
    [InlineData("notch", 0.1, 1e-3, true)]
    [InlineData("notch", 1.0, 1.0, true)]
    [InlineData("notch", 3.0, 1e4, true)]
    public void Curvature_onto_a_narrow_face_between_planes_along_the_section_follows_it(string flat, double w, double s, bool builds)
    {
        var (faces, b, flats, section, top) = Sliver(flat, w, s);
        var made = SurfaceLoft([section, top], new ModelLoftOptions { Start = new SectionCondition.Curvature(faces) });
        if (!made.IsSuccess)
        {
            Assert.False(builds, made.Error!.Message);
            Assert.Equal(ModelingDiagnostics.LoftInexact, made.Error!.Code);
            Assert.True(Value(made.Error, "largest") > 1e-6, made.Error.Message);
            return;
        }
        Assert.True(builds, "built where B is too narrow to follow");
        Assert.True(made.Value.Surface.IsValid);
        // Independently: against B over its own width, against its neighbors elsewhere, each the only face measured
        var (xl, xr) = ((5 - w / 2) * s, (5 + w / 2) * s);
        var onB = Enumerable.Range(0, 401).Select(i => (P(xl + (xr - xl) * i / 400, 0, 0), new Vector3D(1, 0, 0)));
        var beside = Enumerable.Range(0, 2001).Select(i => 10 * s * i / 2000).Where(x => x < xl || x > xr).Select(x => (P(x, 0, 0), new Vector3D(1, 0, 0)));
        var independent = Math.Max(Across(made.Value.Surface, [b], section, new Vector3D(0, 1, 0), 5 * s, at: onB).Curvature,
            Across(made.Value.Surface, flats, section, new Vector3D(0, 1, 0), 5 * s, at: beside).Curvature);
        Assert.InRange(independent, 0, 1e-6);
        var own = made.Value.Report.Start!.CurvatureFromRequested!.Value.Value;
        Assert.True(own >= 0.98 * independent, $"own {own:G3} reads under the independent {independent:G3}");
        // B bends: the loft does too, its own reading near B's 3e-6 of 1/size, not the planes' nought
        Assert.True(Across(made.Value.Surface, [flats[0]], section, new Vector3D(0, 1, 0), 5 * s, at: onB).Curvature > 2e-6);
    }

    [Theory]
    // Built on 0f61ca495 reading an angle of nought, 1e-3 rad off B: a Tangent end onto B tilted 1e-3 rad about the
    // section, so creased against its neighbors. Refused, however narrow B is: its corners on the section are looked at
    [InlineData("plane", 0.1)]
    [InlineData("mixed", 0.1)]
    [InlineData("notch", 0.1)]
    [InlineData("plane", 3.0)]
    public void Tangent_onto_a_narrow_face_creased_against_planes_along_the_section_is_refused(string flat, double w)
    {
        var (faces, _, _, section, top) = Sliver(flat, w, 1, rel: 0, tilt: 1e-3);
        var made = SurfaceLoft([section, top], new ModelLoftOptions { Start = new SectionCondition.Tangent(faces) });
        Assert.False(made.IsSuccess, made.IsSuccess ? $"built, reading {made.Value.Report.Start?.AngleFromRequested?.Radians:G3} rad" : "");
        Assert.Equal(ModelingDiagnostics.LoftInexact, made.Error!.Code);
        Assert.True(Value(made.Error, "largest") > 1e-4, made.Error.Message);
    }

    [Theory]
    // Review 9's S2: a B-spline face only C1 across its knot line v = 0.3 (its bending past it 3.2e-6 of 1/size), the
    // section y = 0 on it reaching past the line by delta in v near x = 2.5 (pole 1) or 7.5 (pole 3), between the points
    // the span is searched at. Built on the merge of 0f61ca495 and integration, reading nought, 3.23e-6 off measured
    // independently, at delta 1e-8 and 1e-7; refused since. Short of the line (delta below nought) it builds, flat
    [InlineData(1, 1e-7, false)]
    [InlineData(3, 1e-8, false)]
    [InlineData(1, -1e-6, true)]
    public void Curvature_onto_a_face_whose_soft_knot_line_the_section_grazes_finds_the_graze(int pole, double delta, bool builds)
    {
        // x = 10u, y = v - c e(u), z = g(v): e a quartic Bernstein bump (pole `pole`), g nought up to the knot and bending
        // past it, C1 there
        const double knot = 0.3, bend = 5.3e-8;
        var e = new double[5];
        e[pole] = 1;
        double E(double u) => Enumerable.Range(0, 5).Sum(i => e[i] * new[] { 1, 4, 6, 4, 1 }[i] * Math.Pow(u, i) * Math.Pow(1 - u, 4 - i));
        var c = (knot + delta) / Enumerable.Range(0, 200001).Max(i => E(i / 200000.0));
        double[] vKnots = [-1, -1, -1, -1, knot, knot, 1, 1, 1, 1];
        var greville = Enumerable.Range(0, 6).Select(j => (vKnots[j + 1] + vKnots[j + 2] + vKnots[j + 3]) / 3).ToArray();
        var heights = new[] { 0, 0, 0, 0, bend, 3 * bend };
        var poles = new Point3D[5 * 6];
        for (int i = 0; i < 5; i++)
            for (int j = 0; j < 6; j++)
                poles[i * 6 + j] = P(10.0 * i / 4, greville[j] - c * e[i], heights[j]);
        var surface = new BSplineSurface(new Grid<Point3D>(poles, 5, 6), [0, 1], [-1, knot, 1], [5, 5], [4, 2, 4], 4, 3);
        var face = ShapeFactory.FromSurface(surface, null, null, null, true).Value;
        var section = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(0, 0, 0), P(10, 0, 0)).Value]).Value;
        var top = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(0, -8, 0), P(10, -8, 0)).Value]).Value;
        var made = SurfaceLoft([section, top], new ModelLoftOptions { Start = new SectionCondition.Curvature([face]) });
        if (!builds)
        {
            Assert.False(made.IsSuccess, "built across a graze it didn't find");
            Assert.Equal(ModelingDiagnostics.LoftInexact, made.Error!.Code);
            Assert.True(Value(made.Error, "largest") > 1e-6, made.Error.Message);
            return;
        }
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.InRange(Across(made.Value.Surface, [face], section, new Vector3D(0, 1, 0), 5, points: 2000).Curvature, 0, 1e-6);
    }

    [Theory]
    // Review 10's M1: one face list's first and last faces given at the other end too ([P, A, Z] at the start, [P, B, Z]
    // at the end, B filling a notch in P along the end's section and bending 3e-6 of 1/size across it). The end's B was
    // never registered as a face another could crowd, so P's plane took B's points: built flat, reading nought, 2.98e-6 off
    [InlineData(0.5, 1.0)]
    [InlineData(3.0, 1e-3)]
    [InlineData(0.5, 1e4)]
    public void Curvature_ends_whose_lists_share_their_first_and_last_faces_each_follow_their_own(double w, double s)
    {
        Point3D Q(double x, double y, double z) => P(x * s, y * s, z * s);
        const double length = 10, x0 = 5, yb = 1, rel = 3e-6;
        var (xl, xr) = (x0 - w / 2, x0 + w / 2);
        var a = rel * 0.2 * yb * yb / (2 * 0.3125);
        var poles = new Point3D[7 * 3];
        for (int i = 0; i <= 6; i++)
        {
            var x = xl + w * i / 6;
            (poles[i * 3], poles[i * 3 + 1], poles[i * 3 + 2]) = (Q(x, -8, 0), Q(x, -8 - yb / 2, 0), Q(x, -8 - yb, i == 3 ? a : 0));
        }
        var b = ShapeFactory.FromSurface(new BezierSurface(new Grid<Point3D>(poles, 7, 3)), null, null, null, true).Value;
        var plane = new Plane3D(Q(0, 0, 0), new Direction3D(0, 0, 1));
        Wire Outline(params (double X, double Y)[] corners) => ShapeFactory.Polygon([.. corners.Select(c => Q(c.X, c.Y, 0))], closed: true).Value;
        var notched = ShapeFactory.FromPlane(plane, Outline((0, -8), (xl, -8), (xl, -8 - yb), (xr, -8 - yb), (xr, -8), (length, -8), (length, -13), (0, -13))).Value;
        var start = ShapeFactory.FromSurface(new BezierSurface(new Grid<Point3D>(new[] { Q(0, 0, 0), Q(0, 5, 0), Q(length, 0, 0), Q(length, 5, 0) }, 2, 2)), null, null, null, true).Value;
        var far = ShapeFactory.FromPlane(plane, Outline((100, 0), (101, 0), (101, 1), (100, 1))).Value;
        var section = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(Q(0, 0, 0), Q(length, 0, 0)).Value]).Value;
        var end = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(Q(0, -8, 0), Q(length, -8, 0)).Value]).Value;
        var made = SurfaceLoft([section, end], new ModelLoftOptions
        {
            Start = new SectionCondition.Curvature([notched, start, far]),
            End = new SectionCondition.Curvature([notched, b, far]),
        });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Surface.IsValid);
        // Independently, against B over its own width: within the tolerance, and bending as B does, not as the plane
        var onB = Enumerable.Range(0, 401).Select(i => (Q(xl + (xr - xl) * i / 400, -8, 0), new Vector3D(1, 0, 0)));
        var independent = Across(made.Value.Surface, [b], end, new Vector3D(0, 1, 0), 5 * s, at: onB).Curvature;
        Assert.InRange(independent, 0, 1e-6);
        var own = made.Value.Report.End!.CurvatureFromRequested!.Value.Value;
        Assert.True(own >= 0.98 * independent, $"own {own:G3} reads under the independent {independent:G3}");
        Assert.True(Across(made.Value.Surface, [notched], end, new Vector3D(0, 1, 0), 5 * s, at: onB).Curvature > 2e-6, "built flat over B");
    }

    [Theory]
    // Review 10's M2: the section runs along the joint between B (beyond it, bending 3e-6 of 1/size across it) and a flat
    // face under the loft, tangent to it there. Ranked by how far each carries on along the loft's way, either way, the
    // flat face beneath took over: a Curvature end built flat reading nought, 2.98e-6 off B. The flat face is passed over
    // now (decision 3275), in either order, with a warning naming it where it would have been taken; the two faces, told
    // apart by the side test's steps, meet G1 and only their bending differs, which the loft takes from B (decision 3278)
    [InlineData("under", true, 1.0)]
    [InlineData("under", false, 1e-3)]
    [InlineData("underbez", true, 1e4)]
    [InlineData("under", false, 1e4)]
    [InlineData("underbez", true, 1e-3)]
    [InlineData("underbez", false, 1.0)]
    public void An_end_on_faces_either_side_of_its_section_follows_the_one_beyond_it(string flat, bool flatFirst, double s)
    {
        var (faces, b, flats, section, top) = Sliver(flat, 10, s, rel: 3e-6);
        if (!flatFirst)
            faces.Reverse();
        var made = SurfaceLoft([section, top], new ModelLoftOptions { Start = new SectionCondition.Curvature(faces) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Surface.IsValid);
        var at = Enumerable.Range(0, 2001).Select(i => (P(10 * s * i / 2000, 0, 0), new Vector3D(1, 0, 0))).ToList();
        var (curvature, _) = Across(made.Value.Surface, [b], section, new Vector3D(0, 1, 0), 5 * s, at: at);
        var report = made.Value.Report.Start!;
        Assert.InRange(curvature, 0, 1e-6);
        Assert.True(report.CurvatureFromRequested!.Value.Value >= 0.98 * curvature, $"own {report.CurvatureFromRequested?.Value:G3} reads under the independent {curvature:G3}");
        Assert.True(Across(made.Value.Surface, flats, section, new Vector3D(0, 1, 0), 5 * s, at: at).Curvature > 2e-6, "built flat");
        // The face under the loft, where it was passed over, is named
        foreach (var warning in made.Diagnostics.Where(d => d.Code == ModelingDiagnostics.LoftFaceUnderLoft))
            Assert.Equal(flatFirst ? 0 : 1, Value(warning, "face"));
        if (flatFirst)
            Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftFaceUnderLoft);
    }

    [Theory]
    // The same faces with B tilted 1e-3 rad against the flat face: built on B since review 10 (decision 3275), refused by
    // round 11's backstop (decision 3278) though right. Each face's side is read now off its own edge along the section,
    // the edge they share (decision 3279): B lies beyond, the flat under the loft, so the loft carries on B, and the flat
    // is passed over and named
    [InlineData("under", true, true, 1.0)]
    [InlineData("under", false, true, 1e-3)]
    [InlineData("underbez", true, true, 1e4)]
    [InlineData("under", false, false, 1e4)]
    [InlineData("underbez", true, false, 1e-3)]
    [InlineData("underbez", false, false, 1.0)]
    public void An_end_on_faces_creased_either_side_of_its_section_follows_the_one_beyond_it(string flat, bool flatFirst, bool tangent, double s)
    {
        var (faces, b, flats, section, top) = Sliver(flat, 10, s, rel: 0, tilt: 1e-3);
        if (!flatFirst)
            faces.Reverse();
        var made = SurfaceLoft([section, top], new ModelLoftOptions { Start = tangent ? new SectionCondition.Tangent(faces) : new SectionCondition.Curvature(faces) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var at = Enumerable.Range(0, 401).Select(i => (P(10 * s * i / 400, 0, 0), new Vector3D(1, 0, 0))).ToList();
        var onB = Across(made.Value.Surface, [b], section, new Vector3D(0, 1, 0), 5 * s, at: at);
        Assert.InRange(onB.Angle, 0, 1e-7);
        if (!tangent)
            Assert.InRange(onB.Curvature, 0, 1e-6);
        Assert.True(Across(made.Value.Surface, flats, section, new Vector3D(0, 1, 0), 5 * s, at: at).Angle > 0.9e-3, "built flat");
        Assert.Equal(flatFirst ? 0 : 1, Value(Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftFaceUnderLoft), "face"));
        var run = Assert.Single(made.Value.Report.Start!.Runs);
        Assert.Equal(flatFirst ? 1 : 0, run.Face);
        Assert.Equal(LoftRunFound.Edge, run.How);
        Assert.Equal(flatFirst ? 0 : 1, Assert.Single(run.Passed));
    }

    [Theory]
    // Review 11's S1: a strip under the loft narrower than the side test's smallest step (three hold distances, 1e-6 of the
    // section's size 5 s at least) beside B tilted 1e-3 rad built flat, reading nought. Review 12's S1: told by its nearest
    // edge, with the section inside the strip nearer its far edge (`holdsIn` hold distances in) the far edge said it lay
    // beyond, and it was taken: built flat again, 1e-3 rad off B, silently. Round 11 refused them all as disagreeing.
    // Matched now by their edges along the section (decision 3279): B beyond by its edge within the hold distance, the
    // strip under by its edge B meets, or, with both its edges within the hold distance, narrower than the tolerance and
    // part of the section: the loft carries on B, and the strip is passed over and named
    [InlineData("under", 1.0, 0.0, 1.0, true, true)]
    [InlineData("under", 2.9, 0.0, 1e-3, false, true)]
    [InlineData("underbez", 1.0, 0.6, 1e-3, true, false)]
    [InlineData("under", 0.5, 0.3, 1.0, false, true)]
    [InlineData("underbez", 1.0, 0.6, 1e4, false, true)]
    [InlineData("under", 1.0, -0.5, 1.0, true, false)]
    public void An_end_beside_a_strip_under_the_loft_creased_against_the_face_beyond_follows_the_face_beyond(string flat, double holdsWide, double holdsIn, double s, bool flatFirst, bool tangent)
    {
        var holds = 1e-6 * Math.Max(1, 5 * s);
        var (faces, b, flats, _, top) = Sliver(flat, 10, s, rel: 0, tilt: 1e-3, under: holdsWide * holds / s);
        if (!flatFirst)
            faces.Reverse();
        var y = -holdsIn * holds;
        var section = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(0, y, 0), P(10 * s, y, 0)).Value]).Value;
        var made = SurfaceLoft([section, top], new ModelLoftOptions { Start = tangent ? new SectionCondition.Tangent(faces) : new SectionCondition.Curvature(faces) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        // Angles only, so measured with B and the strip held within a millionth of 5 mm at least (B lies up to a hold
        // distance off the section)
        var at = Enumerable.Range(0, 401).Select(i => (P(10 * s * i / 400, y, 0), new Vector3D(1, 0, 0))).ToList();
        Assert.InRange(Across(made.Value.Surface, [b], section, new Vector3D(0, 1, 0), Math.Max(5 * s, 5), at: at).Angle, 0, 1e-7);
        Assert.True(Across(made.Value.Surface, flats, section, new Vector3D(0, 1, 0), Math.Max(5 * s, 5), at: at).Angle > 0.9e-3, "built flat");
        // The strip named, as under the loft or, with both its edges within the hold distance, a sliver (at exactly one hold
        // distance wide, either along the section, as rounding has it)
        var named = made.Diagnostics.Where(d => d.Code == ModelingDiagnostics.LoftFaceUnderLoft || d.Code == ModelingDiagnostics.LoftFaceSliver).ToList();
        Assert.NotEmpty(named);
        Assert.All(named, d => Assert.Equal(flatFirst ? 0 : 1, Value(d, "face")));
        Assert.All(made.Value.Report.Start!.Runs, run => Assert.Equal(flatFirst ? 1 : 0, run.Face));
    }

    [Theory]
    // The same strip with B bending 3e-6 of 1/size, tangent to it: built flat in review 11 and, with the section inside the
    // strip nearer its far edge, in review 12. The strip's side is told by its edge B meets (review 12's S1), so the two,
    // meeting G1, are told apart and the loft bends as B (decision 3278), with the strip passed over and named
    [InlineData("under", 1.0, 0.0, 1.0, true)]
    [InlineData("underbez", 0.5, 0.0, 1e4, false)]
    [InlineData("under", 2.9, 0.0, 1e-3, true)]
    [InlineData("underbez", 0.5, 0.3, 1.0, true)]
    [InlineData("under", 1.0, 0.6, 1e-3, false)]
    [InlineData("underbez", 1.0, 0.6, 1e4, true)]
    public void An_end_beside_a_strip_under_the_loft_bending_otherwise_follows_the_face_beyond(string flat, double holdsWide, double holdsIn, double s, bool flatFirst)
    {
        var holds = 1e-6 * Math.Max(1, 5 * s);
        var (faces, b, flats, _, top) = Sliver(flat, 10, s, rel: 3e-6, under: holdsWide * holds / s);
        if (!flatFirst)
            faces.Reverse();
        var y = -holdsIn * holds;
        var section = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(0, y, 0), P(10 * s, y, 0)).Value]).Value;
        var made = SurfaceLoft([section, top], new ModelLoftOptions { Start = new SectionCondition.Curvature(faces) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        // Measured on B's own edge, a hold distance at most from the section: B's bending, not the strip's
        var at = Enumerable.Range(0, 2001).Select(i => (P(10 * s * i / 2000, 0, 0), new Vector3D(1, 0, 0))).ToList();
        var onEdge = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(0, 0, 0), P(10 * s, 0, 0)).Value]).Value;
        var report = made.Value.Report.Start!.CurvatureFromRequested!.Value.Value;
        Assert.InRange(report, 0, 1e-6);
        if (holdsIn == 0)
        {
            var (curvature, _) = Across(made.Value.Surface, [b], onEdge, new Vector3D(0, 1, 0), 5 * s, at: at);
            Assert.InRange(curvature, 0, 1e-6);
            Assert.True(report >= 0.98 * curvature);
            Assert.True(Across(made.Value.Surface, flats, onEdge, new Vector3D(0, 1, 0), 5 * s, at: at).Curvature > 2e-6, "built flat");
        }
        // The strip passed over and named: under the loft, or, with both its edges within the hold distance of the section,
        // narrower than the tolerance (decision 3279)
        var named = made.Diagnostics.Where(d => d.Code == ModelingDiagnostics.LoftFaceUnderLoft || d.Code == ModelingDiagnostics.LoftFaceSliver).ToList();
        Assert.NotEmpty(named);
        Assert.All(named, d => Assert.Equal(flatFirst ? 0 : 1, Value(d, "face")));
    }

    [Theory]
    // Round 11: the section inside a strip under the loft exactly a hold distance from B, B bending otherwise. B held the
    // section at some of its points and not at others, so the loft followed B, then the strip, then B, and the G2 search
    // split its span at every change of face, down to a millionth of it: it ran for hours (on 17d4162b5 too); round 11
    // refused it after 16 + 4 changes per face. Each run is decided once now (decision 3279), so faces can't take turns,
    // but whether B's edge, exactly a hold distance off, is matched is decided by rounding: where it isn't, the strip (by
    // its far edge) lies beyond and B's edge between one and two hold distances away, and the two disagree, so the run is
    // refused (the band); where it is, the strip is a sliver and the loft carries on B
    // At 1e-3 the Bézier strip's run took B and a point of the section then lay just past B's tolerance, refused off the
    // section as if it weren't on the faces (review 13's N2): the message says it lies at the tolerance's own edge
    [InlineData("under", 1.0)]
    [InlineData("underbez", 1.0)]
    [InlineData("under", 1e-3)]
    [InlineData("underbez", 1e-3)]
    public void An_end_whose_section_lies_a_hold_distance_from_the_face_beyond_is_refused_or_follows_it(string flat, double s)
    {
        var holds = 1e-6 * Math.Max(1, 5 * s);
        var (faces, b, _, _, top) = Sliver(flat, 10, s, rel: 3e-6, under: 1.9 * holds / s);
        var section = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(0, -holds, 0), P(10 * s, -holds, 0)).Value]).Value;
        var made = SurfaceLoft([section, top], new ModelLoftOptions { Start = new SectionCondition.Curvature(faces) });
        if (!made.IsSuccess && made.Error!.Code == ModelingDiagnostics.LoftFaceOffSection)
        {
            Assert.Contains("the section lies at the tolerance's own edge from that face", made.Error.Message);
            return;
        }
        if (!made.IsSuccess)
        {
            // The band, or (at 1e-3, the strip read beyond the section by its far edge) the strip and B disagreeing
            Assert.Equal(ModelingDiagnostics.LoftFacesDisagree, made.Error!.Code);
            Assert.True(made.Error.Message.Contains("between one and two of its tolerance") || made.Error.Message.Contains("lie beyond the section disagree"), made.Error.Message);
            Assert.Contains("FacePick", made.Error.Message);
            return;
        }
        Assert.All(made.Value.Report.Start!.Runs, run => Assert.Equal(1, run.Face));
        var at = Enumerable.Range(0, 401).Select(i => (P(10 * s * i / 400, -holds, 0), new Vector3D(1, 0, 0))).ToList();
        Assert.InRange(Across(made.Value.Surface, [b], section, new Vector3D(0, 1, 0), 5 * s, at: at).Curvature, 0, 1e-6);
    }

    [Theory]
    // Review 12's S2: two walls under the loft holding the whole section, 0.583 rad apart (a groove the loft rises out of),
    // or two beyond it. The first given was followed (under) or taken (beyond), and the warning said the section lay only on
    // it. Refused now, naming both (decision 3278)
    [InlineData(true, false, 1.0)]
    [InlineData(false, true, 1e-3)]
    [InlineData(true, true, 1e4)]
    [InlineData(false, false, 1.0)]
    public void Two_faces_holding_the_section_that_disagree_are_refused(bool under, bool tangent, double s)
    {
        Point3D Q(double x, double y, double z) => P(x * s, y * s, z * s);
        var side = under ? -1.0 : 1.0;
        Face Wall(double rise) => ShapeFactory.FromSurface(new BezierSurface(new Grid<Point3D>(new[] { Q(0, 0, 0), Q(0, 5 * side, 5 * rise), Q(10, 0, 0), Q(10, 5 * side, 5 * rise) }, 2, 2)), null, null, null, true).Value;
        List<Face> faces = [Wall(0.3), Wall(-0.3)];
        var section = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(Q(0, 0, 0), Q(10, 0, 0)).Value]).Value;
        var top = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(Q(0, -8, 0), Q(10, -8, 0)).Value]).Value;
        var made = SurfaceLoft([section, top], new ModelLoftOptions { Start = tangent ? new SectionCondition.Tangent(faces) : new SectionCondition.Curvature(faces) });
        Assert.False(made.IsSuccess);
        Assert.Equal(ModelingDiagnostics.LoftFacesDisagree, made.Error!.Code);
        Assert.InRange(Value(made.Error, "angle"), 0.58, 0.59);
        Assert.Contains("face 1", made.Error.Message);
        Assert.Contains("face 2", made.Error.Message);
        // The section and both faces
        Assert.Equal(3, made.Error.Shapes.Length);
    }

    [Theory]
    // The groove above, each wall picked in turn for the section's run (decision 3279): built on the wall picked, with
    // or without a point naming the run, the run reported picked
    [InlineData(true, false, 1.0, true)]
    [InlineData(false, true, 1e-3, false)]
    [InlineData(true, true, 1e4, true)]
    [InlineData(false, false, 1.0, false)]
    public void A_pick_settles_two_faces_that_disagree(bool under, bool tangent, double s, bool at)
    {
        Point3D Q(double x, double y, double z) => P(x * s, y * s, z * s);
        var side = under ? -1.0 : 1.0;
        Face Wall(double rise) => ShapeFactory.FromSurface(new BezierSurface(new Grid<Point3D>(new[] { Q(0, 0, 0), Q(0, 5 * side, 5 * rise), Q(10, 0, 0), Q(10, 5 * side, 5 * rise) }, 2, 2)), null, null, null, true).Value;
        List<Face> faces = [Wall(0.3), Wall(-0.3)];
        var section = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(Q(0, 0, 0), Q(10, 0, 0)).Value]).Value;
        var top = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(Q(0, -8, 0), Q(10, -8, 0)).Value]).Value;
        var line = Enumerable.Range(0, 401).Select(i => (Q(10.0 * i / 400, 0, 0), new Vector3D(1, 0, 0))).ToList();
        for (var k = 0; k < 2; k++)
        {
            var pick = new FacePick(faces[k]) { At = at ? Q(4, 0, 0) : null };
            var made = SurfaceLoft([section, top], new ModelLoftOptions
            {
                Start = tangent ? new SectionCondition.Tangent(faces) { Picks = [pick] } : new SectionCondition.Curvature(faces) { Picks = [pick] },
            });
            Assert.True(made.IsSuccess, made.Error?.Message);
            var run = Assert.Single(made.Value.Report.Start!.Runs);
            Assert.Equal(k, run.Face);
            Assert.Equal(LoftRunFound.Picked, run.How);
            Assert.InRange(Across(made.Value.Surface, [faces[k]], section, new Vector3D(0, -1, 0), Math.Max(5 * s, 5), at: line).Angle, 0, 1e-7);
            Assert.True(Across(made.Value.Surface, [faces[1 - k]], section, new Vector3D(0, -1, 0), Math.Max(5 * s, 5), at: line).Angle > 0.5, "built on the other wall");
        }
    }

    [Fact]
    // A pick that can't be used is refused, never ignored (decision 3279): its face not among the end's faces, its face
    // not holding the section where it is picked, or its point off the section
    public void A_pick_that_cannot_be_used_is_refused()
    {
        Face Wall(double y, double rise) => ShapeFactory.FromSurface(new BezierSurface(new Grid<Point3D>(new[] { P(0, y, 0), P(0, y + 5, 5 * rise), P(10, y, 0), P(10, y + 5, 5 * rise) }, 2, 2)), null, null, null, true).Value;
        List<Face> faces = [Wall(0, 0.3), Wall(0, -0.3)];
        var away = Wall(3, 0);
        var section = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(0, 0, 0), P(10, 0, 0)).Value]).Value;
        var top = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(0, -8, 0), P(10, -8, 0)).Value]).Value;
        Result<LoftedSurface> Made(FacePick pick, List<Face> given) =>
            SurfaceLoft([section, top], new ModelLoftOptions { Start = new SectionCondition.Curvature(given) { Picks = [pick] } });
        Assert.Equal(ModelingDiagnostics.LoftOptionsConflict, Made(new FacePick(away), faces).Error!.Code);
        // The section on one wall, the face picked off it: the wall taken, the pick left unused
        Assert.Equal(ModelingDiagnostics.LoftFaceOffSection, Made(new FacePick(away), [faces[0], away]).Error!.Code);
        Assert.Equal(ModelingDiagnostics.LoftFaceOffSection, Made(new FacePick(faces[0]) { At = P(4, 1, 0) }, [faces[0]]).Error!.Code);
        Assert.Equal(ModelingDiagnostics.LoftFaceOffSection, Made(new FacePick(away) { At = P(4, 0, 0) }, [faces[0], away]).Error!.Code);
        // On both walls, which disagree, the pick settling neither: refused as disagreeing, saying the pick didn't settle it
        foreach (var pick in new[] { new FacePick(away), new FacePick(faces[0]) { At = P(4, 1, 0) } })
        {
            var refused = Made(pick, [.. faces, away]).Error!;
            Assert.Equal(ModelingDiagnostics.LoftFacesDisagree, refused.Code);
            Assert.Contains("none of the end's picks settles this run", refused.Message);
        }
        KerfAssert.Throws<ArgumentException>(() => new SectionCondition.Tangent(faces) { Picks = [null!] });
    }

    // Review 13's set-up: two straight sections, y = 0 and y = -8, x in [0, 10]; at the start walls beyond rising +-0.3 (or
    // one under the loft, `u`), at the end two walls beyond it rising +-0.3
    private static Face PickWall(double y0, double sy, double rise) =>
        ShapeFactory.FromSurface(new BezierSurface(new Grid<Point3D>(new[] { P(0, y0, 0), P(0, y0 + 5 * sy, 5 * rise), P(10, y0, 0), P(10, y0 + 5 * sy, 5 * rise) }, 2, 2)), null, null, null, true).Value;

    private static Wire PickLine(double y) => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(0, y, 0), P(10, y, 0)).Value]).Value;

    private static SectionCondition WithPicks(SectionCondition end, params FacePick[] picks) => end switch
    {
        SectionCondition.Tangent t => t with { Picks = [.. picks] },
        SectionCondition.Curvature c => c with { Picks = [.. picks] },
        _ => end,
    };

    [Theory]
    // Review 13's M1: an end's picks were kept by its faces' list, and `with` keeps the list, so where both ends were given
    // one (the natural way to write one condition for both), the end's picks overwrote the start's. Picking u (under the
    // loft) at the start and e1 at the end built 0.489 rad off u, on s1, saying only that u was passed over; picking s2 in
    // a groove was refused as if no pick settled it. Each end's picks are its own now
    [InlineData(true, false)]
    [InlineData(false, false)]
    [InlineData(true, true)]
    [InlineData(false, true)]
    public void Picks_at_both_ends_sharing_one_faces_array_are_each_used_at_their_own_end(bool tangent, bool groove)
    {
        var (s1, s2, u, e1, e2) = (PickWall(0, 1, 0.3), PickWall(0, 1, -0.3), PickWall(0, -1, 0.2), PickWall(-8, -1, 0.3), PickWall(-8, -1, -0.3));
        List<Face> faces = groove ? [s1, s2, e1, e2] : [s1, u, e1, e2];
        var started = groove ? s2 : u;
        SectionCondition both = tangent ? new SectionCondition.Tangent(faces) : new SectionCondition.Curvature(faces);
        foreach (var at in new[] { false, true })
        {
            var made = SurfaceLoft([PickLine(0), PickLine(-8)], new ModelLoftOptions
            {
                Start = WithPicks(both, new FacePick(started) { At = at ? P(5, 0, 0) : null }),
                End = WithPicks(both, new FacePick(e1) { At = at ? P(5, -8, 0) : null }),
            });
            Assert.True(made.IsSuccess, made.Error?.Message);
            var start = Assert.Single(made.Value.Report.Start!.Runs);
            Assert.Equal((1, LoftRunFound.Picked), (start.Face, start.How));
            var end = Assert.Single(made.Value.Report.End!.Runs);
            Assert.Equal((2, LoftRunFound.Picked), (end.Face, end.How));
            var line = Enumerable.Range(0, 101).Select(i => (P(i / 10.0, 0, 0), new Vector3D(1, 0, 0))).ToList();
            Assert.InRange(Across(made.Value.Surface, [started], PickLine(0), new Vector3D(0, -1, 0), 5, at: line).Angle, 0, 1e-7);
            var endLine = Enumerable.Range(0, 101).Select(i => (P(i / 10.0, -8, 0), new Vector3D(1, 0, 0))).ToList();
            Assert.InRange(Across(made.Value.Surface, [e1], PickLine(-8), new Vector3D(0, -1, 0), 5, at: endLine).Angle, 0, 1e-7);
        }
    }

    [Fact]
    // Review 13's M1, its twin: picks were counted used across both ends, so one pick given to both, used at one, was never
    // refused at the other, where its face holds none of the section; and an end without picks of its own was told of the
    // other's
    public void A_pick_given_at_one_end_is_not_applied_or_counted_at_the_other()
    {
        var (s1, s2, e1, e2) = (PickWall(0, 1, 0.3), PickWall(0, 1, -0.3), PickWall(-8, -1, 0.3), PickWall(-8, -1, -0.3));
        // One pick of e1, given to both ends: used at the end, unusable at the start, where e1 holds nothing
        List<Face> faces = [s1, e1, e2];
        var pick = new FacePick(e1);
        SectionCondition both = new SectionCondition.Tangent(faces) { Picks = [pick] };
        var refused = SurfaceLoft([PickLine(0), PickLine(-8)], new ModelLoftOptions { Start = both, End = both }).Error!;
        Assert.Equal(ModelingDiagnostics.LoftFaceOffSection, refused.Code);
        Assert.Equal(0, Value(refused, "section"));
        Assert.Equal(1, Value(refused, "face"));
        // Given to the end only, it builds
        var made = SurfaceLoft([PickLine(0), PickLine(-8)], new ModelLoftOptions { Start = new SectionCondition.Tangent(faces), End = both });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.Equal(LoftRunFound.Edge, Assert.Single(made.Value.Report.Start!.Runs).How);
        Assert.Equal(LoftRunFound.Picked, Assert.Single(made.Value.Report.End!.Runs).How);
        // Grooves at both ends, one list, a pick at the start only: the end, without picks, is refused as disagreeing,
        // and not told of picks it hasn't
        List<Face> grooves = [s1, s2, e1, e2];
        SectionCondition plain = new SectionCondition.Curvature(grooves);
        var end = SurfaceLoft([PickLine(0), PickLine(-8)], new ModelLoftOptions { Start = WithPicks(plain, new FacePick(s2)), End = plain }).Error!;
        Assert.Equal(ModelingDiagnostics.LoftFacesDisagree, end.Code);
        Assert.Equal(1, Value(end, "section"));
        Assert.DoesNotContain("picks", end.Message);
    }

    [Fact]
    // Review 13's M2: two picks with points on one run, naming different faces: the second was ignored, and the loft built
    // 0.583 rad off it at its point. A run carries one face on, so they are refused, naming both; two naming one face build
    public void Two_picks_on_one_run_naming_different_faces_are_refused()
    {
        var (w1, w2) = (PickWall(0, 1, 0.3), PickWall(0, 1, -0.3));
        List<Face> faces = [w1, w2];
        foreach (var tangent in new[] { true, false })
        {
            SectionCondition end = tangent ? new SectionCondition.Tangent(faces) : new SectionCondition.Curvature(faces);
            var refused = SurfaceLoft([PickLine(0), PickLine(-8)], new ModelLoftOptions
            {
                Start = WithPicks(end, new FacePick(w1) { At = P(2, 0, 0) }, new FacePick(w2) { At = P(8, 0, 0) }),
            }).Error!;
            Assert.Equal(ModelingDiagnostics.LoftOptionsConflict, refused.Code);
            Assert.Contains("pick 1, of face 1 at (2, 0, 0)", refused.Message);
            Assert.Contains("pick 2, of face 2 at (8, 0, 0)", refused.Message);
            Assert.Contains("from (0, 0, 0) to (10, 0, 0)", refused.Message);
            var made = SurfaceLoft([PickLine(0), PickLine(-8)], new ModelLoftOptions
            {
                Start = WithPicks(end, new FacePick(w2) { At = P(2, 0, 0) }, new FacePick(w2) { At = P(8, 0, 0) }),
            });
            Assert.True(made.IsSuccess, made.Error?.Message);
            var run = Assert.Single(made.Value.Report.Start!.Runs);
            Assert.Equal((1, LoftRunFound.Picked), (run.Face, run.How));
        }
    }

    [Fact]
    // Review 13's S2: picks with no point that conflict were refused as if a face held none of the section, though it held
    // all of it. Two with no point whose faces hold one run are refused as two picks on one run; one with no point
    // overruled on every run its face holds by a pick with a point, as overruled
    public void Picks_with_no_point_that_conflict_are_refused_saying_so()
    {
        var (w1, w2) = (PickWall(0, 1, 0.3), PickWall(0, 1, -0.3));
        List<Face> faces = [w1, w2];
        Diagnostic Refused(params FacePick[] picks) =>
            SurfaceLoft([PickLine(0), PickLine(-8)], new ModelLoftOptions { Start = new SectionCondition.Tangent(faces) { Picks = [.. picks] } }).Error!;
        var both = Refused(new FacePick(w1), new FacePick(w2));
        Assert.Equal(ModelingDiagnostics.LoftOptionsConflict, both.Code);
        Assert.Contains("two picks on one run", both.Message);
        Assert.Contains("Both faces hold the whole run", both.Message);
        Assert.DoesNotContain("holds none", both.Message);
        var overruled = Refused(new FacePick(w2) { At = P(5, 0, 0) }, new FacePick(w1));
        Assert.Equal(ModelingDiagnostics.LoftOptionsConflict, overruled.Code);
        Assert.Contains("settled by another pick (pick 1, of face 2 at (5, 0, 0))", overruled.Message);
        Assert.DoesNotContain("holds none", overruled.Message);
    }

    [Theory]
    // Review 13's N3: a pick at a joint of two runs (a face's corner on the section) lay on both, and was refused for the
    // one its face doesn't hold. It is placed on the run its face holds
    [InlineData(0)]
    [InlineData(1)]
    public void A_pick_at_a_joint_of_two_runs_is_placed_on_the_run_its_face_holds(int k)
    {
        // Two halves of one wall beyond the section, meeting at x = 5 across it
        Face Half(double x0, double x1) => ShapeFactory.FromSurface(new BezierSurface(new Grid<Point3D>(new[] { P(x0, 0, 0), P(x0, 5, 1.5), P(x1, 0, 0), P(x1, 5, 1.5) }, 2, 2)), null, null, null, true).Value;
        List<Face> faces = [Half(0, 5), Half(5, 10)];
        var made = SurfaceLoft([PickLine(0), PickLine(-8)], new ModelLoftOptions { Start = new SectionCondition.Tangent(faces) { Picks = [new FacePick(faces[k]) { At = P(5, 0, 0) }] } });
        Assert.True(made.IsSuccess, made.Error?.Message);
        var runs = made.Value.Report.Start!.Runs;
        Assert.Equal(2, runs.Length);
        Assert.Equal([0, 1], runs.Select(r => r.Face));
        Assert.Equal(LoftRunFound.Picked, runs[k].How);
        Assert.Equal(LoftRunFound.Edge, runs[1 - k].How);
    }

    [Fact]
    // Review 13's S3: a run's edge is counted round its own loop, so a run on a hole's first edge read as one on the
    // outer's: each says its loop
    public void EndReport_runs_say_which_loop_they_lie_on()
    {
        var tube = Extrude(Holed(Circle(10, 0), Circle(4, 0)), 40).Value;
        var made = Built([Holed(Circle(10, 40), Circle(4, 40)), Holed(Circle(8, 60), Circle(3, 60))], new ModelLoftOptions { Start = new SectionCondition.Tangent(tube.Faces()) });
        var runs = made.Report.Start!.Runs;
        var faces = tube.Faces().ToList();
        int Of(double r) => faces.FindIndex(f => f.ToSurface().Value.TryGetCylinder(out var c) && Math.Abs(c.Radius - r) < 1e-9);
        Assert.Equal([0, 1], runs.Select(r => r.Loop).Distinct().Order());
        Assert.All(runs.Where(r => r.Loop == 0), r => Assert.Equal(Of(10), r.Face));
        Assert.All(runs.Where(r => r.Loop == 1), r => Assert.Equal(Of(4), r.Face));
        Assert.Contains(runs, r => r.Loop == 1 && r.Edge == 0);
    }

    [Theory]
    // Review 13's S1: a face beyond (E, a plane tilted 0.2 rad about the section's line) whose edge, one B-spline with its
    // corners 2 off the section, touches the section smoothly over about 8 µm between two of the 64 middles where the
    // faces are read, with a face under the loft (or one beyond, tilted -0.1) along the whole section. E was never seen:
    // the loft built 0.2 (or 0.3) rad off E there, warning only of the other face (integration too, with no warning).
    // Each face edge's nearest approach to the section is read now: E's edge comes to the section through the band (one
    // to two tolerances off it), where it disagrees with the face taken, so the run is refused
    [InlineData(4.96, true, true)]
    [InlineData(4.96, false, false)]
    [InlineData(4.90, true, false)]
    [InlineData(4.90, false, true)]
    public void A_face_beyond_touching_the_section_between_two_sample_points_without_a_corner_on_it_is_found(double a0, bool under, bool tangent)
    {
        const double alpha = 0.2, len = 0.08;
        Point3D E(double x, double y) => P(x, y * Math.Cos(alpha), y * Math.Sin(alpha));
        var curve = new BSplineCurve3D([E(a0 - 1.5, 2), E(a0 - 0.6, 0.6), E(a0 - 0.05, 0), E(a0 + len / 2, 0), E(a0 + len + 0.05, 0), E(a0 + len + 0.6, 0.6), E(a0 + len + 1.5, 2)], [0, 1, 2, 3, 4], [4, 1, 1, 1, 4], 3);
        var top = ShapeFactory.Polygon([E(a0 + len + 1.5, 2), E(a0 + len + 1.5, 4), E(a0 - 1.5, 4), E(a0 - 1.5, 2)]).Value;
        var wire = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(curve).Value, .. top.Edges()]).Value;
        var e = ShapeFactory.FromPlane(new Plane3D(P(0, 0, 0), new Direction3D(0, -Math.Sin(alpha), Math.Cos(alpha))), wire).Value;
        var u = under
            ? ShapeFactory.FromPlane(new Plane3D(P(0, 0, 0), new Direction3D(0, 0, 1)), ShapeFactory.Polygon([P(0, -5, 0), P(10, -5, 0), P(10, 0, 0), P(0, 0, 0)], closed: true).Value).Value
            : ShapeFactory.FromPlane(new Plane3D(P(0, 0, 0), new Direction3D(0, Math.Sin(0.1), Math.Cos(0.1))), ShapeFactory.Polygon([P(0, 0, 0), P(10, 0, 0), P(10, 5 * Math.Cos(0.1), -5 * Math.Sin(0.1)), P(0, 5 * Math.Cos(0.1), -5 * Math.Sin(0.1))], closed: true).Value).Value;
        foreach (var faces in new List<Face>[] { [u, e], [e, u] })
        {
            SectionCondition start = tangent ? new SectionCondition.Tangent(faces) : new SectionCondition.Curvature(faces);
            var made = SurfaceLoft([PickLine(0), PickLine(-8)], new ModelLoftOptions { Start = start });
            Assert.False(made.IsSuccess, "built, E unseen");
            Assert.Equal(ModelingDiagnostics.LoftFacesDisagree, made.Error!.Code);
            Assert.Contains($"face {faces.IndexOf(e) + 1} of those given", made.Error.Message);
            Assert.InRange(Value(made.Error, "x"), a0 - 0.01, a0 + len + 0.01);
        }
    }

    [Fact]
    // Review 14's S1: a pick with no point naming the same face as the pick settling the run was neither used nor
    // overruled, so refused loft-face-off-section, "holds none of the section", though its face held all of it. Each is
    // used: the loft builds on the face, the run picked
    public void Picks_naming_the_same_face_twice_are_each_used()
    {
        var (w1, w2) = (PickWall(0, 1, 0.3), PickWall(0, 1, -0.3));
        List<Face> faces = [w1, w2];
        var once = new FacePick(w1);
        var line = Enumerable.Range(0, 101).Select(i => (P(i / 10.0, 0, 0), new Vector3D(1, 0, 0))).ToList();
        foreach (var picks in new FacePick[][]
        {
            [new FacePick(w1), new FacePick(w1)],
            [new FacePick(w1) { At = P(5, 0, 0) }, new FacePick(w1)],
            [new FacePick(w1), new FacePick(w1) { At = P(5, 0, 0) }],
            [once, once],
        })
            foreach (var tangent in new[] { true, false })
            {
                SectionCondition end = tangent ? new SectionCondition.Tangent(faces) : new SectionCondition.Curvature(faces);
                var made = SurfaceLoft([PickLine(0), PickLine(-8)], new ModelLoftOptions { Start = WithPicks(end, picks) });
                Assert.True(made.IsSuccess, made.Error?.Message);
                var run = Assert.Single(made.Value.Report.Start!.Runs);
                Assert.Equal((0, LoftRunFound.Picked), (run.Face, run.How));
                Assert.InRange(Across(made.Value.Surface, [w1], PickLine(0), new Vector3D(0, -1, 0), 5, at: line).Angle, 0, 1e-7);
            }
    }

    [Fact]
    // Review 14's N2: a pick at a corner of the section its face doesn't touch named the faces holding only the first run
    // meeting there; it names those of both
    public void A_pick_at_a_corner_its_face_does_not_touch_names_both_runs_holders()
    {
        // A square's walls, alternately tilted +-0.2 outward from upright, the section the square's top; wall 3 picked at
        // the corner of walls 1 and 2
        Wire Square(double h, double r) => ShapeFactory.Polygon([P(r, -r, h), P(r, r, h), P(-r, r, h), P(-r, -r, h)], closed: true).Value;
        Point3D[] corners = [P(5, -5, 0), P(5, 5, 0), P(-5, 5, 0), P(-5, -5, 0)];
        var walls = new List<Face>();
        for (int i = 0; i < 4; i++)
        {
            var (a, b) = (corners[i], corners[(i + 1) % 4]);
            var out1 = new Vector3D(a.X + b.X, a.Y + b.Y, 0).Normalized() * (5 * Math.Sin(i % 2 == 0 ? 0.2 : -0.2));
            var down = new Vector3D(0, 0, -5 * Math.Cos(0.2));
            walls.Add(ShapeFactory.FromSurface(new BezierSurface(new Grid<Point3D>(new[] { a, a + down - out1, b, b + down - out1 }, 2, 2)), null, null, null, true).Value);
        }
        var refused = Loft([Square(0, 5), Square(10, 4)], new ModelLoftOptions { Start = new SectionCondition.Tangent(walls) { Picks = [new FacePick(walls[2]) { At = P(5, 5, 0) }] } }).Error!;
        Assert.Equal(ModelingDiagnostics.LoftFaceOffSection, refused.Code);
        Assert.Contains("faces 1, 2 hold it there", refused.Message);
    }

    // Review 14's S2 (pre-existing; integration builds these too, with no warning): a face beyond, E (a plane tilted 0.2 rad
    // about the section's line), whose bottom edge, a degree-1 B-spline with its kinks as knots, touches the section over
    // [4.99, 5.01], with U under the loft or beyond (tilted -0.1) along the whole section. "longedge": the edge's points
    // nearest the section lie farther apart than the section is long, so none falls in the box the nearest-approach search
    // filters by (the section's point spacing, not the edge's chord); "onedip": the same, shorter; "twodip": a second,
    // shallower dip 0.05 off the section between the same two points draws the search, which assumes one dip there
    private static (Face E, Face U) Dipped(string kind, bool under)
    {
        const double alpha = 0.2;
        Point3D E(double x, double y) => P(x, y * Math.Cos(alpha), y * Math.Sin(alpha));
        (double X, double Y, double T)[] pts = kind switch
        {
            "longedge" => [(-500, 2, 0), (4.99, 0, 1.3), (5.01, 0, 1.3001), (510, 2, 2)],
            "onedip" => [(-300, 1, -30), (-1, 1, 0), (4.99, 0, 0.1), (5.01, 0, 0.1001), (12, 1, 1), (330, 1, 34)],
            _ => [(-300, 1, -30), (-1, 1, 0), (4.99, 0, 0.1), (5.01, 0, 0.1001), (7, 0.6, 0.3), (9, 0.05, 0.6), (9.5, 0.05, 0.7), (12, 1, 1), (330, 1, 34)],
        };
        var curve = new BSplineCurve3D([.. pts.Select(p => E(p.X, p.Y))], [.. pts.Select(p => p.T)], [.. Enumerable.Range(0, pts.Length).Select(i => i == 0 || i == pts.Length - 1 ? 2 : 1)], 1);
        var (x0, x1) = (pts[0].X, pts[^1].X);
        var top = ShapeFactory.Polygon([E(x1, pts[^1].Y), E(x1, 4), E(x0, 4), E(x0, pts[0].Y)]).Value;
        var wire = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(curve).Value, .. top.Edges()]).Value;
        var e = ShapeFactory.FromPlane(new Plane3D(P(0, 0, 0), new Direction3D(0, -Math.Sin(alpha), Math.Cos(alpha))), wire).Value;
        var u = under
            ? ShapeFactory.FromPlane(new Plane3D(P(0, 0, 0), new Direction3D(0, 0, 1)), ShapeFactory.Polygon([P(0, -5, 0), P(10, -5, 0), P(10, 0, 0), P(0, 0, 0)], closed: true).Value).Value
            : ShapeFactory.FromPlane(new Plane3D(P(0, 0, 0), new Direction3D(0, Math.Sin(0.1), Math.Cos(0.1))), ShapeFactory.Polygon([P(0, 0, 0), P(10, 0, 0), P(10, 5 * Math.Cos(0.1), -5 * Math.Sin(0.1)), P(0, 5 * Math.Cos(0.1), -5 * Math.Sin(0.1))], closed: true).Value).Value;
        return (e, u);
    }

    [Theory]
    // Known limit (decision 3279's clause 9): today E is missed and the loft carries U on, off E on its 20 µm. Pinned so a
    // change is seen; the strict test below is what a sound search must pass
    [InlineData("longedge")]
    [InlineData("onedip")]
    [InlineData("twodip")]
    public void Known_limit_a_face_beyond_touching_the_section_where_the_nearest_approach_search_misses_it_is_not_seen(string kind)
    {
        foreach (var under in new[] { true, false })
        {
            var (e, u) = Dipped(kind, under);
            foreach (var faces in new List<Face>[] { [u, e], [e, u] })
                foreach (var tangent in new[] { true, false })
                {
                    SectionCondition start = tangent ? new SectionCondition.Tangent(faces) : new SectionCondition.Curvature(faces);
                    var made = SurfaceLoft([PickLine(0), PickLine(-8)], new ModelLoftOptions { Start = start });
                    Assert.True(made.IsSuccess, made.Error?.Message);
                    var run = Assert.Single(made.Value.Report.Start!.Runs);
                    Assert.Equal((faces.IndexOf(u), under ? LoftRunFound.UnderLoft : LoftRunFound.Edge), (run.Face, run.How));
                }
        }
    }

    [Theory(Skip = "known limit, decision 3279's clause 9: the nearest-approach search filters by the section's point spacing and assumes one dip between two edge points (review 14's S2; for 0.13.0)")]
    [InlineData("longedge")]
    [InlineData("onedip")]
    [InlineData("twodip")]
    public void A_face_beyond_touching_the_section_where_its_edge_points_lie_far_off_it_or_beside_a_shallower_dip_is_found(string kind)
    {
        foreach (var under in new[] { true, false })
        {
            var (e, u) = Dipped(kind, under);
            foreach (var faces in new List<Face>[] { [u, e], [e, u] })
                foreach (var tangent in new[] { true, false })
                {
                    SectionCondition start = tangent ? new SectionCondition.Tangent(faces) : new SectionCondition.Curvature(faces);
                    var made = SurfaceLoft([PickLine(0), PickLine(-8)], new ModelLoftOptions { Start = start });
                    if (made.IsSuccess)
                        Assert.Contains(made.Value.Report.Start!.Runs, r => r.Face == faces.IndexOf(e));
                    else
                        Assert.Equal(ModelingDiagnostics.LoftFacesDisagree, made.Error!.Code);
                }
        }
    }

    [Theory]
    // A face under the loft alone, or with another face under it: refused after review 10 (decision 3275), though built
    // right before; since review 11's S2 the loft follows it, as before, with a warning naming it and the way the loft
    // leaves the section
    [InlineData(1.0)]
    [InlineData(1e-3)]
    [InlineData(1e4)]
    public void An_end_whose_only_faces_lie_under_the_loft_follows_them_with_a_warning(double s)
    {
        var (_, _, flats, section, top) = Sliver("under", 10, s);
        var at = Enumerable.Range(0, 401).Select(i => (P(10 * s * i / 400, 0, 0), new Vector3D(1, 0, 0))).ToList();
        foreach (var condition in new SectionCondition[] { new SectionCondition.Tangent(flats), new SectionCondition.Curvature(flats) })
        {
            var made = SurfaceLoft([section, top], new ModelLoftOptions { Start = condition });
            Assert.True(made.IsSuccess, made.Error?.Message);
            var (curvature, angle) = Across(made.Value.Surface, flats, section, new Vector3D(0, 1, 0), 5 * s, at: at);
            Assert.InRange(angle, 0, 1e-7);
            Assert.InRange(curvature, 0, 1e-6);
            var warning = Assert.Single(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftFaceUnderLoft);
            Assert.Equal(0, Value(warning, "face"));
            Assert.Contains("leaves section 1 toward section 2, along (0, -1, 0)", warning.Message);
        }
    }

    [Theory]
    // A cover over a dome: the cap above the rim given, the loft rising from the rim over it (the suite's dome before review
    // 10). Refused after review 10; followed again, with the warning, and right
    [InlineData(1.0)]
    [InlineData(1e-3)]
    [InlineData(1e4)]
    public void A_cover_rising_over_a_dome_s_cap_follows_the_cap(double s)
    {
        var (cap, rim) = Cut(new Sphere(10 * s), P(0, 0, 6 * s), Up);
        foreach (var curvature in new[] { false, true })
        {
            var faces = cap.Faces().ToList();
            var made = Loft([rim, Scaled(4, 20, s)], new ModelLoftOptions { Start = curvature ? new SectionCondition.Curvature(faces) : new SectionCondition.Tangent(faces) });
            Assert.True(made.IsSuccess, made.Error?.Message);
            var (bending, angle) = Across(made.Value.Part, faces, rim, Up, 8 * s);
            Assert.InRange(angle, 0, 1e-7);
            Assert.InRange(made.Value.Report.Start!.AngleFromRequested!.Value.Radians, 0, 1e-7);
            if (curvature)
                Assert.InRange(bending, 0, 1e-6);
            Assert.Contains(made.Diagnostics, d => d.Code == ModelingDiagnostics.LoftFaceUnderLoft);
        }
    }

    // Review 10's ring: round the equator of radius 10 s (z = 0), a face B of kind `b` ("cylinder", "cone" tilted
    // 1e-3 rad, "torus" of minor radius 0.4 R, the lower half) `width` degrees wide about `center` degrees, between
    // neighbors of kind `n`, cut off by planes through the axis tilted `slant` degrees from upright about their line on the
    // equator; the section the equator
    private static (List<Face> Faces, List<Face> B, Wire Section, Wire Top) Ring(string n, string b, double width, double center, double slant, double s)
    {
        var (r, h) = (10 * s, 3 * s);
        var (x, z) = (new Vector3D(1, 0, 0), new Vector3D(0, 0, 1));
        Shape Solid(string kind) => kind switch
        {
            "cylinder" => new Cylinder(r, h, placement: Placement.FromFrame(Frame3D.At(P(0, 0, -h / 2), x, z))).Shape,
            "cone" => new Cone(r + h * Math.Tan(1e-3), r, h, placement: Placement.FromFrame(Frame3D.At(P(0, 0, -h / 2), x, z))).Shape,
            "torus" => Split(new Torus(0.6 * r, 0.4 * r), Frame3D.At(P(0, 0, 0), x, z), Keep.Bottom).Value.Shape,
            _ => throw new ArgumentException(kind),
        };
        var beta = slant * Math.PI / 180;
        Frame3D Cut(double degrees)
        {
            var phi = degrees * Math.PI / 180;
            var t = new Vector3D(-Math.Sin(phi), Math.Cos(phi), 0);
            return Frame3D.At(P(r * Math.Cos(phi), r * Math.Sin(phi), 0), new Vector3D(Math.Cos(phi), Math.Sin(phi), 0), t * Math.Cos(beta) + z * Math.Sin(beta));
        }
        List<Face> Curved(Part part) => [.. part.Faces().Where(f => !f.ToSurface().Value.TryGetPlane(out _))];
        var (p1, p2) = (center - width / 2, center + width / 2);
        var bFaces = Curved(Split(Split(new Part(Solid(b)), Cut(p1), Keep.Top).Value, Cut(p2), Keep.Bottom).Value);
        var neighbor = new Part(Solid(n));
        var nFaces = Curved(Split(neighbor, Cut(p1), Keep.Bottom).Value).Concat(Curved(Split(neighbor, Cut(p2), Keep.Top).Value)).ToList();
        Wire Circle(double radius, double at) => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(P(0, 0, at), x, z), radius)).Value]).Value;
        return ([.. nFaces, .. bFaces], bFaces, Circle(r, 0), Circle(0.7 * r, 10 * s));
    }

    [Theory]
    // Review 10's S1: a face B at most two hold distances wide along the section was never looked at. The points either
    // side of its corners stepped four hold distances, past it, and its neighbors, holding its points within the hold
    // distance past their own boundaries, took them however creased against it: a cone tilted 1e-3 rad between cylinders,
    // 1e-5 mm wide, built reading 4.5e-15 rad, 1e-3 rad off it; at scale 1e-3 a torus 0.01° wide between cylinders built
    // 1 off its bending. Looked at in its middle now, and taken there, it is refused
    [InlineData("cone", 5.73e-5, 1.0, false)]
    [InlineData("cone", 5.73e-5, 1.0, true)]
    [InlineData("cone", 0.01, 1e-3, false)]
    [InlineData("cone", 0.01, 1e-3, true)]
    [InlineData("torus", 0.01, 1e-3, false)]
    public void An_end_onto_a_face_a_hold_distance_wide_creased_against_its_neighbors_is_refused(string b, double width, double s, bool tangent)
    {
        var (faces, _, section, top) = Ring("cylinder", b, width, 90, 0, s);
        var made = Loft([section, top], new ModelLoftOptions { Start = tangent ? new SectionCondition.Tangent(faces) : new SectionCondition.Curvature(faces) });
        Assert.False(made.IsSuccess, made.IsSuccess ? $"built over B, reading {made.Value.Report.Start?.AngleFromRequested?.Radians:G3} rad and {made.Value.Report.Start?.CurvatureFromRequested:G3}" : "");
        Assert.Equal(ModelingDiagnostics.LoftInexact, made.Error!.Code);
        Assert.True(Value(made.Error, "largest") > (b == "cone" ? 1e-4 : 0.1), made.Error.Message);
    }

    [Theory]
    // Review 10's S2: a half torus's outer equator, the section, is an ordinary boundary edge lying on the surface's seam
    // line (as a fillet's torus often is), which the boundary's classifier dropped as a seam; torus faces cut by planes
    // tilted 30° were refused, the section said to be 8 mm off them. A seam is an edge the face uses twice
    [InlineData(1.0)]
    [InlineData(1e-3)]
    [InlineData(1e4)]
    public void Curvature_onto_torus_faces_cut_by_tilted_planes_along_their_seam_line_builds(double s)
    {
        var (faces, _, section, top) = Ring("torus", "torus", 1, 90, 30, s);
        var made = Loft([section, top], new ModelLoftOptions { Start = new SectionCondition.Curvature(faces) });
        Assert.True(made.IsSuccess, made.Error?.Message);
        Assert.True(made.Value.Part.IsValid);
        Assert.InRange(Across(made.Value.Part, faces, section, new Vector3D(0, 0, 1), 10 * s, points: 400).Curvature, 0, 1e-6);
    }

    [Theory]
    // Review 10's S3: the graze face of review 9's S2 trimmed to v in [-1, 1] from a surface whose v knots run on to
    // `vmax`, bending 1e-2 of 1/size past its C1 line. A graze under 1e-9 of the surface's knot range was taken as on the
    // line: at a range of 1e4, grazes of 1e-8 and 1e-7 built flat, 0.00995 off. Now 1e-9 of the face's own range
    [InlineData(1e4, 1e-8)]
    [InlineData(1e6, 1e-7)]
    [InlineData(1.0, 1e-8)]
    public void Curvature_onto_a_face_trimmed_from_a_wider_surface_finds_a_graze_by_the_face_s_own_range(double vmax, double delta)
    {
        const double knot = 0.3;
        // x = 10u, y = v - c e(u), z = g(v), e a quartic Bernstein bump peaking off center
        double[] eu = [0, 0.55, 1, 0, 0];
        double E(double u) => Enumerable.Range(0, 5).Sum(i => eu[i] * new[] { 1, 4, 6, 4, 1 }[i] * Math.Pow(u, i) * Math.Pow(1 - u, 4 - i));
        var c = (knot + delta) / Enumerable.Range(0, 200001).Max(i => E(i / 200000.0));
        double[] vKnots = [-1, -1, -1, -1, knot, knot, vmax, vmax, vmax, vmax];
        var greville = Enumerable.Range(0, 6).Select(j => (vKnots[j + 1] + vKnots[j + 2] + vKnots[j + 3]) / 3).ToArray();
        BSplineSurface Make(double g4)
        {
            var poles = new Point3D[5 * 6];
            for (int i = 0; i < 5; i++)
                for (int j = 0; j < 6; j++)
                    poles[i * 6 + j] = P(10.0 * i / 4, greville[j] - c * eu[i], j == 4 ? g4 : j == 5 ? 3 * g4 : 0);
            return new BSplineSurface(new Grid<Point3D>(poles, 5, 6), [0, 1], [-1, knot, vmax], [5, 5], [4, 2, 4], 4, 3);
        }
        // Past the line it bends by 1e-2 of 1/size (size 5)
        var unit = Make(1);
        var dd = 1e-4 * Math.Min(1, vmax - knot);
        var zpp = (unit.Evaluate(0.5, knot + 2 * dd).Z - 2 * unit.Evaluate(0.5, knot + dd).Z) / (dd * dd);
        var face = ShapeFactory.FromSurface(Make(1e-2 / 5 / zpp), (new Interval(0, 1), new Interval(-1, 1)), null, null, true).Value;
        var section = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(0, 0, 0), P(10, 0, 0)).Value]).Value;
        var top = ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Line(P(0, -8, 0), P(10, -8, 0)).Value]).Value;
        var made = SurfaceLoft([section, top], new ModelLoftOptions { Start = new SectionCondition.Curvature([face]) });
        Assert.False(made.IsSuccess, "built across a graze it didn't find");
        Assert.Equal(ModelingDiagnostics.LoftInexact, made.Error!.Code);
        Assert.True(Value(made.Error, "largest") > 1e-3, made.Error.Message);
    }
}
