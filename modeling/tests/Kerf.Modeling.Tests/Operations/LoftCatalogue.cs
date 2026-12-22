// A catalogue of lofts without tags or rails (decisions 3280 to 3286: such lofts build the poles they built
// before L2, apart from those whose consecutive sections have different numbers of corners, which automatic corner
// matching changes). Shared, by file, with the probe that recorded the base build's hashes
// (kerf-tools/work/loftguides-proto/catalogue), so it uses the public API only.
using Kerf.Construction;

namespace Kerf.Modeling.Tests;

public static class LoftCatalogue
{
    private static Point3D P(double x, double y, double z) => new(x, y, z);

    private static Frame3D Level(double z, double x = 0, double turn = 0) =>
        Frame3D.At(P(x, 0, z), new Vector3D(Math.Cos(turn * Math.PI / 180), Math.Sin(turn * Math.PI / 180), 0), new Vector3D(0, 0, 1));

    private static Wire Circle(double r, double z, double x = 0) => ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Level(z, x), r)).Value]).Value;

    private static Wire Ellipse(double a, double b, double z, double turn = 0) =>
        ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.FromCurve(new EllipseCurve3D(new Ellipse3D(Level(z, 0, turn), a, b))).Value]).Value;

    private static Wire Polygon(double z, double turn, params (double X, double Y)[] corners) =>
        ShapeFactory.Polygon([.. corners.Select(c => Level(z, 0, turn).FromLocalCoordinates(new Point3D(c.X, c.Y, 0)))], closed: true).Value;

    private static Wire Regular(int sides, double r, double z, double phase = 0.3) =>
        Polygon(z, 0, [.. Enumerable.Range(0, sides).Select(i => (r * Math.Cos(2 * Math.PI * i / sides + phase), r * Math.Sin(2 * Math.PI * i / sides + phase)))]);

    private static Wire Rectangle(double w, double h, double z, double turn = 0) => Polygon(z, turn, (w / 2, h / 2), (-w / 2, h / 2), (-w / 2, -h / 2), (w / 2, -h / 2));

    private static Wire Blob(double z, double s = 1) =>
        ShapeFactory.FromEdgesInAnyOrder([new Spline([P(10 * s, 0, z), P(3 * s, 6 * s, z), P(-8 * s, 7 * s, z), P(-6 * s, -2 * s, z), P(2 * s, -9 * s, z)], periodic: true).Edge]).Value;

    private static Wire Arc(double r, double z) =>
        ShapeFactory.FromEdges([ShapeFactory.Arc(new Circle3D(Level(z), r), Kerf.Geometry.Angle.FromDegrees(0), Kerf.Geometry.Angle.FromDegrees(180)).Value]).Value;

    private static Face Holed(Wire outer, params Wire[] holes) => ShapeFactory.FromWires(outer, holes, fix: true).Value;

    private static Shape Tip(double z) => ShapeFactory.VertexAt(P(0, 0, z));

    private static ModelLoftOptions Rule(LoftInterpolation rule) => new() { Interpolation = rule };

    /// <summary>Whether a case's consecutive sections have different numbers of corners, so automatic corner matching may change it.</summary>
    public sealed record Case(string Name, Func<List<Shape>> Sections, ModelLoftOptions Options, bool Surface = false, bool CornersDiffer = false);

    public static IEnumerable<Case> All()
    {
        var rules = new[] { LoftInterpolation.Smooth, LoftInterpolation.Straight, LoftInterpolation.NoOvershoot };
        foreach (var rule in rules)
        {
            var o = Rule(rule);
            var r = rule.ToString();
            yield return new($"two circles {r}", () => [Circle(10, 0), Circle(6, 20)], o);
            yield return new($"vase {r}", () => [Circle(10, 0), Circle(20, 10), Circle(20, 20), Circle(10, 30)], o);
            yield return new($"circle square circle {r}", () => [Circle(10, 0), Rectangle(16, 16, 15), Circle(10, 30)], o);
            yield return new($"ellipses turned {r}", () => [Ellipse(12, 4, 0), Ellipse(12, 4, 15, 30), Ellipse(12, 4, 30, 60)], o);
            yield return new($"squares turned {r}", () => [Rectangle(10, 10, 0), Rectangle(10, 10, 10, 20), Rectangle(10, 10, 20, 40)], o);
            yield return new($"blob to circle {r}", () => [Blob(0), Circle(8, 20)], o);
            yield return new($"triangle to square {r}", () => [Regular(3, 10, 0), Regular(4, 10, 20)], o, CornersDiffer: true);
            yield return new($"square to pentagon {r}", () => [Regular(4, 10, 0), Regular(5, 10, 20)], o, CornersDiffer: true);
            yield return new($"hexagon to square {r}", () => [Regular(6, 10, 0), Regular(4, 8, 20)], o, CornersDiffer: true);
            yield return new($"triangle square pentagon {r}", () => [Regular(3, 10, 0), Regular(4, 10, 10), Regular(5, 10, 20)], o, CornersDiffer: true);
            yield return new($"square to circle {r}", () => [Rectangle(16, 16, 0), Circle(9, 20)], o);
            yield return new($"rectangle to rectangle {r}", () => [Rectangle(20, 10, 0), Rectangle(10, 20, 20)], o);
            yield return new($"holes {r}", () => [Holed(Circle(20, 0), Circle(5, 0)), Holed(Rectangle(30, 30, 20), Circle(4, 20))], o);
            yield return new($"tip {r}", () => [Circle(10, 0), Circle(8, 10), Tip(20)], o);
            yield return new($"open arcs {r}", () => [Arc(20, 0), Arc(10, 20)], o, Surface: true);
        }
        yield return new("vase square ends", () => [Circle(10, 0), Circle(20, 10), Circle(20, 20), Circle(10, 30)],
            new ModelLoftOptions { Start = new SectionCondition.Perpendicular(), End = new SectionCondition.Perpendicular(2) });
        yield return new("along start", () => [Circle(10, 0), Circle(12, 20)], new ModelLoftOptions { Start = new SectionCondition.Along(new Vector3D(0.3, 0, 1)) });
        yield return new("nose", () => [Circle(10, 0), Circle(8, 10), Tip(20)], new ModelLoftOptions { End = new SectionCondition.Perpendicular() });
        yield return new("ring of circles", () => [.. Enumerable.Range(0, 6).Select(i => (Shape)ShapeFactory.FromEdgesInAnyOrder([ShapeFactory.Circle(new Circle3D(Frame3D.At(P(40 * Math.Cos(i * Math.PI / 3), 40 * Math.Sin(i * Math.PI / 3), 0), new Vector3D(0, 0, 1), new Vector3D(-Math.Sin(i * Math.PI / 3), Math.Cos(i * Math.PI / 3), 0)), 5 + i % 2)).Value]).Value)],
            new ModelLoftOptions { Closed = true });
        yield return new("by parameter", () => [Ellipse(12, 4, 0), Circle(8, 20)], new ModelLoftOptions { Pairing = LoftPairing.Parameter });
        yield return new("arc length throughout", () => [Ellipse(12, 4, 0), Ellipse(12, 4, 20, 90)], new ModelLoftOptions { Pairing = LoftPairing.ArcLengthThroughout });
        yield return new("connector", () => [Rectangle(10, 10, 0), Rectangle(10, 10, 20)],
            new ModelLoftOptions { Connectors = [new LoftConnector(0, new SectionPoint.Vertex(1), new SectionPoint.Vertex(2))] });
        yield return new("seams", () => [Regular(3, 10, 0), Regular(4, 10, 20)],
            new ModelLoftOptions { Seams = [new SectionPoint.Vertex(0), new SectionPoint.Vertex(1)] });
        // The end conditions under each rule that takes them, recorded on the base of L5 (loft ends: decisions 3255 on),
        // which must leave every loft that asks for neither of its new conditions as it was
        foreach (var rule in new[] { LoftInterpolation.Smooth, LoftInterpolation.NoOvershoot })
        {
            var r = rule.ToString();
            yield return new($"tangent to a cylinder {r}", () => [Circle(10, 20), Circle(8, 30), Circle(6, 40)],
                new ModelLoftOptions { Interpolation = rule, Start = new SectionCondition.Tangent(CylinderSide()) });
            yield return new($"tangent to a box, square end {r}", () => [Rectangle(20, 20, 10), Rectangle(10, 10, 30)],
                new ModelLoftOptions { Interpolation = rule, Start = new SectionCondition.Tangent(BoxSides()), End = new SectionCondition.Perpendicular(0.7) });
            yield return new($"tangent to a loft's side {r}", () => [Circle(8, 20), Circle(6, 30), Circle(5, 40)],
                new ModelLoftOptions { Interpolation = rule, Start = new SectionCondition.Tangent(LoftSide()), End = new SectionCondition.Along(new Vector3D(0.2, 0, 1), 1.5) });
            yield return new($"square ends with holes {r}", () => [Holed(Circle(20, 0), Circle(5, 0)), Holed(Circle(15, 20), Circle(4, 20))],
                new ModelLoftOptions { Interpolation = rule, Start = new SectionCondition.Perpendicular(), End = new SectionCondition.Perpendicular(2) });
            yield return new($"tangent with holes {r}", () => [Holed(Circle(10, 20), Circle(4, 20)), Holed(Circle(8, 40), Circle(3, 40))],
                new ModelLoftOptions { Interpolation = rule, Start = new SectionCondition.Tangent(TubeFaces()) });
            yield return new($"square open arcs {r}", () => [Arc(20, 0), Arc(10, 20)],
                new ModelLoftOptions { Interpolation = rule, Start = new SectionCondition.Perpendicular() }, Surface: true);
        }
    }

    private static IEnumerable<Face> CylinderSide() =>
        global::Kerf.Modeling.Operations.Extrude(ShapeFactory.FromWires(Circle(10, 0), [], fix: true).Value, 20).Value.Faces().Where(f => f.ToSurface().Value.TryGetCylinder(out _)).ToList();

    private static IEnumerable<Face> BoxSides() =>
        global::Kerf.Modeling.Operations.Extrude(ShapeFactory.FromWires(Rectangle(20, 20, 0), [], fix: true).Value, 10).Value.Faces().ToList();

    // Made split (LoftSplit), as the pinned hashes were: joined (decision 94601) it is the same surface as one face, whose
    // own evaluation moves the poles the end takes from it by rounding (LoftOneFaceTests carries on from a joined one)
    private static IEnumerable<Face> LoftSide() =>
        LoftSplit.Made(() => global::Kerf.Modeling.Operations.Loft([Ellipse(12, 5, 0), Circle(8, 20)], new ModelLoftOptions()).Value.Part.Faces().ToList());

    private static IEnumerable<Face> TubeFaces() =>
        global::Kerf.Modeling.Operations.Extrude(Holed(Circle(10, 0), Circle(4, 0)), 20).Value.Faces().ToList();

    /// <summary>
    /// A hash of a shape's B-spline faces' poles, weights and knots, in face order; then, after a slash where it has any, a
    /// hash of its planes', cylinders' and cones' kind, frame (origin, axis, x direction, handedness), radius and semi-angle
    /// (review 1 of SW1, S2: a Straight loft's faces are plain since decision 3377, and the B-splines' hash alone passed
    /// any change to them). The part before the slash is the hash before 3377, unchanged.
    /// </summary>
    public static string PolesHash(IEnumerable<Face> faces)
    {
        using var sha = System.Security.Cryptography.IncrementalHash.CreateHash(System.Security.Cryptography.HashAlgorithmName.SHA256);
        using var plain = System.Security.Cryptography.IncrementalHash.CreateHash(System.Security.Cryptography.HashAlgorithmName.SHA256);
        var anyPlain = false;
        foreach (var (isPlain, _, value) in Values(faces))
        {
            anyPlain |= isPlain;
            (isPlain ? plain : sha).AppendData(BitConverter.GetBytes(value));
        }
        var hash = Convert.ToHexString(sha.GetHashAndReset())[..16];
        return anyPlain ? hash + "/" + Convert.ToHexString(plain.GetHashAndReset())[..16] : hash;
    }

    // Every number the hash takes, in its order: whether it is a plain face's, and whether it is a length (a pole's
    // coordinate, an origin, a radius)
    private static IEnumerable<(bool Plain, bool Length, double Value)> Values(IEnumerable<Face> faces)
    {
        foreach (var face in faces)
            if (face.TryGetSurface(out var surface) && surface is BSplineSurface b)
            {
                var (poles, weights) = (b.ControlPoints, b.Weights);
                for (int i = 0; i < poles.RowCount; i++)
                    for (int j = 0; j < poles.ColumnCount; j++)
                    {
                        var p = poles[i, j];
                        yield return (false, true, p.X);
                        yield return (false, true, p.Y);
                        yield return (false, true, p.Z);
                        yield return (false, false, weights[i, j]);
                    }
                foreach (var k in b.UKnotSequence)
                    yield return (false, false, k);
                foreach (var k in b.VKnotSequence)
                    yield return (false, false, k);
            }
            else if (surface is ElementarySurface e and (PlaneSurface or CylindricalSurface or ConicalSurface))
            {
                yield return (true, false, e switch { PlaneSurface => 1, CylindricalSurface => 2, _ => 3 });
                var frame = e.CoordinateSystem;
                foreach (var v in new[] { frame.Origin.X, frame.Origin.Y, frame.Origin.Z })
                    yield return (true, true, v);
                foreach (var v in new[] { frame.ZDirection.X, frame.ZDirection.Y, frame.ZDirection.Z,
                                          frame.XDirection.X, frame.XDirection.Y, frame.XDirection.Z, frame.IsRightHanded ? 1 : -1 })
                    yield return (true, false, v);
                yield return (true, true, e switch { CylindricalSurface c => c.Radius, ConicalSurface c => c.ReferenceRadius, _ => 0 });
                yield return (true, false, e is ConicalSurface cone ? cone.SemiAngle.Radians : 0);
            }
    }

    /// <summary>
    /// The numbers the hash takes, summed up by value so that they can be compared within a tolerance where their last bits
    /// aren't Windows' (kernel/docs/ci.md): how many there are, and two sums of them, each number times a fixed number
    /// between -1 and 1 of its own (weights, knots, directions and angles ten times over). A pole moved by d moves the sums
    /// by up to d; a face, a pole or a knot more or less shifts all that follow.
    /// </summary>
    public static (int Count, double First, double Second) Sums(IEnumerable<Face> faces)
    {
        var state = 0x9E3779B97F4A7C15UL;
        double Next()
        {
            state ^= state << 13;
            state ^= state >> 7;
            state ^= state << 17;
            return (state >> 11) * (1.0 / (1UL << 53)) * 2 - 1;
        }
        var (count, first, second) = (0, 0.0, 0.0);
        foreach (var (_, length, value) in Values(faces))
        {
            var v = length ? value : 10 * value;
            count++;
            first += Next() * v;
            second += Next() * v;
        }
        return (count, first, second);
    }

    /// <summary>The case built: its hash, or the failure's code.</summary>
    // Made split (LoftSplit): the hashes pin the columns' poles face by face, as before the joins of decision 94601
    public static string Outcome(Case c) => Outcome(c, out _);

    /// <summary>The case built: its hash, or the failure's code, and its faces.</summary>
    public static string Outcome(Case c, out IReadOnlyList<Face> faces)
    {
        (var outcome, faces) = LoftSplit.Made(() => (OutcomeOf(c, out var made), made));
        return outcome;
    }

    private static string OutcomeOf(Case c, out IReadOnlyList<Face> faces)
    {
        var sections = c.Sections();
        if (c.Surface)
        {
            var s = global::Kerf.Modeling.Operations.SurfaceLoft(sections, c.Options);
            faces = s.IsSuccess ? [.. s.Value.Surface.Faces()] : [];
            return s.IsSuccess ? PolesHash(faces) : "failed " + s.Error!.Code;
        }
        var made = global::Kerf.Modeling.Operations.Loft(sections, c.Options);
        faces = made.IsSuccess ? [.. made.Value.Part.Faces()] : [];
        return made.IsSuccess ? PolesHash(faces) : "failed " + made.Error!.Code;
    }
}
