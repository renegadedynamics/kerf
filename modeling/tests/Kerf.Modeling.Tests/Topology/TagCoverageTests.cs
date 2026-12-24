using System.Globalization;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;
using Outcome = WarningsReachObjectsTests.Outcome;

/// <summary>
/// What every public member that makes an object of objects does with their tags (decision 77005): it carries them, or says it
/// can't tell, and never drops one in silence. Each is called with stand-in arguments (<see cref="WarningsReachObjectsTests"/>'
/// sweep) on objects with a tag on each vertex, edge and face, and what it does is listed in
/// <c>Reference/Tags/tag-operations.tsv</c>. A new member not listed fails, as does one whose row no longer holds:
/// KERF_TAG_LEDGER gives a file to write the rows found to.
/// </summary>
public class TagCoverageTests(ITestOutputHelper output)
{
    // On the result, or gone with a word on which step left nothing of it
    private const string Carries = "carries";
    // Unknown, some or all of them
    private const string CantTell = "can't tell";
    // Given no object (a primitive, an importer), or kernel shapes, which have no tags
    private const string TakesNone = "takes no object";
    // One the stand-ins can't call: Own below must
    private const string NotJudged = "not judged";

    // Whether a parameter may be given an object
    private static bool Admits(Type type)
    {
        if (type.IsGenericType && type.GetGenericTypeDefinition() == typeof(IEnumerable<>))
            type = type.GetGenericArguments()[0];
        if (type.IsGenericParameter)
            return !type.GenericParameterAttributes.HasFlag(System.Reflection.GenericParameterAttributes.NotNullableValueTypeConstraint);
        return typeof(ModelShape).IsAssignableFrom(type) || type.IsInterface && type.IsAssignableFrom(typeof(Curve)) && typeof(IShape).IsAssignableFrom(type);
    }

    // What the stand-ins can't make: each called by hand, on objects tagged "own" and so on
    private static Dictionary<string, Func<ModelShape>> Own()
    {
        static Point3D P(double x, double y, double z = 0) => new(x, y, z);
        static T Tagged<T>(T shape) where T : ModelShape => TagCorpusTests.Tagged("own", shape);
        static Curve Segment(Point3D a, Point3D b, string prefix = "own") => TagCorpusTests.Tagged(prefix, (Curve)new Line(a, b));
        Part box = Tagged((Part)new Box(10, 10, 10));
        Sketch sheet = Tagged((Sketch)new Rectangle(4, 4));
        Curve bent = Tagged((Curve)new Polyline([P(0, 0), P(10, 0), P(10, 10)]));
        var corner = bent.Vertices().Where(v => v.Point.DistanceTo(P(10, 0)) < 1e-9).Take(1);
        Curve up = new Line(P(0, 0), P(0, 0, 10));
        var assembly = Tagged(new Assembly([new Box(10, 10, 10), Placement.Translation(20, 0, 0) * new Box(2, 2, 2)]));
        var stretch = new Vector3D(1, 1, 2);
        GeneralTransform3D matrix = new();
        IEnumerable<IShape> Lines(bool along) => new[] { 0.0, 5, 10 }.Select((s, i) => (IShape)(along ? Segment(P(0, s), P(10, s, s), $"a{i}") : Segment(P(s, 0), P(s, 10, s), $"b{i}")));
        return new(StringComparer.Ordinal)
        {
            ["Assembly.WithChildren(IEnumerable<ModelShape>)"] = () => new Assembly([new Box(1, 1, 1)]).WithChildren([box]),
            ["Curve.op_Addition(Curve, IEnumerable<Shape>)"] = () => bent + new List<Shape> { new Line(P(20, 0), P(30, 0)).Shape },
            ["Sketch.op_Addition(Sketch, IEnumerable<Shape>)"] = () => sheet + new List<Shape> { (Placement.Translation(20, 0, 0) * new Rectangle(4, 4)).Shape },
            ["FilletShorthands.Chamfer2D(Curve, IEnumerable<Vertex>, Double, Nullable<Double>, Nullable<Edge>)"] = () => bent.Chamfer2D(corner, 1),
            ["Operations.Chamfer(Curve, IEnumerable<Vertex>, Double)"] = () => Operations.Chamfer(bent, corner, 1).Value,
            ["Operations.Chamfer(Curve, IEnumerable<Vertex>, Double, Angle, Nullable<Edge>)"] = () => Operations.Chamfer(bent, corner, 1, Angle.FromDegrees(40)).Value,
            ["Operations.Chamfer(Curve, IEnumerable<Vertex>, Double, Double, Nullable<Edge>)"] = () => Operations.Chamfer(bent, corner, 1, 2.0).Value,
            ["ModelShapeOperations.Scaled(Assembly, Double, Nullable<Point3D>)"] = () => assembly.Scaled(2),
            ["ModelShapeOperations.Scaled(Assembly, Vector3D, Nullable<Point3D>)"] = () => assembly.Scaled(stretch),
            ["ModelShapeOperations.ToSplines(Assembly, Int32, Nullable<Double>, Boolean)"] = () => assembly.ToSplines(),
            ["ModelShapeOperations.TransformGeometry(Assembly, GeneralTransform3D)"] = () => assembly.TransformGeometry(matrix),
            ["ModelShapeOperations.TransformShape(Assembly, GeneralTransform3D)"] = () => assembly.TransformShape(matrix),
            ["ModelShapeOperations.WithTag(T, String, IEnumerable<IShape>)"] = () => box.WithTag("more", new List<IShape> { box.Faces()[0] }),
            ["ModelShapeOperations.WithTag(T, String, IEnumerable<TSub>)"] = () => box.WithTag("more", box.Faces()),
            ["ModelShapeOperations.WithTags(T, IEnumerable<ValueTuple<String, IShape>>)"] = () => box.WithTags([("more", box.Faces()[0])]),
            ["NetworkSurface.Make(IEnumerable<IShape>, IEnumerable<IShape>, NetworkSurfaceOptions)"] = () => NetworkSurface.Make(Lines(true), Lines(false)).Value,
            ["Patch.Make(IEnumerable<IShape>, PatchOptions)"] = () => Patch.Make([Tagged((Curve)new Polyline([P(0, 0), P(10, 0), P(10, 10, 2), P(0, 10)], close: true))]).Value,
            ["ProjectedCurve.Make(IShape, IEnumerable<Face>, ProjectionOptions)"] = () =>
                ProjectedCurve.Make(Segment(P(-1, 0, 9), P(1, 1, 9)), sheet.Faces(), new ProjectionOptions { Direction = new Vector3D(0, 0, -1) }).Value,
            ["SectionCurve.FromViews(IShape, Vector3D, IShape, Vector3D, SectionCurveOptions)"] = () =>
                SectionCurve.FromViews(Segment(P(0, 0), P(10, 5)), new Vector3D(0, 0, 1), Segment(P(0, 0), P(10, 0, 5), "other"), new Vector3D(0, 1, 0)).Value,
            ["Operations.SurfaceLoft(IEnumerable<T>, ModelLoftOptions)"] = () => Operations.SurfaceLoft<IShape>([bent, Placement.Translation(0, 0, 5) * new Polyline([P(0, 0), P(10, 0), P(10, 10)])]).Value.Surface,
            ["Operations.Sweep(IEnumerable<IShape>, IShape1D, ModelSweepOptions)"] = () => Operations.Sweep(new List<IShape> { sheet }, up).Value.Shape,
            // Kernel shapes alone, which have no tags: the path's are what it might drop
            ["Operations.Sweep(IEnumerable<T>, IShape1D, ModelSweepOptions)"] = () => Operations.Sweep(sheet.Faces().ToList(), Tagged(up)).Value.Shape,
            ["Operations.Sweep(IShape, IShape1D, ModelSweepOptions)"] = () => Operations.Sweep((IShape)sheet, up).Value.Shape,
            ["Operations.Sweep(Sketch, IShape1D, ModelSweepOptions)"] = () => Operations.Sweep(sheet, up).Value.Shape,
        };
    }

    private static List<(string Member, string Does)> Listed() =>
    [
        .. File.ReadAllLines(Path.Combine(AppContext.BaseDirectory, "Reference", "Tags", "tag-operations.tsv")).Where(l => l.Length > 0 && !l.StartsWith('#')).Skip(1)
            .Select(l => l.Split('\t')).Select(f => (f[0], f[1])),
    ];

    // A type as C# writes it: two overloads that differ in a list's elements are two rows
    private static string Written(Type type) => type.IsGenericType
        ? $"{type.Name.Split('`')[0]}<{string.Join(", ", type.GetGenericArguments().Select(Written))}>" : type.Name;

    // How each tag given by hand is answered: every one is on the result, lost with a word, or unknown
    private static IEnumerable<(string Tag, DiagnosticCode? Code)> OwnTags(ModelShape made)
    {
        foreach (var tag in made.Tags.Concat(made.WarningHistory.All().SelectMany(w => w.Ids)).Distinct())
            yield return (tag, made.Tagged(tag).Error?.Code is { } code && code == ModelingDiagnostics.TagUnknown ? code : null);
        // One face or edge, asked for by its tag, whatever the object says it has
        foreach (var tag in (string[])["own-F0", "own-E0", "a0-E0"])
            if (made.Tagged(tag).Error is { } error && error.Code == ModelingDiagnostics.TagUnknown)
                yield return (tag, error.Code);
    }

    private static ModelShape[] Inputs() =>
    [
        TagCorpusTests.Tagged("part", (Part)new Box(10, 10, 10)),
        TagCorpusTests.Tagged("sketch", (Sketch)new Rectangle(10, 6)),
        TagCorpusTests.Tagged("curve", (Curve)new Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0))),
    ];

    [Fact]
    public void Every_operation_carries_tags_or_says_it_cannot_tell_and_is_listed()
    {
        var found = new SortedDictionary<string, SortedSet<string>>(StringComparer.Ordinal);
        var silent = new List<string>();
        var inputs = Inputs();
        var byHand = Own();
        foreach (var member in WarningsReachObjectsTests.Members().Where(m => WarningsReachObjectsTests.MakesObject(m.ReturnType)))
        {
            string name = $"{member.DeclaringType!.Name}.{member.Name}({string.Join(", ", member.GetParameters().Select(p => Written(p.ParameterType)))})";
            var does = found[name] = found.TryGetValue(name, out var had) ? had : new(StringComparer.Ordinal);
            foreach (var given in inputs)
                for (int place = member.IsStatic ? 0 : -1; place < member.GetParameters().Length; place++)
                {
                    var (made, outcome, _) = WarningsReachObjectsTests.Make(member, given, place);
                    if (made is null || outcome == Outcome.NotCalled)
                        continue;
                    foreach (var tag in WarningsReachObjectsTests.For(member, given).Tags)
                    {
                        var error = made.Tagged(tag).Error;
                        if (error is null || error.Message.Contains(" is on nothing of this ", StringComparison.Ordinal))
                            does.Add(Carries);
                        else if (error.Code == ModelingDiagnostics.TagUnknown)
                        {
                            if (does.Add(CantTell))
                                output.WriteLine($"{name}, given {given.GetType().Name} at {place}: {error.Message}");
                        }
                        else
                            silent.Add($"{name}, given {given.GetType().Name} at {place}: {error.Message}");
                    }
                }
            if (does.Count == 0 && byHand.TryGetValue(name, out var own))
                foreach (var tag in OwnTags(own()))
                    does.Add(tag.Code is null ? Carries : CantTell);
            if (does.Count == 0)
                does.Add((member.IsStatic || member.DeclaringType!.IsValueType) && !member.GetParameters().Any(p => Admits(p.ParameterType)) ? TakesNone : NotJudged);
        }
        var rows = found.Select(f => (Member: f.Key, Does: string.Join("; ", f.Value))).ToList();
        output.WriteLine(string.Create(CultureInfo.InvariantCulture, $"{rows.Count} members: {string.Join(", ", rows.GroupBy(r => r.Does).Select(g => $"{g.Count()} {g.Key}"))}"));
        if (Environment.GetEnvironmentVariable("KERF_TAG_LEDGER") is { Length: > 0 } write)
            File.WriteAllLines(write, ["member\tdoes", .. rows.Select(r => $"{r.Member}\t{r.Does}")]);
        Assert.True(silent.Count == 0, $"{silent.Count} tags dropped in silence:\n" + string.Join("\n", silent.DistinctBy(s => s.Split(':')[0]).Take(40)));
        var listed = Listed();
        var missing = rows.Except(listed).ToList();
        Assert.True(missing.Count == 0, "Not in tag-operations.tsv so: does each carry tags, or say it can't tell?\n" + string.Join("\n", missing.Select(m => $"{m.Member}\t{m.Does}")));
        var gone = listed.Except(rows).ToList();
        Assert.True(gone.Count == 0, "Rows of tag-operations.tsv that no longer hold:\n" + string.Join("\n", gone.Select(m => $"{m.Member}\t{m.Does}")));
    }
}
