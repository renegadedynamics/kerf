using System.Collections;
using System.Collections.Immutable;
using System.Reflection;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>
/// Unit ERR's guard that an object carries its inputs' earlier warnings (decision 3032, the owner's Q1): every public
/// member of the layer that takes an object (a part, sketch or curve, or any shape it can be given as) and makes one, given
/// an object that carries a warning, makes an object that carries it too. Found by reflection, so a member added later is
/// held to it; a member the sweep can't call, or whose call fails with its stand-in arguments, is counted, not judged.
/// </summary>
public class WarningsReachObjectsTests(ITestOutputHelper output)
{
    private static readonly DiagnosticCode Earlier = new("test.earlier");

    // The object given, carrying a warning of an earlier step
    private static T Warned<T>(T input) where T : ModelShape =>
        (T)Failures.Try<ModelShape>(() =>
        {
            WarningLog.Raise(Diagnostic.Warning(Earlier, "an earlier step's warning"));
            return input;
        }).Value;

    private static ModelShape[] Inputs() =>
    [
        Warned<Part>(new Box(10, 10, 10)),
        Warned<Sketch>(new Rectangle(10, 6)),
        Warned<Curve>(new Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0))),
    ];

    // A box's triangles, as an STL gives them: what MeshToSolid takes
    private static ModelShape MeshPart() =>
        Importers.ImportStl(WarningsCarriedTests.Stl([0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7])).Value;

    // The object given to a member that can't take the plain one, warned alike: what the member needs to make anything (a
    // profile off the workplane to project, closed curves to find regions in, a mesh to make a solid of)
    internal static ModelShape For(MethodInfo member, ModelShape given)
    {
        var own = OwnOf(member, given);
        // Tagged as the one given is (TagCoverageTests)
        return given.Tags.IsEmpty || !own.Tags.IsEmpty ? own : TagCorpusTests.Tagged("own", own);
    }

    private static ModelShape OwnOf(MethodInfo member, ModelShape given) => (member.Name, given) switch
    {
        ("Project", Sketch or Curve) => Warned(Placement.Translation(0, 0, 5) * given),
        ("FindRegions", Curve) => Warned<Curve>(new Polyline([new Point3D(0, 0, 0), new Point3D(10, 0, 0), new Point3D(10, 6, 0), new Point3D(0, 6, 0)], close: true)),
        ("MeshToSolid", Part) => Warned(MeshPart()),
        _ => given,
    };

    // The members whose stand-ins below are their own (review 2's N1): each must be judged, carried or lost, by some object
    // given in some place; the rest of the layer is judged where its plain stand-ins make something
    private static readonly string[] MustJudge =
        ["Revolve", "Loft", "Sweep", "Extrude", "CutHole", "CutCounterBoreHole", "CutCounterSinkHole", "Draft", "MeshToSolid", "Project",
         "FindRegions", "op_Addition", "op_Subtraction", "op_BitwiseAnd", "op_Multiply", "Add", "Subtract", "Intersect", "Split",
         "BoundingBox", "Offset", "Mirror", "Scale", "Fillet", "Chamfer", "Rib", "Web", "Pipe"];

    // A stand-in a member needs to make anything, where the plain one would fail: by the member's name and the parameter's
    private static bool TryOwn(MethodBase member, ParameterInfo parameter, ModelShape given, out object? value)
    {
        var type = parameter.ParameterType;
        Shape shape = given.Shape;
        value = (member.Name, parameter.Name) switch
        {
            // About an axis in the profile's plane, clear of it
            ("Revolve", "axis") => new Axis3D(new Point3D(30, 0, 0), Direction3D.UnitY),
            // Up to a slab the profile meets half a turn round
            ("Revolve", "target") => (Shape)(Placement.Translation(60, 0, 0) * new Box(40, 60, 2)).Shape,
            // A line over the box given, or over a slab under the line given, filled down to it
            ("Rib" or "Web", "part") => (Part)(Placement.Translation(0, 0, -10) * new Box(40, 40, 4)),
            ("Rib" or "Web", "direction") => new Vector3D(0, 0, -1),
            ("Rib", "line") => new Line(new Point3D(-3, 0, 8), new Point3D(3, 0, 8)),
            ("Web", "lines") => new List<IShape> { new Line(new Point3D(-3, 0, 8), new Point3D(3, 0, 8)) },
            // Along a line up from the profile's plane
            ("Sweep", "path") when type == typeof(Shape) => (Shape)new Line(new Point3D(0, 0, 0), new Point3D(0, 0, 20)).Edges()[0],
            ("Sweep", "path") => new List<Edge> { new Line(new Point3D(0, 0, 0), new Point3D(0, 0, 20)).Edges()[0] },
            // Up to a slab above the profile
            ("Extrude", "target") => (Shape)(Placement.Translation(0, 0, 20) * new Box(60, 60, 4)).Shape,
            // On the box's top face, down into it
            ("CutHole" or "CutCounterBoreHole" or "CutCounterSinkHole", "at") => new List<Placement> { Placement.Translation(0, 0, 5) },
            ("CutHole" or "CutCounterBoreHole" or "CutCounterSinkHole", "radius") => 1.0,
            ("CutCounterBoreHole", "counterBoreRadius") => 2.0,
            ("CutCounterBoreHole", "counterBoreDepth") => 1.0,
            ("CutCounterSinkHole", "counterSinkRadius") => 2.0,
            ("CutCounterSinkHole", "counterSinkAngle") => Angle.FromDegrees(82),
            // The hole objects by the same sizes: a head wider than its hole, which is deeper than it
            (_, "counterBoreRadius" or "counterSinkRadius" or "depth") when member.DeclaringType == typeof(CounterBoreHole) || member.DeclaringType == typeof(CounterSinkHole) => 2.0,
            // An arc from a point clear of the curve, tangent along it
            ("Make", "point") when member.DeclaringType == typeof(DoubleTangentArc) => new Point3D(0, 10, 0),
            ("Make", "tangent") when member.DeclaringType == typeof(DoubleTangentArc) => new Vector3D(1, 0, 0),
            // A shape of the object's own dimension to add, take away or meet
            ("op_Addition" or "op_Subtraction" or "op_BitwiseAnd", _) when type == typeof(Shape) => given switch
            {
                Sketch => new Rectangle(4, 40).Shape,
                Curve => new Line(new Point3D(0, 0, 0), new Point3D(0, 5, 0)).Shape,
                _ => new Box(4, 4, 4).Shape,
            },
            // The box's sides, drafted about its middle
            ("Draft", "faces") => shape.Faces().Where(f => Math.Abs(f.NormalAt().Z) < 0.5).ToList(),
            ("Draft", "face") => shape.Faces().FirstOrDefault(f => Math.Abs(f.NormalAt().Z) < 0.5) is { } side ? side : typeof(StandInMissing),
            _ => typeof(StandInMissing),
        };
        return !Equals(value, typeof(StandInMissing));
    }
    private static bool IsObject(Type type) => typeof(ModelShape).IsAssignableFrom(type);

    // Whether the member makes an object: one, or a result of one, or a result of a sweep of one (Swept<T>)
    internal static bool MakesObject(Type returned) =>
        IsObject(returned) || returned.IsGenericType && returned.GetGenericTypeDefinition() == typeof(Result<>) && returned.GetGenericArguments()[0] is var made
        && (IsObject(made) || made.IsGenericType && made.GetGenericTypeDefinition() == typeof(Swept<>) && IsObject(made.GetGenericArguments()[0])
            || made == typeof(LoftedPart) || made == typeof(LoftedSurface));

    // Whether a warned object (or a list of one) can be given for the parameter
    private static bool TakesObject(Type parameter, ModelShape given) =>
        parameter != typeof(object) && parameter.IsInstanceOfType(given)
        || parameter.IsGenericType && parameter.GetGenericTypeDefinition() == typeof(IEnumerable<>)
           && parameter.GetGenericArguments()[0] != typeof(object) && parameter.GetGenericArguments()[0].IsInstanceOfType(given);

    // The members: public static methods of the layer's public static classes (operations, extensions), public instance
    // methods and operators of the objects' classes, each making an object
    internal static IEnumerable<MethodInfo> Members()
    {
        foreach (var type in typeof(ModelShape).Assembly.GetExportedTypes())
        {
            var flags = BindingFlags.Public | BindingFlags.Static | BindingFlags.DeclaredOnly;
            if (IsObject(type))
                flags |= BindingFlags.Instance;
            else if (!(type.IsAbstract && type.IsSealed))
                continue;
            foreach (var method in type.GetMethods(flags))
                if (!method.IsSpecialName || method.Name.StartsWith("op_", StringComparison.Ordinal))
                    yield return method;
        }
    }

    // The method made concrete for the object given: its type arguments the object's class where it can be
    private static MethodInfo? Concrete(MethodInfo method, ModelShape given)
    {
        if (!method.IsGenericMethodDefinition)
            return method;
        try
        {
            Type kind = given switch { Part => typeof(Part), Sketch => typeof(Sketch), _ => typeof(Curve) };
            return method.MakeGenericMethod([.. method.GetGenericArguments().Select(_ => kind)]);
        }
        catch (ArgumentException)
        {
            return null;
        }
    }

    // A stand-in for a parameter: the object given, where it is the parameter it goes to; a member's own; its default; or a
    // plain value of its type. False where there is none
    internal static bool TryStandIn(MethodBase member, ParameterInfo parameter, ModelShape given, bool here, out object? value)
    {
        var type = parameter.ParameterType;
        if (here)
        {
            value = type.IsGenericType && type.GetGenericTypeDefinition() == typeof(IEnumerable<>) ? Sections(member, type.GetGenericArguments()[0], given) : given;
            return true;
        }
        if (TryOwn(member, parameter, given, out value))
            return true;
        if (parameter.HasDefaultValue)
        {
            value = parameter.DefaultValue is DBNull ? null : parameter.DefaultValue;
            if (value is null && type.IsValueType && Nullable.GetUnderlyingType(type) is null)
                value = Activator.CreateInstance(type);
            return true;
        }
        Shape shape = given.Shape;
        value = type switch
        {
            _ when type == typeof(double) => 1.0,
            _ when type == typeof(int) => 1,
            _ when type == typeof(bool) => false,
            _ when type == typeof(string) => "x",
            _ when type == typeof(Frame3D) => Frame3D.XY,
            _ when type == typeof(Vector3D) => new Vector3D(0.5, 0.5, 1),
            _ when type == typeof(Point3D) => new Point3D(0, 0, 0),
            _ when type == typeof(Axis3D) => Axis3D.ZAxis,
            _ when type == typeof(Placement) => Placement.Translation(1, 0, 0),
            _ when type == typeof(Angle) => Angle.FromDegrees(10),
            _ when type == typeof(Shape) => new Box(4, 4, 4).Shape,
            _ when type == typeof(IShape2D) => new Rectangle(40, 40).Shape.Faces()[0],
            _ when type == typeof(GeneralTransform3D) => Activator.CreateInstance(type),
            _ when type == typeof(Edge) && shape.Edges().Count > 0 => shape.Edges()[0],
            _ when type == typeof(Face) && shape.Faces().Count > 0 => shape.Faces()[0],
            _ when type == typeof(Vertex) && shape.Vertices().Count > 0 => shape.Vertices()[0],
            _ when type == typeof(IEnumerable<Edge>) => shape.Edges().ToList(),
            _ when type == typeof(Kerf.Fillets.RadiusLaw) => Kerf.Fillets.RadiusLaw.ChordWidth(1),
            _ when type == typeof(IEnumerable<Kerf.Fillets.EdgeFillet>) && shape.Edges().Count > 0 =>
                new List<Kerf.Fillets.EdgeFillet> { new(shape.Edges()[0], 1, 0.5) },
            _ when type == typeof(IEnumerable<Face>) => shape.Faces().ToList(),
            _ when type == typeof(IEnumerable<Vertex>) => shape.Vertices().ToList(),
            _ when type.IsEnum => Enum.GetValues(type).GetValue(0),
            _ when Plain(type) is { } plain => plain,
            _ when type == typeof(IEnumerable<Placement>) => new List<Placement> { Placement.Translation(1, 0, 0) },
            _ when type == typeof(IEnumerable<Shape>) => new List<Shape> { new Box(4, 4, 4).Shape },
            _ when type.IsGenericType && type.GetGenericTypeDefinition() == typeof(IEnumerable<>) && Plain(type.GetGenericArguments()[0]) is { } one
                => OneOf(type.GetGenericArguments()[0], one),
            _ when Nullable.GetUnderlyingType(type) is not null => null,
            _ => typeof(StandInMissing),
        };
        return !Equals(value, typeof(StandInMissing));
    }

    // The list given for a list of objects: the object; for a loft, the object between two plain sections, so a section's
    // warnings are judged where it isn't the first
    private static IList Sections(MethodBase member, Type element, ModelShape given)
    {
        if (member.Name != "Loft" || given is not Sketch)
            return OneOf(element, given);
        var list = OneOf(element, Placement.Translation(0, 0, -10) * new Rectangle(4, 4));
        list.Add(given);
        list.Add(Placement.Translation(0, 0, 10) * new Rectangle(4, 4));
        return list;
    }

    private sealed class StandInMissing;

    // A plain object, warning of nothing, for a parameter that takes one of another kind than the object given (a sketch
    // added to a curve, a face a part is split by)
    private static ModelShape? Plain(Type type) =>
        type == typeof(object) ? null
        : type.IsAssignableFrom(typeof(Box)) ? new Box(4, 4, 4)
        : type.IsAssignableFrom(typeof(Rectangle)) ? new Rectangle(40, 40)
        : type.IsAssignableFrom(typeof(Line)) ? new Line(new Point3D(0, 0, 0), new Point3D(0, 5, 0))
        : null;

    private static IList OneOf(Type element, object given)
    {
        var list = (IList)Activator.CreateInstance(typeof(List<>).MakeGenericType(element))!;
        list.Add(given);
        return list;
    }

    internal enum Outcome { NotCalled, Failed, Carried, Lost }

    // One member called with the object given in one place (the receiver, -1, or a parameter): whether the object it made
    // carries the earlier warning, and why not judged where it isn't
    private static (Outcome Outcome, string Why) Judge(MethodInfo member, ModelShape given, int place)
    {
        var (made, outcome, why) = Make(member, given, place);
        if (made is null)
            return (outcome, why);
        return (made.Warnings.Any(w => w.Code == Earlier) ? Outcome.Carried : Outcome.Lost, "");
    }

    // One member called with the object given in one place, by the stand-ins above: the object it made (null where it made
    // none: not called, with why, or failed); the sweep AssuranceCoverageTests shares (decision 3492)
    internal static (ModelShape? Made, Outcome Outcome, string Why) Make(MethodInfo member, ModelShape given, int place)
    {
        if (Concrete(member, given) is not { } method)
            return (null, Outcome.NotCalled, "not for this kind");
        var parameters = method.GetParameters();
        given = For(member, given);
        if (place < 0 ? method.IsStatic || !method.DeclaringType!.IsInstanceOfType(given) : !TakesObject(parameters[place].ParameterType, given))
            return (null, Outcome.NotCalled, "doesn't take it here");
        var args = new object?[parameters.Length];
        // The other places that take an object are given a plain one
        for (int i = 0; i < parameters.Length; i++)
            if (!TryStandIn(member, parameters[i], given, i == place, out args[i]))
                return (null, Outcome.NotCalled, "no stand-in for " + parameters[i].ParameterType.Name);
        object? receiver = method.IsStatic ? null : place < 0 ? given : Plain(method.DeclaringType!);
        if (!method.IsStatic && receiver is null)
            return (null, Outcome.NotCalled, "no plain receiver");
        object? made;
        try
        {
            made = method.Invoke(receiver, args);
        }
        catch (TargetInvocationException e)
        {
            return (null, Outcome.Failed, e.InnerException?.GetType().Name + ": " + e.InnerException?.Message.Split((char)10)[0]);
        }
        catch (ArgumentException e)
        {
            return (null, Outcome.NotCalled, "can't be given: " + e.Message.Split((char)10)[0]);
        }
        ModelShape? shape = made as ModelShape;
        if (made is not null && made.GetType() is { IsGenericType: true } type && type.GetGenericTypeDefinition() == typeof(Result<>))
        {
            if (!(bool)type.GetProperty("IsSuccess")!.GetValue(made)!)
            {
                var errors = ((ImmutableArray<Diagnostic>)type.GetProperty("Diagnostics")!.GetValue(made)!).Where(d => d.IsError).ToList();
                return (null, Outcome.Failed, "failed: " + (errors.Count > 0 ? errors[0].Message.Split((char)10)[0] : ""));
            }
            var value = type.GetProperty("Value")!.GetValue(made);
            shape = value as ModelShape ?? (value?.GetType() is { IsGenericType: true } swept && swept.GetGenericTypeDefinition() == typeof(Swept<>)
                ? swept.GetProperty("Shape")!.GetValue(value) as ModelShape
                // a loft's part or surface, beside its report (decision 3309)
                : value is LoftedPart lofted ? lofted.Part : value is LoftedSurface surface ? surface.Surface : null);
        }
        if (shape is null)
            return (null, Outcome.Failed, "made no object");
        // An empty object made of nothing is no object of the input's: not judged
        if (shape.IsEmpty)
            return (null, Outcome.Failed, "empty");
        return (shape, Outcome.Carried, "");
    }

    [Fact]
    public void Every_object_made_from_a_warned_object_carries_its_warning()
    {
        var lost = new List<string>();
        var counts = new Dictionary<Outcome, int>();
        var judged = new HashSet<string>(StringComparer.Ordinal);
        var members = new HashSet<string>(StringComparer.Ordinal);
        foreach (var member in Members().Where(m => MakesObject(m.ReturnType)))
        {
            var name = $"{member.DeclaringType!.Name}.{member.Name}({string.Join(", ", member.GetParameters().Select(p => p.ParameterType.Name))})";
            members.Add(name);
            foreach (var given in Inputs())
                // The object in each place it can go: the receiver, then each parameter in turn
                for (int place = member.IsStatic ? 0 : -1; place < member.GetParameters().Length; place++)
                {
                    var (outcome, why) = Judge(member, given, place);
                    counts[outcome] = counts.GetValueOrDefault(outcome) + 1;
                    if (outcome is Outcome.Carried or Outcome.Lost)
                        judged.Add(name);
                    if (outcome == Outcome.Lost)
                        lost.Add($"{name} given a {given.GetType().Name} at {(place < 0 ? "this" : member.GetParameters()[place].Name)}");
                    if (Environment.GetEnvironmentVariable("KERF_REACH_LIST") is { Length: > 0 } && outcome != Outcome.NotCalled | why.StartsWith("can't", StringComparison.Ordinal))
                        output.WriteLine($"{outcome}\t{name}\t{given.GetType().Name}\t{(place < 0 ? "this" : member.GetParameters()[place].Name)}\t{why}");
                }
        }
        output.WriteLine(string.Join(", ", counts.OrderBy(c => c.Key).Select(c => $"{c.Key} {c.Value}")) + $"; members {members.Count}, judged {judged.Count}");
        Assert.True(lost.Count == 0, "Made without the input's earlier warning:" + (char)10 + string.Join((char)10, lost));
        // Not vacuous: the members that matter most are each judged, and a good part of the layer
        var unjudged = MustJudge.Where(m => !judged.Any(j => j.Contains($".{m}(", StringComparison.Ordinal))).ToList();
        Assert.True(unjudged.Count == 0, "Never judged: " + string.Join(", ", unjudged));
        Assert.True(judged.Count >= 100, $"only {judged.Count} members judged");
    }
}
