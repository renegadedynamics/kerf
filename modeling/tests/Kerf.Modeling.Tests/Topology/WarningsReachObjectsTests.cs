using System.Collections;
using System.Collections.Immutable;
using System.Reflection;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>
/// Unit ERR's guard that an object carries its inputs' earlier warnings (decision 60002, the owner's Q1): every public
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

    private static bool IsObject(Type type) => typeof(ModelShape).IsAssignableFrom(type);

    // Whether the member makes an object: one, or a result of one
    private static bool MakesObject(Type returned) =>
        IsObject(returned) || returned.IsGenericType && returned.GetGenericTypeDefinition() == typeof(Result<>) && IsObject(returned.GetGenericArguments()[0]);

    // Whether a warned object (or a list of one) can be given for the parameter
    private static bool TakesObject(Type parameter, ModelShape given) =>
        parameter != typeof(object) && parameter.IsInstanceOfType(given)
        || parameter.IsGenericType && parameter.GetGenericTypeDefinition() == typeof(IEnumerable<>)
           && parameter.GetGenericArguments()[0] != typeof(object) && parameter.GetGenericArguments()[0].IsInstanceOfType(given);

    // The members: public static methods of the layer's public static classes (operations, extensions), public instance
    // methods and operators of the objects' classes, each making an object
    private static IEnumerable<MethodInfo> Members()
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

    // A stand-in for a parameter that isn't the object: its default, or a plain value of its type; null where there is none
    private static bool TryStandIn(ParameterInfo parameter, ModelShape given, bool first, out object? value)
    {
        var type = parameter.ParameterType;
        if (first && TakesObject(type, given))
        {
            value = type.IsGenericType && type.GetGenericTypeDefinition() == typeof(IEnumerable<>) ? OneOf(type.GetGenericArguments()[0], given) : given;
            return true;
        }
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

    private enum Outcome { NotCalled, Failed, Carried, Lost }

    [ThreadStatic]
    private static string? Why;

    // One member called with one object: whether the object it made carries the earlier warning
    private static Outcome Judge(MethodInfo member, ModelShape given)
    {
        if (Concrete(member, given) is not { } method)
            return Outcome.NotCalled;
        var parameters = method.GetParameters();
        // An instance member is called on the object given, a static one given it as an argument
        bool takes = method.IsStatic ? parameters.Any(p => TakesObject(p.ParameterType, given)) : method.DeclaringType!.IsInstanceOfType(given);
        if (!takes)
            return Outcome.NotCalled;
        var args = new object?[parameters.Length];
        // The first parameter that takes the object is given it, a static member's; the rest plain stand-ins
        int first = method.IsStatic ? Array.FindIndex(parameters, p => TakesObject(p.ParameterType, given)) : -1;
        for (int i = 0; i < parameters.Length; i++)
            if (!TryStandIn(parameters[i], given, i == first, out args[i]))
            {
                Why = "no stand-in for " + parameters[i].ParameterType.Name;
                return Outcome.NotCalled;
            }
        Why = "";
        object? made;
        try
        {
            made = method.Invoke(method.IsStatic ? null : given, args);
        }
        catch (TargetInvocationException e)
        {
            Why = e.InnerException?.GetType().Name + ": " + e.InnerException?.Message.Split((char)10)[0];
            return Outcome.Failed;
        }
        catch (ArgumentException)
        {
            return Outcome.NotCalled;
        }
        ModelShape? shape = made as ModelShape;
        if (made is not null && made.GetType() is { IsGenericType: true } type && type.GetGenericTypeDefinition() == typeof(Result<>))
        {
            if (!(bool)type.GetProperty("IsSuccess")!.GetValue(made)!)
            {
                var errors = ((ImmutableArray<Diagnostic>)type.GetProperty("Diagnostics")!.GetValue(made)!).Where(d => d.IsError).ToList();
                Why = "failed: " + (errors.Count > 0 ? errors[0].Message.Split((char)10)[0] : "");
                return Outcome.Failed;
            }
            shape = type.GetProperty("Value")!.GetValue(made) as ModelShape;
        }
        if (shape is null)
            return Outcome.Failed;
        // An empty object made of nothing is no object of the input's: not judged
        if (shape.IsEmpty)
        {
            Why = "empty";
            return Outcome.Failed;
        }
        return shape.Warnings.Any(w => w.Code == Earlier) ? Outcome.Carried : Outcome.Lost;
    }

    [Fact]
    public void Every_object_made_from_a_warned_object_carries_its_warning()
    {
        var lost = new List<string>();
        var counts = new Dictionary<Outcome, int>();
        foreach (var member in Members().Where(m => MakesObject(m.ReturnType)))
        {
            var name = $"{member.DeclaringType!.Name}.{member.Name}({string.Join(", ", member.GetParameters().Select(p => p.ParameterType.Name))})";
            foreach (var given in Inputs())
            {
                var outcome = Judge(member, given);
                counts[outcome] = counts.GetValueOrDefault(outcome) + 1;
                if (outcome == Outcome.Lost)
                    lost.Add($"{name} given a {given.GetType().Name}");
                if (Environment.GetEnvironmentVariable("KERF_REACH_LIST") is { Length: > 0 })
                    output.WriteLine($"{outcome}	{name}	{given.GetType().Name}	{Why}");
            }
        }
        output.WriteLine(string.Join(", ", counts.OrderBy(c => c.Key).Select(c => $"{c.Key} {c.Value}")));
        Assert.True(lost.Count == 0, "Made without the input's earlier warning:" + (char)10 + string.Join((char)10, lost));
        // Not vacuous: the sweep judges a good part of the layer
        Assert.True(counts.GetValueOrDefault(Outcome.Carried) >= 160, $"only {counts.GetValueOrDefault(Outcome.Carried)} judged");
    }
}
