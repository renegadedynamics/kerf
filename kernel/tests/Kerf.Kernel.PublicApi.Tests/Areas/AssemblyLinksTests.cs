// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Tests.Shared;

#pragma warning disable CS0169, CS0649, CS0414, CA1823 // The samples below are read as compiled code, never run

namespace Kerf.Kernel.PublicApi.Tests.Areas;

/// <summary>
/// The area test sees every kind of link (decision 72001): each sample below uses <see cref="Target"/> in one way only,
/// and is read from this test assembly as the kernel's types are from theirs.
/// </summary>
public class AssemblyLinksTests
{
    private const string Space = "Kerf.Kernel.PublicApi.Tests.Areas.";

    private static readonly AssemblyLinks Read = AssemblyLinks.Read(typeof(AssemblyLinksTests).Assembly.Location);

    [Theory]
    [InlineData(nameof(BodyCall), "in the body of Use")]
    [InlineData(nameof(BodyField), "in the body of Use")]
    [InlineData(nameof(BodyCast), "in the body of Use")]
    [InlineData(nameof(BodyTypeOf), "in the body of Use")]
    [InlineData(nameof(BodyCatch), "in the body of Use")]
    [InlineData(nameof(BodyGenericCall), "in the body of Use")]
    [InlineData(nameof(BodyAfterSwitch), "in the body of Use")]
    [InlineData(nameof(ReturnType), "in the signature of Use")]
    [InlineData(nameof(ParameterType), "in the signature of Use")]
    [InlineData(nameof(ParameterGeneric), "in the signature of Use")]
    [InlineData(nameof(PropertyType), "in the signature of get_Use")]
    [InlineData(nameof(DelegateType), "in the signature of Invoke")]
    [InlineData(nameof(FieldType), "as the type of field _use")]
    [InlineData(nameof(FieldGeneric), "as the type of field _use")]
    [InlineData(nameof(FieldArray), "as the type of field _use")]
    [InlineData(nameof(BaseType), "as its base type")]
    [InlineData(nameof(BaseGeneric), "as its base type")]
    [InlineData(nameof(InterfaceGeneric), "as an interface it implements")]
    [InlineData(nameof(Constraint<>), "in a constraint of the type")]
    [InlineData(nameof(MethodConstraint), "in a constraint of Use")]
    [InlineData(nameof(AttributeTypeOf), "in an attribute on the type")]
    [InlineData(nameof(AttributeGeneric), "in an attribute on Use")]
    [InlineData(nameof(AttributeNamed), "in an attribute on field _use")]
    [InlineData(nameof(InLambda), "in the body of <Use>")]
    [InlineData(nameof(InIterator), "in the body of MoveNext")]
    [InlineData(nameof(InAsync), "in the body of MoveNext")]
    [InlineData(nameof(InLocalFunction), "in the body of <Use>")]
    [InlineData(nameof(InNestedType), "in the body of Use")]
    [InlineData(nameof(InFileType), "in the body of Use")]
    public void A_link_of_each_kind_is_seen(string user, string where) =>
        Assert.Contains(Read.Links, l => l.From == Space + user && l.To == Space + nameof(Target) && l.Where.StartsWith(where, StringComparison.Ordinal));

    [Fact]
    public void The_attribute_itself_is_a_link() =>
        Assert.Contains(Read.Links, l => l.From == Space + nameof(AttributeTypeOf) && l.To == Space + nameof(MarkAttribute));

    [Fact]
    public void A_type_that_uses_nothing_has_no_link() =>
        Assert.DoesNotContain(Read.Links, l => l.From == Space + nameof(Target));

    [Theory]
    [InlineData(nameof(BodyCall))]
    [InlineData(nameof(ITarget))] // no code in it
    [InlineData(nameof(TargetKind))]
    [InlineData(nameof(DelegateType))]
    [InlineData(nameof(InFileType))]
    public void Every_kind_of_type_has_its_file(string type) =>
        Assert.EndsWith("/Areas/AssemblyLinksTests.cs", Assert.Single(Read.Files[Space + type]));
}

internal interface ITarget;

internal enum TargetKind
{
    One,
}

internal class Target : Exception
{
    public static int Value;

    public static int Call() => 1;
}

internal class MarkAttribute : Attribute
{
    public MarkAttribute()
    {
    }

    public MarkAttribute(Type type) => Type = type;

    public Type? Type { get; set; }

    public TargetKind Kind { get; set; }
}

internal sealed class MarkAttribute<T> : Attribute;

internal interface IOf<T>;

internal class Of<T>;

internal class BodyCall
{
    public static int Use() => Target.Call();
}

internal class BodyField
{
    public static int Use() => Target.Value;
}

internal class BodyCast
{
    public static bool Use(object o) => o is Target;
}

internal class BodyTypeOf
{
    public static Type Use() => typeof(Target);
}

internal class BodyCatch
{
    public static void Use(Action a)
    {
        try
        {
            a();
        }
        catch (Target)
        {
        }
    }
}

internal class BodyGenericCall
{
    public static object Use() => Array.Empty<Target>();
}

// The reader has to step over the switch's table to find what is after it
internal class BodyAfterSwitch
{
    public static int Use(int i)
    {
        switch (i)
        {
            case 0: return 5;
            case 1: return 7;
            case 2: return 1;
            case 3: return 9;
            case 4: return 2;
            default: return Target.Call();
        }
    }
}

internal class ReturnType
{
    public static Target? Use() => null;
}

internal class ParameterType
{
    public static void Use(ref Target t)
    {
    }
}

internal class ParameterGeneric
{
    public static void Use(Func<int, IReadOnlyList<Target[]>> t)
    {
    }
}

internal class PropertyType
{
    public static Target? Use => null;
}

internal delegate void DelegateType(Target t);

internal class FieldType
{
    private readonly Target? _use;
}

internal class FieldGeneric
{
    private readonly Dictionary<int, Target>? _use;
}

internal class FieldArray
{
    private readonly Target[]? _use;
}

internal class BaseType : Target;

internal class BaseGeneric : Of<Target>;

internal class InterfaceGeneric : IOf<Target>;

internal class Constraint<T>
    where T : Target;

internal class MethodConstraint
{
    public static void Use<T>()
        where T : Target
    {
    }
}

[Mark(typeof(List<Target>))]
internal class AttributeTypeOf;

internal class AttributeGeneric
{
    [Mark<Target>]
    public static void Use()
    {
    }
}

internal class AttributeNamed
{
    [Mark(Type = typeof(Target), Kind = TargetKind.One)]
    private readonly int _use;
}

internal class InLambda
{
    public static Func<int> Use(int i) => () => i + Target.Call();
}

internal class InIterator
{
    public static IEnumerable<int> Use()
    {
        yield return Target.Call();
    }
}

internal class InAsync
{
    public static async Task<int> Use()
    {
        await Task.Yield();
        return Target.Call();
    }
}

internal class InLocalFunction
{
    public static int Use(int i)
    {
        return More(i) + More(2);

        static int More(int j) => j + Target.Call();
    }
}

internal class InNestedType
{
    private struct Inner
    {
        public static int Use() => Target.Call();
    }
}

file class InFileType
{
    public static int Use() => Target.Call();
}
