// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Text;
using System.Text.RegularExpressions;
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
    [InlineData(nameof(HeldResult), "in the body of Use")]
    [InlineData(nameof(HeldLocal), "in the body of Use")]
    [InlineData(nameof(HeldField), "in the body of Use")]
    [InlineData(nameof(HeldParameter), "in the body of Use")]
    [InlineData(nameof(HeldByGenericType), "in the body of Use")]
    [InlineData(nameof(HeldFieldOfGenericType), "in the body of Use")]
    [InlineData(nameof(HeldByGenericMethod), "in the body of Use")]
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
    [InlineData(nameof(AttributeAfterEnums), "in an attribute on the type")]
    [InlineData(nameof(AttributeAfterNull), "in an attribute on the type")]
    [InlineData(nameof(AttributeOnParameter), "in an attribute on a parameter or the return value of Use")]
    [InlineData(nameof(AttributeOnReturn), "in an attribute on a parameter or the return value of Use")]
    [InlineData(nameof(AttributeOnProperty), "in an attribute on property Use")]
    [InlineData(nameof(AttributeOnEvent), "in an attribute on event Use")]
    [InlineData(nameof(AttributeOnTypeParameter<>), "in an attribute on a type parameter of the type")]
    [InlineData(nameof(AttributeOnMethodTypeParameter), "in an attribute on a type parameter of Use")]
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
    public void What_cannot_be_read_names_the_type()
    {
        // This assembly again, with the name of an enum in an attribute's argument spoilt
        string from = typeof(AssemblyLinksTests).Assembly.Location, folder = Directory.CreateTempSubdirectory("kerf-links-").FullName;
        try
        {
            string to = Path.Combine(folder, Path.GetFileName(from));
            byte[] image = File.ReadAllBytes(from);
            int at = image.AsSpan().IndexOf(Encoding.UTF8.GetBytes(Space + nameof(BoxedKind)));
            Assert.True(at > 0);
            image[at + Space.Length] = (byte)'X';
            File.WriteAllBytes(to, image);
            File.Copy(Path.ChangeExtension(from, ".pdb"), Path.ChangeExtension(to, ".pdb"));

            string message = Assert.Throws<BadImageFormatException>(() => AssemblyLinks.Read(to)).Message;
            Assert.Contains(Space + nameof(AttributeBoxedEnum), message);
            Assert.Contains("XoxedKind", message);
        }
        finally
        {
            Directory.Delete(folder, recursive: true);
        }
    }

    [Fact]
    public void Source_generated_code_needs_no_place_in_a_map()
    {
        // The generator's part of the type, and the types it makes for itself, are under obj
        Assert.Contains(Read.Files[Space + nameof(WithGeneratedCode)], f => f.Contains("/obj/", StringComparison.Ordinal));
        var files = Read.Files.Where(f => f.Key == Space + nameof(WithGeneratedCode) || f.Key.Contains(".Generated.", StringComparison.Ordinal)).ToDictionary(f => f.Key, f => f.Value);
        Assert.True(files.Count > 1);
        AreaMap.Result found = AreaMap.Check("Kerf.Kernel.PublicApi.Tests", files, Read.Links, "map.txt", "area Any\n  folders: Areas", "list.txt", "");
        Assert.True(found.Problems.Count == 0, found.Report);
        Assert.Equal(("Any", 1), Assert.Single(found.Types));
    }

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

    public SmallKind Small { get; set; }

    public LargeKind Large { get; set; }

    public object? Boxed { get; set; }
}

internal enum SmallKind : byte
{
    One = 1,
}

internal enum LargeKind : long
{
    One = 1,
}

internal enum BoxedKind : short
{
    One = 1,
}

internal class Holder
{
    public Target? Field;

    public Target? Held => null;

    public static object? Make<T>(Func<Target>? make) => null;

    public void Take(Target? t)
    {
    }
}

internal class Holder<T>
{
    public Target? Field;

    public Target? Held => null;
}

// Nothing in these names Target: it is in the signature of what they call or read
internal class HeldResult
{
    public static object? Use(Holder h) => h.Held;
}

// In Debug the local is of type Target; in Release there is none
internal class HeldLocal
{
    public static bool Use(Holder h)
    {
        var a = h.Held;
        return a is null;
    }
}

internal class HeldField
{
    public static object? Use(Holder h) => h.Field;
}

internal class HeldParameter
{
    public static void Use(Holder h) => h.Take(null);
}

internal class HeldByGenericType
{
    public static object? Use(Holder<int> h) => h.Held;
}

internal class HeldFieldOfGenericType
{
    public static object? Use(Holder<int> h) => h.Field;
}

internal class HeldByGenericMethod
{
    public static object? Use() => Holder.Make<int>(null);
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

// Each enum's size has to be known to find what is after it
[Mark(Small = SmallKind.One, Large = LargeKind.One, Type = typeof(Target))]
internal class AttributeAfterEnums;

[Mark(null!)]
[Mark<Target>]
internal class AttributeAfterNull;

[Mark(Boxed = BoxedKind.One)]
internal class AttributeBoxedEnum;

internal class AttributeOnParameter
{
    public static void Use([Mark(typeof(Target))] int i)
    {
    }
}

internal class AttributeOnReturn
{
    [return: Mark(typeof(Target))]
    public static int Use() => 1;
}

internal class AttributeOnProperty
{
    [Mark(typeof(Target))]
    public static int Use => 1;
}

internal class AttributeOnEvent
{
    [Mark(typeof(Target))]
    public static event Action Use
    {
        add { }
        remove { }
    }
}

internal class AttributeOnTypeParameter<[Mark(typeof(Target))] T>;

internal class AttributeOnMethodTypeParameter
{
    public static void Use<[Mark(typeof(Target))] T>()
    {
    }
}

internal partial class WithGeneratedCode
{
    [GeneratedRegex("a+b")]
    public static partial Regex Use();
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
