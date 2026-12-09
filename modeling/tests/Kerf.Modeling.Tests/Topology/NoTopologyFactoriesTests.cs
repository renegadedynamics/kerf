using System.Reflection;
using System.Reflection.Metadata;
using System.Reflection.PortableExecutable;
using System.Runtime.CompilerServices;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>
/// Decision 52003: Kerf.Modeling puts no static factories on the kernel's shapes (<c>Solid.MakeBox</c>,
/// <c>Edge.MakeLine</c>, …, deleted in 0.11.0): each capability has a public route, an object's <c>Make</c>, an operation
/// or a kernel factory. The code more than one object shares is <c>ShapeBuilders</c>', internal, and these tests use the
/// public routes, so that nothing here leans on what a user can't call; the twisted extrusion, with no public route until
/// K14 (decision 52008), is the one exception.
/// </summary>
public class NoTopologyFactoriesTests
{
    private static readonly Type[] TopologyExtensions =
    [
        typeof(SolidExtensions), typeof(ShellExtensions), typeof(FaceExtensions), typeof(WireExtensions),
        typeof(EdgeExtensions), typeof(VertexExtensions), typeof(CompoundExtensions), typeof(ShapeExtensions),
    ];

    [Fact]
    public void The_shapes_extensions_hold_no_static_factory()
    {
        // A static extension member is a public static method with no receiver: neither an extension method ([Extension],
        // its receiver first) nor an extension property's accessor. Only Shape.CombinedCenter, a measure, is one.
        var statics = TopologyExtensions
            .SelectMany(t => t.GetMethods(BindingFlags.Public | BindingFlags.Static | BindingFlags.DeclaredOnly))
            .Where(m => !m.IsDefined(typeof(ExtensionAttribute)) && !m.Name.StartsWith("get_", StringComparison.Ordinal)
                        && !m.Name.StartsWith("set_", StringComparison.Ordinal) && !m.Name.StartsWith("op_", StringComparison.Ordinal))
            .Select(m => $"{m.DeclaringType!.Name}.{m.Name}")
            .Distinct()
            .Order(StringComparer.Ordinal);
        Assert.Equal(["ShapeExtensions.CombinedCenter"], statics);
    }

    [Fact]
    public void The_tests_call_no_shape_builder_but_the_twisted_extrusion()
    {
        // Read from this assembly's metadata: every member of Kerf.Modeling.ShapeBuilders it references
        using var stream = File.OpenRead(typeof(NoTopologyFactoriesTests).Assembly.Location);
        using var pe = new PEReader(stream);
        var reader = pe.GetMetadataReader();
        var called = new SortedSet<string>(StringComparer.Ordinal);
        foreach (var handle in reader.MemberReferences)
        {
            var member = reader.GetMemberReference(handle);
            if (member.Parent.Kind != HandleKind.TypeReference)
                continue;
            var type = reader.GetTypeReference((TypeReferenceHandle)member.Parent);
            if (reader.GetString(type.Namespace) == "Kerf.Modeling" && reader.GetString(type.Name) == "ShapeBuilders")
                called.Add(reader.GetString(member.Name));
        }

        Assert.Equal(["TwistedExtrusion"], called);
    }
}
