// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Reflection;
using Kerf.Geometry;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// The dot and cross products are named, not operators (decision 67001): <c>a * b</c> between two vectors read as a
/// scaling and <c>a ^ b</c> as an exclusive or, so OCCT's two operators went in 0.11.0 and must not come back.
/// </summary>
public class VectorOperatorGuardTests
{
    private static readonly Type[] VectorTypes = [typeof(Vector2D), typeof(Vector3D), typeof(Direction2D), typeof(Direction3D)];

    [Fact]
    public void No_vector_or_direction_multiplies_another_by_an_operator()
    {
        // On the four types, and anywhere else in the kernel's assemblies: a C# 14 extension operator lives in another
        // static class (review 1, N4); Kerf.Modeling's are guarded in its own tests
        Assembly[] kernel = [typeof(Vector3D).Assembly, typeof(Kerf.Topology.Shape).Assembly,
                             typeof(Kerf.Fillets.ChamferOptions).Assembly, typeof(Kerf.Exchange.StepWriteOptions).Assembly];
        Assert.Empty(Found(kernel.Distinct().SelectMany(a => a.GetTypes())));
    }

    /// <summary>The operators <c>*</c> between two of the four types and <c>^</c> on any of them, declared by <paramref name="types"/>.</summary>
    internal static List<string> Found(IEnumerable<Type> types) =>
        types.SelectMany(t => t.GetMethods(BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Static | BindingFlags.DeclaredOnly))
            .Where(m => m.Name is "op_Multiply" or "op_ExclusiveOr")
            .Where(m => m.GetParameters() is var ps
                        && (m.Name == "op_ExclusiveOr" ? ps.Any(p => VectorTypes.Contains(Plain(p.ParameterType)))
                                                       : ps is [var a, var b] && VectorTypes.Contains(Plain(a.ParameterType)) && VectorTypes.Contains(Plain(b.ParameterType))))
            .Select(m => $"{m.DeclaringType!.FullName}.{m.Name}({string.Join(", ", m.GetParameters().Select(p => Plain(p.ParameterType).Name))})")
            .ToList();

    [Fact]
    public void Scaling_by_a_number_stays_an_operator()
    {
        Assert.Equal(new Vector3D(2, 4, 6), new Vector3D(1, 2, 3) * 2);
        Assert.Equal(new Vector2D(2, 4), 2 * new Vector2D(1, 2));
        Assert.Equal(32, new Vector3D(1, 2, 3).Dot(new Vector3D(4, 5, 6)));
        Assert.Equal(new Vector3D(0, 0, 1), new Vector3D(1, 0, 0).Cross(new Vector3D(0, 1, 0)));
    }

    // `in` parameters are by-reference types to reflection
    private static Type Plain(Type t) => t.IsByRef ? t.GetElementType()! : t;
}
