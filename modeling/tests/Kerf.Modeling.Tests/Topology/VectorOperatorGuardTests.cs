// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Reflection;
using Kerf.Geometry;

namespace Kerf.Modeling.Tests.Topology;

/// <summary>
/// Kerf.Modeling declares no dot or cross product as an operator either (decision 67001): its C# 14 extension blocks
/// declare operators, and one of <c>*</c> between two vectors or directions, or <c>^</c> on one, would bring OCCT's back
/// past the kernel's guard (review 1, N4).
/// </summary>
public class VectorOperatorGuardTests
{
    private static readonly Type[] VectorTypes = [typeof(Vector2D), typeof(Vector3D), typeof(Direction2D), typeof(Direction3D)];

    [Fact]
    public void No_dot_or_cross_product_is_an_operator_in_Kerf_Modeling()
    {
        var found = typeof(Part).Assembly.GetTypes()
            .SelectMany(t => t.GetMethods(BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Static | BindingFlags.DeclaredOnly))
            .Where(m => m.Name is "op_Multiply" or "op_ExclusiveOr")
            .Where(m => m.GetParameters() is var ps
                        && (m.Name == "op_ExclusiveOr" ? ps.Any(p => VectorTypes.Contains(Plain(p.ParameterType)))
                                                       : ps is [var a, var b] && VectorTypes.Contains(Plain(a.ParameterType)) && VectorTypes.Contains(Plain(b.ParameterType))))
            .Select(m => $"{m.DeclaringType!.FullName}.{m.Name}")
            .ToList();
        Assert.Empty(found);
        // The scan sees extension operators: Placement * object is one
        Assert.Contains(typeof(Part).Assembly.GetTypes()
            .SelectMany(t => t.GetMethods(BindingFlags.Public | BindingFlags.Static | BindingFlags.DeclaredOnly)),
            m => m.Name == "op_Multiply" && m.GetParameters() is [var p, _] && Plain(p.ParameterType) == typeof(Kerf.Topology.Placement));
    }

    // `in` parameters are by-reference types to reflection
    private static Type Plain(Type t) => t.IsByRef ? t.GetElementType()! : t;
}
