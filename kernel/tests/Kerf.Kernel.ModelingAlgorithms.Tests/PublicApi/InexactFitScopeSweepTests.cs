// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Reflection;
using Kerf.Construction;
using Kerf.Geometry;
using Kerf.Topology;
using Xunit.Abstractions;

namespace Kerf.Kernel.ModelingAlgorithms.Tests.PublicApi;

/// <summary>
/// Every public operation of the kernel runs its approximations inside a scope that watches for one kept past its
/// tolerance (<c>InexactFits.Watched</c>, decision 2797), checked at run time (the review of f476fc251, which found the
/// first check, a reading of the sources for the boundaries' shape, would miss one written another way): under the
/// tests' hook every fit proved and every report made outside a scope is noted, and a sweep calls every public static
/// method and extension member that returns a result, on simple shapes, with arguments it can make (a box, a filleted
/// box, a sphere fused with a cylinder; small numbers; no options), and fails on any note.
/// </summary>
public class InexactFitScopeSweepTests(ITestOutputHelper output)
{
    [Fact]
    public void Every_public_operation_measures_its_fits_inside_a_scope()
    {
        Shape box = Primitives.Box(10, 8, 6).Value.Shape;
        Shape filleted = Kerf.Fillets.FilletOperations.Fillet(box, box.SubShapes<Edge>().ToList(), 1).Value.Shape;
        Shape round = Kerf.Booleans.BooleanOperations.Fuse([Primitives.Sphere(4).Value.Shape], [Primitives.Cylinder(2, 8).Value.Shape]).Value.Shape;
        int called = 0, skipped = 0;
        var unwatched = new List<string>();
        int watched = 0;
        foreach (Shape sample in new[] { box, filleted, round })
        {
            using (InexactFits.CheckWatched(out InexactFits.Check check))
            {
                foreach (MethodInfo method in Operations())
                {
                    if (Arguments(method, sample) is not { } call)
                    {
                        skipped++;
                        continue;
                    }

                    called++;
                    try
                    {
                        call.Method.Invoke(null, call.Arguments);
                    }
                    catch (TargetInvocationException)
                    {
                        // a refusal of these arguments, or a failure: either way it ran, and the hook saw what it measured
                    }
                }
                watched += check.Watched;
                unwatched.AddRange(check.Unwatched);
            }
        }

        output.WriteLine($"{called} calls, {skipped} operations skipped (arguments it can't make), {watched} fits measured inside a scope");
        Assert.True(called > 150, $"only {called} calls");
        Assert.True(watched > 0, "no fit was measured: the sweep reaches no approximation");
        Assert.True(unwatched.Count == 0, "Fits measured outside every scope: " + string.Join(Environment.NewLine, unwatched.Distinct().Take(5)));
    }

    [Fact]
    public void The_hook_notes_a_fit_measured_outside_every_scope()
    {
        var circle = new TrimmedCurve3D(new CircleCurve3D(Frame3D.World, 2), 0, 1);
        using (InexactFits.CheckWatched(out InexactFits.Check check))
        {
            _ = new Kerf.Engine.Geometry.Conversion.ApproxCurve(circle, 1e-6, Continuity.C1, 4, 9);
            Assert.Single(check.Unwatched);
            Result<int> watched = InexactFits.Watched(() =>
            {
                _ = new Kerf.Engine.Geometry.Conversion.ApproxCurve(circle, 1e-6, Continuity.C1, 4, 9);
                return Result<int>.Success(1);
            });
            Assert.Single(check.Unwatched);
            Assert.Equal(1, check.Watched);
        }
    }

    private static IEnumerable<MethodInfo> Operations() =>
        new[] { typeof(Point3D).Assembly, typeof(Shape).Assembly, typeof(GeometryOperations).Assembly }
            .SelectMany(a => a.GetExportedTypes())
            .Where(t => t.IsAbstract && t.IsSealed)
            .SelectMany(t => t.GetMethods(BindingFlags.Public | BindingFlags.Static | BindingFlags.DeclaredOnly))
            .Where(m => IsResult(m.ReturnType) && !m.Name.StartsWith("get_", StringComparison.Ordinal))
            .OrderBy(m => m.DeclaringType!.FullName, StringComparer.Ordinal).ThenBy(m => m.ToString(), StringComparer.Ordinal);

    private static bool IsResult(Type type) =>
        type == typeof(Result) || (type.IsGenericType && type.GetGenericTypeDefinition() == typeof(Result<>));

    // The method, closed over the sample's type where it is generic, and arguments for every parameter; null where one
    // can't be made
    private static (MethodInfo Method, object?[] Arguments)? Arguments(MethodInfo method, Shape sample)
    {
        if (method.IsGenericMethodDefinition)
        {
            Type[] parameters = method.GetGenericArguments();
            if (parameters.Length > 2)
            {
                return null;
            }
            try
            {
                method = method.MakeGenericMethod([.. parameters.Select(_ => typeof(Shape))]);
            }
            catch (ArgumentException)
            {
                return null;
            }
        }

        ParameterInfo[] infos = method.GetParameters();
        var arguments = new object?[infos.Length];
        for (int i = 0; i < infos.Length; i++)
        {
            ParameterInfo p = infos[i];
            Type t = p.ParameterType;
            if (t.IsByRef)
            {
                t = t.GetElementType()!;
            }

            object? value = Make(t, p.Name ?? "", sample, out bool made);
            if (!made)
            {
                if (!p.HasDefaultValue)
                {
                    return null;
                }
                value = p.DefaultValue;
            }
            arguments[i] = value;
        }
        return (method, arguments);
    }

    private static object? Make(Type t, string name, Shape sample, out bool made)
    {
        made = true;
        Face face = sample.SubShapes<Face>().First();
        Edge edge = sample.SubShapes<Edge>().First();
        if (t == typeof(Shape))
        {
            return sample;
        }
        if (t == typeof(Solid) && sample.TryAs(out Solid solid))
        {
            return solid;
        }
        if (t == typeof(Face))
        {
            return face;
        }
        if (t == typeof(Edge))
        {
            return edge;
        }
        if (t == typeof(Wire))
        {
            return sample.SubShapes<Wire>().First();
        }
        if (t == typeof(Shell))
        {
            return sample.SubShapes<Shell>().First();
        }
        if (t == typeof(Vertex))
        {
            return sample.SubShapes<Vertex>().First();
        }
        if (t == typeof(IReadOnlyList<Shape>) || t == typeof(IEnumerable<Shape>))
        {
            return new List<Shape> { sample };
        }
        if (t == typeof(IEnumerable<Edge>) || t == typeof(IReadOnlyList<Edge>))
        {
            return sample.SubShapes<Edge>().Take(2).ToList();
        }
        if (t == typeof(IEnumerable<Face>) || t == typeof(IReadOnlyList<Face>))
        {
            return new List<Face> { face };
        }
        if (t == typeof(double))
        {
            return name.Contains("angle", StringComparison.OrdinalIgnoreCase) ? 0.5
                 : name.Contains("tolerance", StringComparison.OrdinalIgnoreCase) || name.Contains("deflection", StringComparison.OrdinalIgnoreCase) ? 0.01
                 : 1.0;
        }
        if (t == typeof(int))
        {
            return 1;
        }
        if (t == typeof(Point3D))
        {
            return name.Contains("end", StringComparison.OrdinalIgnoreCase) ? new Point3D(5, 6, 7) : new Point3D(1, 2, 3);
        }
        if (t == typeof(Vector3D))
        {
            return new Vector3D(0, 0, 1);
        }
        if (t == typeof(Direction3D))
        {
            return Direction3D.UnitZ;
        }
        if (t == typeof(Frame3D))
        {
            return Frame3D.World;
        }
        if (t == typeof(Circle3D))
        {
            return new Circle3D(Frame3D.World, 2);
        }
        if (t == typeof(Curve3D) || t == typeof(BSplineCurve3D))
        {
            return new BSplineCurve3D([new Point3D(0, 0, 0), new Point3D(3, 2, 0), new Point3D(6, -1, 1), new Point3D(10, 1, 0)], [0.0, 1.0], [4, 4], 3);
        }
        if (t == typeof(Surface))
        {
            return new SphericalSurface(new CoordinateSystem(Point3D.Origin, Direction3D.UnitZ, Direction3D.UnitX), 3);
        }
        if (t == typeof(Stream))
        {
            return new MemoryStream();
        }
        if (t == typeof(CancellationToken))
        {
            return CancellationToken.None;
        }
        made = false;
        return null;
    }
}
