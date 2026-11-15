// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Reflection;

namespace Kerf.Kernel.PublicApi.Tests;

/// <summary>
/// The kernel takes its locks on plain objects, never on <see cref="Lock"/> (decision 30303): in .NET 10's multithreaded
/// WebAssembly runtime a contended <see cref="Lock"/> throws <see cref="SynchronizationLockException"/> on leaving and
/// stops excluding, so a parallel loop there failed or hung. Every field, property and local of every type is looked at.
/// </summary>
public class NoThreadingLockTests
{
    private const BindingFlags All = BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.Static | BindingFlags.Instance |
                                     BindingFlags.DeclaredOnly;

    private static bool IsLock(Type type) => (Nullable.GetUnderlyingType(type) ?? type) == typeof(Lock);

    [Fact]
    public void No_kernel_type_holds_or_declares_a_threading_lock()
    {
        List<string> found = [];
        foreach (Assembly assembly in PublicApiBaselineTests.Assemblies())
        {
            foreach (Type type in assembly.GetTypes())
            {
                found.AddRange(type.GetFields(All).Where(f => IsLock(f.FieldType)).Select(f => $"{type.FullName}.{f.Name}"));
                found.AddRange(type.GetProperties(All).Where(p => IsLock(p.PropertyType)).Select(p => $"{type.FullName}.{p.Name}"));
                foreach (MethodBase method in type.GetMethods(All).Cast<MethodBase>().Concat(type.GetConstructors(All)))
                {
                    if (method.GetMethodBody()?.LocalVariables.Any(l => IsLock(l.LocalType)) == true)
                    {
                        found.Add($"{type.FullName}.{method.Name} (a local)");
                    }
                }
            }
        }

        Assert.True(found.Count == 0, "System.Threading.Lock in: " + string.Join(", ", found));
    }
}
