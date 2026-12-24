// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Runtime.CompilerServices;
using System.Runtime.Loader;

namespace Kerf.Tests.Shared;

/// <summary>
/// Marks a test process's start and end in the file <c>KERF_HOST_END</c> names, for the judge of a full run (decision 71001):
/// a process that dies after its results are written, as it ends, leaves a clean results file and <c>dotnet test</c> exits 0.
/// Does nothing where the variable isn't set.
/// </summary>
internal static class HostEnd
{
    private const string Variable = "KERF_HOST_END";

#pragma warning disable CA2255 // A test assembly is loaded by its host alone, and has no other place that runs before its tests
    [ModuleInitializer]
#pragma warning restore CA2255
    internal static void Watch()
    {
        if (Environment.GetEnvironmentVariable(Variable) is not { Length: > 0 } path)
        {
            return;
        }

        // Not for the processes a test starts, some of which are meant to die
        Environment.SetEnvironmentVariable(Variable, null);
        File.AppendAllText(path, "started\n");
        void Ended(object? sender, EventArgs e) => File.AppendAllText(path, $"ended {Environment.ExitCode}\n");
        // Added as the process begins to end (Unloading is raised before ProcessExit), so that it runs after every handler of
        // ProcessExit added before then
        AssemblyLoadContext.Default.Unloading += _ => AppDomain.CurrentDomain.ProcessExit += Ended;
    }
}
