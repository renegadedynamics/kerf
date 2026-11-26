// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Diagnostics;
using System.Globalization;
using Kerf.Kernel.Tests;

namespace Kerf.Kernel.Reliability.Tests;

/// <summary>
/// A scenario's process ends when the process that started it goes (decision 11304), so a case that spins isn't left
/// running with nothing to keep its limit when a test run is killed.
/// </summary>
public class OrphanGuardTests
{
    private static Process Start(string scenario, int? parent)
    {
        var start = new ProcessStartInfo(Environment.GetEnvironmentVariable("DOTNET_HOST_PATH") ?? "dotnet")
        {
            RedirectStandardOutput = true,
            RedirectStandardError = true,
            UseShellExecute = false,
        };
        start.ArgumentList.Add("exec");
        start.ArgumentList.Add(typeof(ChildProcess).Assembly.Location);
        start.ArgumentList.Add(scenario);
        start.Environment.Remove(OrphanGuard.Variable);
        if (parent is { } id)
        {
            start.Environment[OrphanGuard.Variable] = id.ToString(CultureInfo.InvariantCulture);
        }
        return Process.Start(start)!;
    }

    [Fact]
    public async Task A_scenario_ends_when_the_process_that_started_it_goes()
    {
        // The process the scenario watches stands in for the test process: it waits, and is killed
        using Process parent = Start("waits", parent: null);
        using Process child = Start("waits", parent.Id);
        Task<string> errors = child.StandardError.ReadToEndAsync();
        try
        {
            // Still running while its parent is
            Assert.False(child.WaitForExit(3000));
            parent.Kill(entireProcessTree: true);
            Assert.True(child.WaitForExit(30_000), "The scenario ran on after the process that started it had gone.");
            Assert.Equal(3, child.ExitCode);
            Assert.Contains("has gone, so this one is stopped", await errors);
        }
        finally
        {
            if (!parent.HasExited)
            {
                parent.Kill(entireProcessTree: true);
            }
            if (!child.HasExited)
            {
                child.Kill(entireProcessTree: true);
            }
        }
    }
}
