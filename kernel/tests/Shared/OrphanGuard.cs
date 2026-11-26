// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.ComponentModel;
using System.Diagnostics;
using System.Globalization;

namespace Kerf.Kernel.Tests;

/// <summary>
/// Ends a process a test started for a case of its own when the test process that started it has gone (decision 11304).
/// The reliability scenarios and the corpus's cases run in processes of their own, each with a time limit kept by the
/// test that waits for it; when that test's process goes first (killed at the run's hang limit, crashed, or stopped by
/// hand), nothing keeps the limit, and a case that spins or overflows its heap runs on with nothing to report to, as
/// Swarf's test processes did on 24 November 2026. The test passes its own process id (<see cref="Pass"/>); the child
/// watches it (<see cref="Start"/>) and ends within a second or two of its going, saying so on its error stream.
/// </summary>
/// <remarks>
/// The id is passed rather than the parent read, as on Windows an orphan keeps its parent's id. A process found by its id
/// is held by its handle on Windows, so a new process given the same id isn't taken for it; on macOS and Linux an id
/// isn't given again until the ids have gone round (tens of thousands of processes), far longer than a case runs.
/// The test process vstest starts needs no guard: it is started with its runner's id and ends when the runner does.
/// </remarks>
internal static class OrphanGuard
{
    internal const string Variable = "KERF_TEST_PARENT";

    /// <summary>Has the process <paramref name="start"/> starts watch this one, and end when it goes.</summary>
    public static void Pass(ProcessStartInfo start) =>
        start.Environment[Variable] = Environment.ProcessId.ToString(CultureInfo.InvariantCulture);

    /// <summary>
    /// In a process started with <see cref="Pass"/>, watches the process that started it, and ends this one with exit code
    /// 3 when that one has gone. Does nothing in a process started otherwise (a case run by hand).
    /// </summary>
    public static void Start()
    {
        if (Environment.GetEnvironmentVariable(Variable) is not { } text
            || !int.TryParse(text, NumberStyles.None, CultureInfo.InvariantCulture, out int id))
        {
            return;
        }

        Process parent;
        try
        {
            parent = Process.GetProcessById(id);
        }
        catch (ArgumentException)
        {
            // Gone already, before this process could look
            Stop(id);
            return;
        }

        var watch = new Thread(() =>
        {
            while (!Exited(parent))
            {
                Thread.Sleep(1000);
            }

            Stop(id);
        })
        {
            IsBackground = true,
            Name = "Orphan guard",
        };
        watch.Start();
    }

    private static bool Exited(Process parent)
    {
        try
        {
            parent.Refresh();
            return parent.HasExited;
        }
        catch (Exception e) when (e is InvalidOperationException or Win32Exception or NotSupportedException)
        {
            // It can't be asked about any more, which is so only once it has gone
            return true;
        }
    }

    private static void Stop(int id)
    {
        Console.Error.WriteLine($"The test process (process {id}) that started this one has gone, so this one is stopped.");
        Environment.Exit(3);
    }
}
