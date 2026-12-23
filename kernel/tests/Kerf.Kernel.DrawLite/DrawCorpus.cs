// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using Kerf.Engine.Foundation;
using System.Collections.Concurrent;
using System.Text.RegularExpressions;

namespace Kerf.Kernel.DrawLite;

/// <summary>One test case of OCCT's corpus: tests/&lt;group&gt;/&lt;grid&gt;/&lt;case&gt;.</summary>
public sealed record DrawTestCase(string Group, string Grid, string Name, string Path)
{
    public string Id => $"{Group}/{Grid}/{Name}";
}

/// <summary>What a test case needs: the commands it calls that the interpreter doesn't have yet.</summary>
public sealed record DrawCaseScan(DrawTestCase Case, IReadOnlySet<string> Commands, IReadOnlySet<string> Missing)
{
    public bool IsRunnable => Missing.Count == 0;
}

/// <summary>A case run, with the status OCCT's _check_log gives its log (OK, BAD, IMPROVEMENT, SKIPPED, FAILED ...).</summary>
public sealed record DrawCaseRun(DrawTestCase Case, string Status, string Log)
{
    /// <summary>OK, or BAD (known problem): OCCT's harness counts both as passing.</summary>
    public bool Passed => Status.StartsWith("OK", StringComparison.Ordinal) || Status.StartsWith("BAD", StringComparison.Ordinal);
}

/// <summary>
/// OCCT's Draw test corpus (tests/ in the OCCT source). A case runs as group/begin, grid/begin, the case,
/// grid/end, group/end, which is how OCCT's own test harness assembles it.
/// </summary>
public sealed class DrawCorpus(string theTestsDirectory)
{
    /// <summary>
    /// Commands that procedures of OCCT's DrawResources, or of a grid's begin script, call through a variable
    /// (eval ${CommandName} ...), so a scan of their bodies can't see them.
    /// </summary>
    public static IReadOnlyDictionary<string, string[]> IndirectCalls { get; } = new Dictionary<string, string[]>(StringComparer.Ordinal)
    {
        ["checkprops"] = ["lprops", "sprops", "vprops"],
        ["checklength"] = ["length"],

        // procedures of a grid's begin script: chamfer/begin's compute_chamf runs `catch "$chamf_str"`
        ["compute_chamf"] = ["chamf"],
    };

    /// <summary>
    /// Commands a group's scripts call only in a branch on the case's data file (<c>TheFileName</c>), and the data
    /// files that don't take that branch: the mesh group's end script reads a .brep or .rle file with brestore and
    /// any other (STEP) file with <c>stepread</c> and <c>tpcompound</c>. A case whose data file matches the pattern,
    /// or that sets none, doesn't need the commands.
    /// </summary>
    public static IReadOnlyList<(string Group, string[] Commands, Regex SkippedFor)> DataFileBranches { get; } =
    [
        ("mesh", ["stepread", "tpcompound"], new Regex(@"\.(brep|rle)", RegexOptions.CultureInvariant)),
    ];

    /// <summary>
    /// Commands a group's scripts call only when the case sets a variable (unit 5R): the fillet2d group's end script
    /// runs <c>CheckTriArea</c>, which nothing in that group defines, only <c>if {[info exists rel_tol]}</c>. A case
    /// that never sets the variable doesn't need the commands.
    /// </summary>
    public static IReadOnlyList<(string Group, string[] Commands, string Variable)> VariableBranches { get; } =
    [
        ("fillet2d", ["CheckTriArea"], "rel_tol"),
        // unit 8G2: the de group's end script calls the case's own procedures around the reading only if the case
        // sets de_use_custom_scripts
        ("de", ["de_before_script", "de_after_script"], "de_use_custom_scripts"),
    ];

    /// <summary>
    /// Commands a group's scripts call only for some values of a variable the grid or the case sets (unit 5O2): the
    /// offset group's end script checks a <c>mkoffset</c> result in one branch (<c>if {$command == "mkoffset"}</c>), a
    /// <c>withintersect</c> one in another, and the solid offset of every other grid in the last, which its begin
    /// script's <c>OFFSETSHAPE</c> procedure builds. Each entry: the commands called only where the variable has one of
    /// the values (null: where it is unset or has another value than those of the group's other entries). A case
    /// whose own script calls a command still needs it.
    /// </summary>
    public static IReadOnlyList<(string Group, string Variable, string?[] Values, string[] Commands)> ValueBranches { get; } =
    [
        ("offset", "command", ["mkoffset"], ["mkoffset", "renamevar", "tolerance", "checksection", "mkplane", "whatis"]),
        ("offset", "command", ["withintersect", null], ["offsetparameter", "offsetload", "offsetperform", "vprops", "sprops", "bsection"]),
        // unit 8G1: the xcaf group's end script writes and reads the document back by the case's TypeOfFile (OCAF
        // storage for "", IGES, STEP; BRep files otherwise), and rescales it only in the mode RESCALE_ASSEMBLY
        ("xcaf", "TypeOfFile", [""], ["SaveAs", "Open"]),
        ("xcaf", "TypeOfFile", ["igs"], ["WriteIges", "ReadIges"]),
        ("xcaf", "TypeOfFile", ["stp"], ["WriteStep", "ReadStep"]),
        ("xcaf", "CompareDocumentsMode", ["RESCALE_ASSEMBLY"], ["XRescaleGeometry"]),
    ];

    /// <summary>
    /// Commands a group's end script calls through a variable it sets from the case's data file (unit 8G2): the de
    /// group's reads and writes the case's <c>filename</c> with <c>$ReadCommand</c> and <c>$WriteCommand</c>, ReadIges
    /// and WriteIges for an IGES file, ReadStep and WriteStep for another. The scan doesn't see calls through a
    /// variable: the case needs the commands its file takes.
    /// </summary>
    public static IReadOnlyList<(string Group, Regex File, string[] Commands)> DataFileCommands { get; } =
    [
        ("de", new Regex(@"\.(igs|iges)$", RegexOptions.CultureInvariant | RegexOptions.IgnoreCase), ["ReadIges", "WriteIges"]),
        ("de", new Regex(@"^(?!.*\.(igs|iges)$)", RegexOptions.CultureInvariant | RegexOptions.IgnoreCase), ["ReadStep", "WriteStep"]),
    ];

    private static readonly Regex s_theDeFileName = new(@"^\s*set\s+filename\s+(\S+)", RegexOptions.Multiline | RegexOptions.CultureInvariant);

    /// <summary>Whether the scan knows the branches of <see cref="ValueBranches"/> (unit 5O2).</summary>
    public bool KnowsValueBranches { get; init; } = true;

    private static readonly Regex s_theFileName = new(@"^\s*set\s+TheFileName\s+(\S+)", RegexOptions.Multiline | RegexOptions.CultureInvariant);

    private readonly ConcurrentDictionary<string, IReadOnlySet<string>> myProcCalls = new(StringComparer.Ordinal);

    /// <summary>
    /// Whether the scan knows the branches of <see cref="DataFileBranches"/> (unit 4L2); false counts the commands of
    /// every branch, as before.
    /// </summary>
    public bool KnowsDataFileBranches { get; init; } = true;

    public string TestsDirectory { get; } = theTestsDirectory;

    /// <summary>
    /// Whether grids whose cases live in a shared directory named by their <c>cases.list</c> (mesh, heal's split and
    /// surface-to-revolution grids, chamfer, opengl, xml) are read, as OCCT's harness reads them. Before unit 4L1 the
    /// scan skipped them; false gives that former set of cases.
    /// </summary>
    public bool ReadCaseLists { get; init; } = true;

    /// <summary>
    /// Whether a procedure the case's scripts define counts its body's commands only when something calls it (unit 5W).
    /// The bugs group's modalg grids define <c>OFFSETSHAPE</c> in their begin script, which calls phase 7's offset
    /// commands, and only a few of their cases call it. The default since phase 7's plan (open question 29); false counts
    /// every defined procedure's body, as before.
    /// </summary>
    public bool FollowsCalledProcsOnly { get; init; } = true;

    /// <summary>
    /// The directory a grid's cases are in: the grid's own, or the one the first line of its <c>cases.list</c> names
    /// relative to it (TestCommands.tcl's <c>test</c>: "check if this grid is aliased to another one"); null if the
    /// grid has a cases.list and <see cref="ReadCaseLists"/> is off.
    /// </summary>
    public string? CaseDirectory(string theGridDirectory)
    {
        string aList = Path.Combine(theGridDirectory, "cases.list");
        if (!File.Exists(aList))
        {
            return theGridDirectory;
        }

        if (!ReadCaseLists)
        {
            return null;
        }

        string? aFirst = File.ReadLines(aList).FirstOrDefault();
        return aFirst is null ? theGridDirectory : Path.GetFullPath(Path.Combine(theGridDirectory, aFirst.Trim()));
    }

    /// <summary>Whether a case is one of a grid that has a cases.list.</summary>
    public bool IsListed(DrawTestCase theCase)
        => File.Exists(Path.Combine(TestsDirectory, theCase.Group, theCase.Grid, "cases.list"));

    public IEnumerable<DrawTestCase> Cases()
    {
        foreach (string aGroup in Directory.EnumerateDirectories(TestsDirectory).Order(StringComparer.Ordinal))
        {
            foreach (string aGrid in Directory.EnumerateDirectories(aGroup).Order(StringComparer.Ordinal))
            {
                if (CaseDirectory(aGrid) is not { } aCaseDirectory || !Directory.Exists(aCaseDirectory))
                {
                    continue;
                }

                foreach (string aCase in Directory.EnumerateFiles(aCaseDirectory).Order(StringComparer.Ordinal))
                {
                    string aName = Path.GetFileName(aCase);
                    if (aName is "begin" or "end" or "parse.rules" or "cases.list" || aName.Contains('.'))
                    {
                        continue;
                    }

                    yield return new DrawTestCase(Path.GetFileName(aGroup), Path.GetFileName(aGrid), aName, aCase);
                }
            }
        }
    }

    /// <summary>The whole script of a case, with its group's and grid's begin and end scripts around it.</summary>
    public string Script(DrawTestCase theCase)
    {
        string aGroupDir = Path.Combine(TestsDirectory, theCase.Group);
        string aGridDir = Path.Combine(aGroupDir, theCase.Grid);
        return string.Join('\n',
                           ReadIfExists(Path.Combine(aGroupDir, "begin")),
                           ReadIfExists(Path.Combine(aGridDir, "begin")),
                           File.ReadAllText(theCase.Path),
                           ReadIfExists(Path.Combine(aGridDir, "end")),
                           ReadIfExists(Path.Combine(aGroupDir, "end")));
    }

    /// <summary>
    /// Runs a case as OCCT's harness (_run_test in TestCommands.tcl) does: it sets casename, groupname, gridname,
    /// dirname, imagedir and test_image, then sources group/begin, grid/begin, the case, grid/end and group/end.
    /// An error stops the run and is thrown. The interpreter should have loaded the DrawResources.
    /// </summary>
    public void Run(DrawTestCase theCase, DrawInterpreter theInterpreter, string? theImageDirectory = null)
    {
        string aTests = TclFileSystem.Slashes(TestsDirectory);
        string aGroupDir = $"{aTests}/{theCase.Group}";
        string aGridDir = $"{aGroupDir}/{theCase.Grid}";
        var aScript = new System.Text.StringBuilder();
        aScript.Append($"set casename {TclList.Quote(theCase.Name)}\n")
               .Append($"set groupname {TclList.Quote(theCase.Group)}\n")
               .Append($"set gridname {TclList.Quote(theCase.Grid)}\n")
               .Append($"set dirname {TclList.Quote(aTests)}\n")
               .Append($"set imagedir {TclList.Quote(theImageDirectory ?? TclFileSystem.Slashes(Path.GetTempPath()).TrimEnd('/'))}\n")
               .Append($"set test_image {TclList.Quote(theCase.Name)}\n");
        foreach (string aFile in new[] { $"{aGroupDir}/begin", $"{aGridDir}/begin", TclFileSystem.Slashes(theCase.Path), $"{aGridDir}/end", $"{aGroupDir}/end" })
        {
            if (File.Exists(aFile))
            {
                aScript.Append($"source -encoding utf-8 {TclList.Quote(aFile)}\n");
            }
        }

        theInterpreter.Eval(aScript.ToString());
    }

    // characters, far more than the cases that read the heap print
    private const int MeasuredLogCapacity = 1 << 22;

    /// <summary>
    /// What every case's time limit is multiplied by: <c>KERF_CORPUS_TIME_SCALE</c>, which tools/coverage.ps1 sets
    /// because instrumented code runs slower (decision 1669), or 1 when it's unset. Above 1 the <c>bug24157</c> cases'
    /// own performance check is passed over too.
    /// </summary>
    public double TimeScale { get; init; } = TimeScaleFrom(Environment.GetEnvironmentVariable(TimeScaleVariable));

    /// <summary>The environment variable behind <see cref="TimeScale"/>.</summary>
    public const string TimeScaleVariable = "KERF_CORPUS_TIME_SCALE";

    /// <summary>
    /// The scale a value of <see cref="TimeScaleVariable"/> asks for. A value that isn't a positive number is refused:
    /// a mistyped scale mustn't quietly change the limits.
    /// </summary>
    public static double TimeScaleFrom(string? theValue)
        => string.IsNullOrEmpty(theValue) ? 1.0
           : double.TryParse(theValue, System.Globalization.NumberStyles.Float, System.Globalization.CultureInfo.InvariantCulture, out double aScale)
             && aScale > 0 && double.IsFinite(aScale) ? aScale
           : throw new InvalidOperationException($"{TimeScaleVariable} must be a positive number, not \"{theValue}\"");

    /// <summary>
    /// A log with the time check of the <c>bug24157</c> scripts passed over, when the time limits are scaled: each script
    /// compares bbuild's own time with a fixed figure (<c>if { $tps_time > $check_time } { puts "Error: low performance" }</c>),
    /// which says nothing about an instrumented run. Only that line goes, so any other error in the log still fails the case.
    /// </summary>
    private string WithoutScaledPerformanceCheck(DrawTestCase theCase, string theLog)
        => TimeScale > 1 && theCase.Name.StartsWith("bug24157", StringComparison.Ordinal)
           ? theLog.Replace("Error: low performance", $"Passed over at time scale {TimeScale.ToString(System.Globalization.CultureInfo.InvariantCulture)}: bbuild's own time check", StringComparison.Ordinal)
           : theLog;

    /// <summary>
    /// Runs a case in a new interpreter with the DrawResources loaded, as OCCT's harness does (an error ends the
    /// script with "Tcl Exception: ..." in the log), then judges its log with the harness's own <c>_check_log</c>
    /// (TestCommands.tcl: parse.rules, TODO and REQUIRED statements, "TEST COMPLETED"). The status is _check_log's:
    /// OK, BAD (known problem), IMPROVEMENT, SKIPPED or FAILED, with its reason.
    /// </summary>
    /// <param name="theCase">The case.</param>
    /// <param name="theResourcesDirectory">OCCT's resources/DrawResources.</param>
    /// <param name="theDataPath">CSF_TestDataPath: directories of data files, separated by the platform's path separator (';' on Windows, ':' elsewhere), as OCCT's _path_separator splits them.</param>
    /// <param name="theTimeLimit">The time after which the case stops ("Process killed by elapsed limit"), multiplied by <see cref="TimeScale"/>.</param>
    /// <param name="theSetup">Runs on the interpreter before the case (to remove commands, for one).</param>
    /// <param name="theObserve">Runs on the interpreter before the case, as <paramref name="theSetup"/> does, to observe it
    /// without changing it (the assurance audit's <see cref="DrawInterpreter.ShapeBound"/>, decision 99301): unlike a setup, it
    /// leaves a case that reads the process's memory to its own process, where it isn't called.</param>
    public DrawCaseRun RunAndCheck(DrawTestCase theCase, string theResourcesDirectory, string? theDataPath, TimeSpan theTimeLimit,
                                   Action<DrawInterpreter>? theSetup = null, Action<DrawInterpreter>? theObserve = null)
    {
        if (theSetup is null && DrawCaseProcess.Own == DrawCaseProcess.Reading.None
            && DrawCaseProcess.ReadingOf(File.ReadAllText(theCase.Path)) is var aReading and not DrawCaseProcess.Reading.None)
        {
            return DrawCaseProcess.Run(this, theCase, aReading, theResourcesDirectory, theDataPath, theTimeLimit);
        }

        // with room for all a case prints where the heap is read: a log that grows would be the case's own growth
        var aLog = new StringWriter(new System.Text.StringBuilder(DrawCaseProcess.Own == DrawCaseProcess.Reading.Heap ? MeasuredLogCapacity : 16)) { NewLine = "\n" };
        var anInterpreter = new DrawInterpreter(aLog);
        anInterpreter.LoadDrawResources(theResourcesDirectory);
        if (theDataPath is not null)
        {
            anInterpreter.SetVariable("env(CSF_TestDataPath)", theDataPath);
        }

        // the environment DRAWEXE has: OCCT's root (the parent of tests/), its resources and data
        string aRoot = TclFileSystem.Slashes(Path.GetDirectoryName(Path.GetFullPath(TestsDirectory).TrimEnd('\\', '/'))!);
        anInterpreter.SetVariable("env(CASROOT)", aRoot);
        anInterpreter.SetVariable("env(CSF_OCCTResourcePath)", aRoot + "/resources");
        anInterpreter.SetVariable("env(CSF_OCCTDataPath)", aRoot + "/data");
        // STEP's resource directory (adm/templates/env.bat: CSF_STEPDefaults), which the de grid's scripts read and change
        anInterpreter.SetVariable("env(CSF_STEPDefaults)", aRoot + "/resources/XSTEPResource");

        // an empty, writable image directory, as the harness makes for each case: in the overlay, as every write
        string anImages = TclFileSystem.Slashes(Path.Combine(Path.GetTempPath(), "drawlite-images", theCase.Group, theCase.Grid, theCase.Name));
        anInterpreter.Files.MakeDirectory(anImages);
        // _run_test logs the commands and their results (dlog on)
        anInterpreter.DoLog = true;
        theSetup?.Invoke(anInterpreter);
        theObserve?.Invoke(anInterpreter);
        anInterpreter.Deadline = DateTime.UtcNow + theTimeLimit * TimeScale;
        try
        {
            if (DrawCaseProcess.Own == DrawCaseProcess.Reading.Heap)
            {
                // a first reading stands kilobytes above the next whatever comes between them, which would count as
                // the script's own trend (decision 1699)
                anInterpreter.Eval("meminfo h");
            }

            Run(theCase, anInterpreter, anImages);
        }
        catch (DrawException anError)
        {
            aLog.WriteLine("Tcl Exception: " + anError.Reason);
        }
        catch (DrawTimeoutException)
        {
            aLog.WriteLine("Process killed by elapsed limit");
        }
        catch (Exception anError) when (anError is not OutOfMemoryException)
        {
            // an exception from the port that a command didn't turn into a Tcl error
            aLog.WriteLine("Tcl Exception: " + global::Kerf.Engine.Foundation.OcctTypeNames.Of(Refusal.Unwrapped(anError).GetType()) + ": " + Refusal.Unwrapped(anError).Message);
        }
        // OCCT's harness runs each case in a fresh DRAWEXE process: the settings a case's commands make (mpparallel,
        // mpsetdefaultname…) stay in its interpreter's context (unit 10I), so none carries over to the next case

        string aText = WithoutScaledPerformanceCheck(theCase, aLog.ToString());
        var aChecker = new DrawInterpreter();
        aChecker.LoadDrawResources(theResourcesDirectory);
        aChecker.SetVariable("log", aText);
        string aStatus;
        try
        {
            aChecker.Eval($"_check_log {TclList.Quote(TclFileSystem.Slashes(TestsDirectory))} {TclList.Quote(theCase.Group)} "
                          + $"{TclList.Quote(theCase.Grid)} {TclList.Quote(theCase.Name)} 0 $log summary html_log");
            string aSummary = aChecker.Eval("set summary");
            int aColon = aSummary.IndexOf(": ", StringComparison.Ordinal);
            aStatus = aColon >= 0 ? aSummary[(aColon + 2)..].Trim() : aSummary;
        }
        catch (DrawException anError)
        {
            aStatus = "FAILED (_check_log: " + anError.Reason + ")";
        }

        // An intended difference also covers a case whose script expects OCCT's problem (a TODO) that the port no longer has
        if ((aStatus.StartsWith("FAILED", StringComparison.Ordinal) || aStatus.StartsWith("IMPROVEMENT", StringComparison.Ordinal))
            && IntendedDifferences.TryGetValue(theCase.Id, out var anIntended)
            && anIntended.IsPortsBehaviour(aText))
        {
            aStatus = "OK (intended difference: " + anIntended.Reason + ")";
        }
        else if (aStatus.StartsWith("FAILED", StringComparison.Ordinal) && HonestToleranceCaseSet.Contains(theCase.Id) && HasOnlyToleranceDifferences(aText))
        {
            // Decision 98101: the tolerances the read states differ from the reference's, and nothing else does; a case
            // whose script expected OCCT's problem stays BAD
            aStatus = (HasExpectedProblem(aText) ? "BAD (known problem; " : "OK (") + "tolerances only: the healing states its curves by their measure on every knot span (decision 98101))";
        }
        else if (aStatus.StartsWith("FAILED", StringComparison.Ordinal) && KnownDifferences.TryGetValue(theCase.Id, out var aKnown)
                 && aText.Contains(aKnown.Figure, StringComparison.Ordinal))
        {
            aStatus = "BAD (known difference: " + aKnown.Reason + ")";
        }

        return new DrawCaseRun(theCase, aStatus, aText);
    }

    /// <summary>
    /// The cases a deliberate change moves from one wrong answer, or none, to another, not yet judged (decision 1980): BAD,
    /// with the reason, while the log shows the figure, so that any further change shows.
    /// </summary>
    public static readonly IReadOnlyDictionary<string, (string Reason, string Figure)> KnownDifferences =
        new Dictionary<string, (string, string)>(StringComparer.Ordinal)
        {
            // OCCT can't build it (TODO OCC23748); the finer polyline does, shorter than the script's figure
            ["offset/wire_unclosed_outside_0_075/A1"] = ("built where OCCT fails (TODO OCC23748), 10.60 for the script's 11.69 (decision 1980)",
                                                         "The length of result shape is 10.6026, expected 11.6898"),
            // OCCT's known big tolerance (its TODO OCC23068) is still there, with the counts of the other cuts
            ["offset/wire_closed_outside_0_075/D2"] = ("OCCT's big tolerance (TODO OCC23068), and 27 edges for the script's 23 (decision 2423)",
                                                       "must contain 23 edges instead of 27"),
            // Each offset came nearer the wire than its distance, by more than 2%, and was a success; it is refused now
            // (decisions 2279, 2281). The first, second and fourth are OCCT's known problems (a face on the result is
            // faulty); bug6768 passed OCCT's script, which checks a length and counts
            ["offset/wire_closed_inside_0_005/B7"] = ("refused: the offset came within 0.10 of the wire for 0.93 (OCCT's TODO OCC23068; decision 2279)",
                                                      " Error: Offset is not done."),
            ["offset/wire_unclosed_outside_0_025/B4"] = ("refused: the offset came within 2.35 of the wire for 11.24 (OCCT's TODO OCC31005; decision 2279)",
                                                         " Error: Offset is not done."),
            ["bugs/modalg_6/bug6768"] = ("refused: the third wire's offset came within 0.003 of the wire for 1 (decision 2279)",
                                         " Error: Offset is not done."),
            ["offset/wire_unclosed_outside_0_075/A9"] = ("refused: the offset came within 2,299 of the wire for 2,357, and a part of it was missing (OCCT's TODO OCC23748; decision 2281)",
                                                         " Error: Offset is not done."),
            // Decision 2279's check refused this offset (it came within 10.08 of the wire for 11.24); cut at the inflections
            // of decision 2423 it is at its distance but crosses itself, 770.057 long for the script's 738.873, and is
            // refused for that (decision 2422)
            ["offset/wire_unclosed_outside_0_025/B3"] = ("refused: the offset crosses itself (decisions 2422, 2423)",
                                                         " offset.crosses-itself: The offset in the plane crosses itself, at (-30.8236, 17.7821, 100)."),
            // The offset of 60 B-spline edges by 10 doubled back on itself by 0.35 and then left a gap of 0.19, 9.965 from the
            // wire at the nearest: 9027.49 long for the 9026.61 of the wire and a turn, and within the script's figure (9026.65)
            // by its tolerance. Refused now, for the gap (decision 83307)
            ["bugs/modalg_1/buc60782_1"] = ("refused: the offset doubled back on itself and had a gap of 0.19",
                                            " offset.incomplete: The offset in the plane has a gap of 0.19 between two of its sides"),
            // A neck 2 wide offset inwards by 1 closes on its middle line, and OCCT's wire runs up it 5 and down it 2.5, the rest
            // a gap its corner's tolerance covers; the script holds that length and those counts. Refused now (decision 83307)
            ["bugs/modalg_5/bug25298_09"] = ("refused: the neck closes on itself, and OCCT's wire has a gap of 2.5 there",
                                             " offset.incomplete: The offset in the plane has a gap of 2.5 between two of its sides"),
            // The offset crossed itself, OCCT's known problem (TODO OCC23068, a face on the result faulty), and was a success;
            // it is refused now, the log saying where it crosses (decision 2422). The three of wire_closed_outside's C6
            // that did too are right, cut at the inflections of decision 2423
            // Decision 98101 (lane SFX2; judged a known difference of this path only by the review of SFX).
            // trj4_s1-ai-214's first read in the DrawLite document session, with the healing's honest statement, comes out
            // of the healing as 10 solids of 108 faces for the reference's 8 of 104 (its checks, volume, area and centroid
            // the reference's; the round trip reads 8 of 104); with OCCT's statement it is the reference's. Step.Read, the
            // read users make, gives 8 solids of 104 faces with either statement, the same shapes
            ["de/step_1/E6"] = ("10 solids, 108 faces for the reference's 8, 104 on the DrawLite session's first read only (Step.Read gives 8, 104); volume, area and checks the reference's (decision 98101)",
                                "Current data   - NBSHAPES    : Solid    = 10  ( 8 )  Shell    = 10  ( 8 )  Face     = 108  ( 104 )"),
            // trj7_b1-ec-214: the faces whose curves the healing's projection fitted past the surface's range (6.6e6 off)
            // are left with those edges not SameParameter and check faulty (2 wires and 3 faces), where the reference states
            // them valid at OCCT's 23-point figures; and the first read with the honest statement has upstream's newer face
            // count, 414 (decision 98101). trj8_b1-ec-214 checks valid since the reader's CheckPCurve no longer takes a
            // straying projection, its tolerance read as about 1e-7, over a curve merely loose (decision 98103; it had 2
            // faces faulty before): only its first read's 414 faces for the reference's 415 remain
            ["de/step_2/T9"] = ("faces with the healing's straying curves faulty, 414 faces (decision 98101)",
                                "Current data   - CHECKSHAPE  : Wires    = 2  ( 2 )  Faces    = 3  ( 3 )"),
            // OCCT's TODO expects faulty shapes 1 to 2 of DT_ToBspl's result of rrr.rle (a shell not closed); the port also
            // finds faulty 3 and 4, a face and its seam edge left not SameParameter. The converted surface isn't periodic
            // (u in [0, 2π]) and the seam's second curve on it lies at u = 4π, where the surface's extension is 832.7 from the
            // edge along its whole length (the first curve 10, the 3D line shifted by 10 along v): past ten times the
            // edge's 20 and 1, the stray bound leaves it not SameParameter rather than state 832.7 (decision 98101; with the
            // bound off it is stated at 832.68 and the two shapes aren't reported)
            ["heal/surface_to_bspline/F2"] = ("the seam's second curve, at u = 4π of a surface not periodic, 832.7 off the edge: left not SameParameter, two more faulty shapes (decision 98101)",
                                              "Shape faulty_4  on shape faulty_3 :"),
            ["de/step_2/U8"] = ("414 faces for the reference's 415 on the first read, every face valid (decisions 98101, 98103)",
                                "Current data   - NBSHAPES    : Solid    = 1  ( 1 )  Shell    = 1  ( 1 )  Face     = 414  ( 414 )"),
            // Lane KMU: OCCT's TODO expects faulty shapes 1 to 10 of mkplane's face on the offset wire: eight are its edges,
            // stated 1e-7 where they lie 3.9e-7 off the plane FindSurface fitted. The face now states them at their measure
            // (BRepLib_MakeFace on a found plane), so only the face's own faults (unorientable, a subshape badly oriented: the
            // offset crosses itself) are reported
            ["offset/wire_closed_outside_0_075/H3"] = ("faulty 1 to 2 for OCCT's 1 to 10: the face on the offset wire states its edges at their distance from the plane found",
                                                       "Faulty shapes in variables faulty_1 to faulty_2"),
            ["offset/wire_unclosed_outside_0_025/A9"] = ("refused: the offset crosses itself (OCCT's TODO OCC23068; decision 2422)",
                                                         " offset.crosses-itself: The offset in the plane crosses itself, at (11289.3, 4531.8, -19500)."),
        };

    // Before IntendedDifferences, which reads them as it's initialised
    private static readonly string[] FinerOffsetPolylineCases =
    [
        "offset/wire_closed_inside_0_025/D2", "offset/wire_closed_inside_0_075/C5", "offset/wire_closed_inside_0_075/C6",
        "offset/wire_closed_inside_0_075/C8",
        "offset/wire_closed_outside_0_005/I8", "offset/wire_closed_outside_0_075/A4", "offset/wire_closed_outside_0_075/A5",
        "offset/wire_unclosed_outside_0_005/B6", "offset/wire_unclosed_outside_0_025/A2", "offset/wire_unclosed_outside_0_025/A3",
        "offset/wire_unclosed_outside_0_025/B2", "offset/wire_unclosed_outside_0_025/B6",
        "offset/wire_unclosed_outside_0_025/C4", "offset/wire_unclosed_outside_0_075/A2", "offset/wire_unclosed_outside_0_075/A3",
        "offset/wire_unclosed_outside_0_075/B1", "offset/wire_unclosed_outside_0_075/B2", "offset/wire_unclosed_outside_0_075/B3",
        "offset/wire_unclosed_outside_0_075/B4", "offset/wire_unclosed_outside_0_075/B5", "offset/wire_unclosed_outside_0_075/B6",
        "offset/wire_unclosed_outside_0_075/C4", "bugs/modalg_4/bug7668",
    ];

    // Before HonestToleranceCaseSet: the de group's STEP cases whose one difference from OCCT's reference is the tolerance
    // the read states (decision 98101): the healing states the curves it keeps by their distance measured on every knot
    // span where OCCT's reference holds ShapeAnalysis's 23-point figures, so the largest and average tolerances move (most
    // up: trj3_s1-id-203's 0.1153 for the reference's 0.000266); the shapes, their checks and properties are the
    // reference's. With OCCT's statement (NativeSameParameterStatement) they read as the reference's
    private static readonly string[] HonestToleranceCases =
    [
        "de/step_1/A7", "de/step_1/A8", "de/step_1/B6", "de/step_1/C5", "de/step_1/C7", "de/step_1/C9", "de/step_1/D9",
        "de/step_1/E1", "de/step_1/E2", "de/step_1/F2", "de/step_1/G4", "de/step_1/G5", "de/step_1/G8", "de/step_1/G9",
        "de/step_1/K5", "de/step_1/P8", "de/step_1/S3", "de/step_1/T4", "de/step_1/T6", "de/step_1/U1", "de/step_1/U7",
        "de/step_1/U8", "de/step_1/U9", "de/step_1/V1", "de/step_1/V2", "de/step_1/V3", "de/step_1/V4", "de/step_1/V5",
        "de/step_1/V6", "de/step_1/V8", "de/step_1/V9", "de/step_1/W1", "de/step_1/W2", "de/step_1/W3", "de/step_1/W5",
        "de/step_1/W6", "de/step_1/W7", "de/step_1/W8", "de/step_1/W9", "de/step_1/X2", "de/step_1/X3", "de/step_1/X4",
        "de/step_1/X5", "de/step_1/X6", "de/step_1/X8", "de/step_1/X9", "de/step_1/Y1", "de/step_1/Y5", "de/step_1/Y6",
        "de/step_1/Y7", "de/step_1/Y8", "de/step_1/Z4", "de/step_1/Z6", "de/step_1/Z7", "de/step_1/Z9", "de/step_1/ZA3",
        "de/step_1/ZH1", "de/step_1/ZL1", "de/step_1/ZN3", "de/step_1/ZP9", "de/step_1/ZR2", "de/step_1/ZS6",
        "de/step_1/ZS9", "de/step_1/ZT1", "de/step_1/ZU2", "de/step_1/ZV1", "de/step_1/ZV9", "de/step_1/ZW2",
        "de/step_1/ZX5", "de/step_2/C8", "de/step_2/E6", "de/step_2/N2", "de/step_2/N3", "de/step_2/Q2", "de/step_2/R7",
        "de/step_2/S9", "de/step_2/T4", "de/step_2/T5", "de/step_2/U4", "de/step_2/U5", "de/step_2/V2", "de/step_3/D7",
        "de/step_4/E4", "de/step_4/E9",
    ];

    // Before IntendedDifferences: the 2D offset's cases whose counts the inflections of decision 2423 change
    private static readonly string[] InflectionCases =
    [
        "offset/wire_closed_inside_0_005/A5", "offset/wire_closed_inside_0_005/B2",
        "offset/wire_closed_inside_0_005/C7", "offset/wire_closed_inside_0_005/D2",
        "offset/wire_closed_inside_0_005/E4", "offset/wire_closed_inside_0_005/E9",
        "offset/wire_closed_inside_0_005/G4", "offset/wire_closed_inside_0_025/B2",
        "offset/wire_closed_inside_0_025/C7", "offset/wire_closed_inside_0_025/E4",
        "offset/wire_closed_inside_0_025/E9", "offset/wire_closed_inside_0_075/B2",
        "offset/wire_closed_inside_0_075/D2", "offset/wire_closed_inside_0_075/E4",
        "offset/wire_closed_inside_0_075/E9", "offset/wire_closed_outside_0_005/A4",
        "offset/wire_closed_outside_0_005/A5", "offset/wire_closed_outside_0_005/B2",
        "offset/wire_closed_outside_0_005/C6", "offset/wire_closed_outside_0_005/C7",
        "offset/wire_closed_outside_0_005/D2", "offset/wire_closed_outside_0_005/E4",
        "offset/wire_closed_outside_0_005/E9", "offset/wire_closed_outside_0_025/A4",
        "offset/wire_closed_outside_0_025/A5", "offset/wire_closed_outside_0_025/B2",
        "offset/wire_closed_outside_0_025/C7", "offset/wire_closed_outside_0_025/D2",
        "offset/wire_closed_outside_0_025/E4", "offset/wire_closed_outside_0_025/E9",
        "offset/wire_closed_outside_0_075/B2", "offset/wire_closed_outside_0_075/C7",
        "offset/wire_closed_outside_0_075/E4",
        "offset/wire_closed_outside_0_075/E9", "offset/wire_unclosed_outside_0_005/A9",
        "offset/wire_unclosed_outside_0_005/B3", "offset/wire_unclosed_outside_0_005/B4"
    ];

    private static readonly Regex OffsetCountError =
        new(@"^Error : (The resulting shape is WRONG because it must contain \d+ (vertexes|edges) instead of \d+"
            + @"| is WRONG because number of (VERTEX|EDGE|SHAPE) entities in shape ""[^""]*"" is \d+)$", RegexOptions.CultureInvariant);

    // bug32332's scripts: the only error is the result's tolerance past the script's 2e-7, the shape checking valid
    private static bool IsOnlyBadTolerance(string theLog)
        => theLog.Contains("Error: bad tolerance of result", StringComparison.Ordinal)
           && theLog.Split('\n').Count(l => l.Contains("Error", StringComparison.Ordinal)) == 1
           && !theLog.Contains("Faulty", StringComparison.Ordinal) && !theLog.Contains("Tcl Exception", StringComparison.Ordinal);

    /// <summary>
    /// The cases whose OCCT reference a deliberate fix changes (phase10-plan.md 3.3): OCCT's check fails on the port's
    /// log, which shows the corrected behaviour instead; such a case is OK, with the reason.
    /// </summary>
    public static readonly IReadOnlyDictionary<string, (string Reason, Func<string, bool> IsPortsBehaviour)> IntendedDifferences =
        WithInflections(WithFinerOffsetPolylines(WithMassReferences(new Dictionary<string, (string, Func<string, bool>)>(StringComparer.Ordinal)
        {
            // OCCT's script requires tuyau's "cannot make a surface": GeomFill_Pipe gave up between two sections on a
            // path the corrected Frenet trihedron corrects; the pipe is built, and tuyau reports its accuracy
            // (occt-issues.md, unit 5L2's GeomFill_Pipe::Init row; Kerf decision 1436)
            ["bugs/modalg_7/bug31361"] = ("GeomFill_Pipe between two sections builds (decision 1436)",
                                          theLog => theLog.Contains("Accuracy of approximation = ", StringComparison.Ordinal)
                                                    && !theLog.Contains("Tcl Exception", StringComparison.Ordinal)),
            // Decision 94001 (lane EFU, the owner's ruling: wrong must be loud before parity with a wrong native answer)

            // OCCT's script expects its own wrong fuse under its TODO: a knurl and a piece of its mirror, 32.84 of the union's
            // 54.04 (measured apart from any Boolean), its solid builder having dropped a piece's faces; the port's engine
            // now refuses it, so the result is never made
            ["bugs/modalg_7/bug25983_1"] = ("the fuse refuses where OCCT's (its TODO OCC25983) lost a piece: its solid builder dropped faces outside the solids it built",
                                            theLog => theLog.Contains("bfuse result Knurling Clone", StringComparison.Ordinal)
                                                      && theLog.Contains("Error: Building Fused solid has failed", StringComparison.Ordinal)),
            // OCCT's script expects tan1_2, a second copy of the one solution (20, 0) radius 10: GccAna_Circ2d3Tan now
            // drops duplicate solutions (occt-issues.md, unit 5K1's GccAna_Circ2d3Tan rows; Kerf decision 1551)
            ["geometry/circ2d3Tan/CircleCirclePoint_13"] = ("GccAna_Circ2d3Tan gives each solution once (decision 1551)",
                                                            theLog => theLog.Contains("The length tan1_1 is 62.83185307179", StringComparison.Ordinal)
                                                                      && !theLog.Contains("circle: tan1_2", StringComparison.Ordinal)),
            // OCCT's script expects tan1_3, a second copy of tan1_2 (30, 40) radius 60, besides tan1_1, the second argument
            // itself (decision 1551)
            ["geometry/circ2d3Tan/CircleCirclePoint_14"] = ("GccAna_Circ2d3Tan gives each solution once (decision 1551)",
                                                            theLog => theLog.Contains("is equal to the second argument", StringComparison.Ordinal)
                                                                      && theLog.Contains("The length tan1_2 is 376.991118543385", StringComparison.Ordinal)
                                                                      && !theLog.Contains("circle: tan1_3", StringComparison.Ordinal)),
            // OCCT's script holds the figures of OCCT's own result, which crosses itself (its TODO OCC24255) and comes
            // within 5.96 of the wire it's 9.73 from: the finer polyline's medial axis now ends (decision 2265), and its
            // offset is valid, shorter and of 18 edges. The length and the counts are the only errors, and nothing is faulty
            // (the script's own TODO line has the word)
            ["offset/wire_closed_inside_0_025/G4"] = ("the offset is right where OCCT's crosses itself (TODO OCC24255): 281.771 and 18 edges for the script's 291.991 and 20 (decision 2265)",
                                                      theLog =>
                                                      {
                                                          string[] anErrors = [.. theLog.Split('\n').Select(l => l.Trim()).Where(l => l.StartsWith("Error", StringComparison.Ordinal))];
                                                          return anErrors.Length == 3 && anErrors.Count(l => OffsetCountError.IsMatch(l)) == 2
                                                                 && anErrors.Contains("Error : The length of result shape is 281.771, expected 291.991")
                                                                 && theLog.Contains("This shape seems to be valid", StringComparison.Ordinal)
                                                                 && !theLog.Split('\n').Any(l => l.StartsWith("Faulty", StringComparison.Ordinal))
                                                                 && !theLog.Contains("has self-intersection", StringComparison.Ordinal);
                                                      }),
            // OCCT can't build it (its TODO OCC23748) and its script's figures, 428.734 in two wires, are longer than the
            // wire offset inwards: the medial axis now ends (decision 2265), and the offset is one valid wire, 29.18 from
            // the wire all along and all of it there. The length and the three counts are the only errors
            ["offset/wire_closed_inside_0_075/G4"] = ("built, and right, where OCCT fails (TODO OCC23748): 125.03 in one wire of 15 edges for the script's 428.734 in two of 18 (decision 2265)",
                                                      theLog =>
                                                      {
                                                          string[] anErrors = [.. theLog.Split('\n').Select(l => l.Trim()).Where(l => l.StartsWith("Error", StringComparison.Ordinal))];
                                                          return anErrors.Length == 4 && anErrors.Count(l => OffsetCountError.IsMatch(l)) == 2
                                                                 && anErrors.Contains("Error : The length of result shape is 125.03, expected 428.734")
                                                                 && anErrors.Contains("Error : The resulting shape is WRONG because it must contain 2 wires instead of 1")
                                                                 && theLog.Contains("This shape seems to be valid", StringComparison.Ordinal)
                                                                 && !theLog.Split('\n').Any(l => l.StartsWith("Faulty", StringComparison.Ordinal))
                                                                 && !theLog.Contains("has self-intersection", StringComparison.Ordinal);
                                                      }),
            // OCCT's offset crossed itself, its faces faulty (its TODO OCC23068), as the port's did until decision 2422
            // refused it: cut at the inflections of decision 2423 it is valid and passes the script, so the TODO isn't met
            ["offset/wire_closed_outside_0_025/C6"] = ("right where OCCT's crosses itself (TODO OCC23068): the script passes (decision 2423)", PassesItsScript),
            ["offset/wire_closed_outside_0_075/C6"] = ("right where OCCT's crosses itself (TODO OCC23068): the script passes (decision 2423)", PassesItsScript),
            // OCCT's script holds the volume of the shape restored, 2.80312e7: OCCT's offsetshape, "performed successfully",
            // returned the solid unchanged (9 faces), as the port's did while the arc join's pipes were fitted to 1e-4. Fitted
            // to the offset's tolerance (the shape's own 1.73e-6, lane TOL's pipe fit) the thick solid is built: 20 faces,
            // valid, 2.12816e6, all of it inside the solid (their common is the same volume; the solid less it 2.59031e7,
            // the two adding to the solid's), between 5 times the cavity's area and 5 times the outer faces' (437,095
            // less the removed face's 140,165: 2.185e6). Only the volume differs, and nothing is faulty
            ["offset/shape/A1"] = ("the thick solid is built where OCCT's offsetshape returned the solid unchanged: the script's 2.80312e7 is the solid's own volume, the 5 mm wall 2.12816e6",
                                   theLog =>
                                   {
                                       string[] anErrors = [.. theLog.Split('\n').Select(l => l.Trim()).Where(l => l.StartsWith("Error", StringComparison.Ordinal))];
                                       return anErrors.Length == 1 && anErrors[0] == "Error : The volume of result shape is 2.12816e+06, expected 2.80312e+07"
                                              && theLog.Contains("This shape seems to be valid", StringComparison.Ordinal)
                                              && !theLog.Split('\n').Any(l => l.StartsWith("Faulty", StringComparison.Ordinal));
                                   }),
            // OCCT 8.0.1 returned an inward offset with a wire that stops at a vertex with one edge, marked closed (its TODOs
            // OCC23068 and OCC23748), as the port did, a success through the public offset: since upstream's 8f817f5da5 such
            // a wire is left open, so the offset isn't done, and upstream's scripts expect just that (decision 2442)
            ["offset/wire_closed_inside_0_025/B4"] = ("upstream's newer reference (8f817f5da5): the offset isn't done, where OCCT's had a wire left open and marked closed (TODO OCC23068; decision 2442)",
                                                      IsOnlyNotDone),
            ["offset/wire_closed_inside_0_075/B4"] = ("upstream's newer reference (8f817f5da5): the offset isn't done, where OCCT's had a wire left open and marked closed (TODO OCC23748; decision 2442)",
                                                      IsOnlyNotDone),
            // Upstream's ec0167b409 updated these two scripts' references to what its converged hint and its line through a
            // pole read from the file, one face fewer (decisions 2424, 2425): the port reads upstream's newer figures
            ["de/step_2/T9"] = ("upstream's newer reference (ec0167b409): 415 faces (414) for 8.0.1's 416 (415) (decisions 2424, 2425)",
                                theLog => HasOnlyShapeCountDifferences(theLog, "Face     = 415  ( 414 )")),
            ["de/step_2/U8"] = ("upstream's newer reference (ec0167b409): 414 faces (414) for 8.0.1's 415 (415) (decisions 2424, 2425)",
                                theLog => HasOnlyShapeCountDifferences(theLog, "Face     = 414  ( 414 )")),
            // The point/surface extrema's nearer feet (lane EXT, fix/extps-far-feet): the read's healing projects onto nearer
            // points and corrects 10 intersecting edges where native corrected 12. The tolerances move both ways: the first
            // read's largest 0.1242 for the reference's 0.1187, the round trip's 0.0911 for 0.1186, the averages lower
            // (0.00241 for 0.00271, 0.01148 for 0.01158); the shape's checks are the reference's. Pinned to the figures
            ["de/step_2/S9"] = ("the extrema's nearer feet (fix/extps-far-feet): tolerances 0.1242 (0.0911) for the reference's 0.1187 (0.1186), averages lower",
                                theLog => HasOnlyToleranceDifference(theLog, "MaxTol   =   0.1242372858  (  0.09114413444 )  AvgTol   =  0.002407452965  (   0.01148424799 )")),
            // OCCT's script holds 7.05e-7, the distance between the two shapes' nearest vertices' points: OCCT's edge-edge
            // extrema don't return a range's ends, which it leaves to the vertex pairs. Kerf's search, credited with the
            // bound it proves (decisions 2852 to 2857), finds the pair on the two edges' own circles at their range ends,
            // 1.51e-10 apart (each point on its curve to rounding), the true least distance; both are far under the
            // vertices' tolerances (up to 1.07e-5). Recorded at the 0.10.0 release (decision 2997)
            ["bugs/modalg_8/bug33173"] = ("the edges' own nearest points, 1.51e-10 apart, where OCCT's script holds its vertices' 7.05e-7 (decisions 2852 to 2857)",
                                          theLog => theLog.Contains("Error: MinDist = 7.049107166484117e-07 is not equal to expected 1.5099589783935092e-10", StringComparison.Ordinal)
                                                    && !theLog.Contains("Tcl Exception", StringComparison.Ordinal)),
            // OCCT's script checks that fixshape leaves its input's largest tolerance, 1.05e-7: the healing fixes the edges
            // in place, as DRAWEXE's does, and now states by its measure on every knot span an edge whose curves
            // ShapeAnalysis's 23 points find within 1.05e-7, so the input's largest tolerance reads 4.64e-4 after it
            // (decision 98101)
            ["bugs/heal/bug24658"] = ("the healing states an edge by its measure, 4.64e-4, where OCCT's 23 points find 1.05e-7 (decision 98101)",
                                      theLog => theLog.Contains("Error: MaxTolerance = 0.00046368528001099332 is not equal to expected 1.05010500413743e-07", StringComparison.Ordinal)
                                                && !theLog.Contains("Tcl Exception", StringComparison.Ordinal)),
            // OCCT's scripts require unifysamedom's result within 2e-7: OCCT's UnifySameDomain states its merged edges at
            // 1e-7 where their curves on faces lie up to 3.55e-3 (bug32332_1) and 0.227 (bug32332_2) from their 3D curves at
            // the same parameter (the edges' every-span measure, and 50,000 even points per use, agree); the healing's
            // FixSameParameter now states them at 5% over that, 3.73e-3 and 0.238, every face valid and the counts the
            // script's (decision 98101; with OCCT's statement the cases pass as native)
            ["bugs/heal/bug32332_1"] = ("unifysamedom's merged edges stated at their measure, 3.73e-3 for OCCT's 1e-7 on curves 3.55e-3 apart (decision 98101)",
                                        theLog => IsOnlyBadTolerance(theLog)),
            ["bugs/heal/bug32332_2"] = ("unifysamedom's merged edges stated at their measure, 0.238 for OCCT's 1e-7 on curves 0.227 apart (decision 98101)",
                                        theLog => IsOnlyBadTolerance(theLog)),
            // OCCT's script holds the 1.5e-7 of a walked tangency (it's about big tolerances): a sphere of a pipe's minor
            // radius is analytic now, and its curve exact (decision 1818)
            ["lowalgos/intss/bug26684_1"] = ("a sphere touching a torus along a circle is analytic (decision 1818)",
                                             theLog => theLog.Contains("Reached tolerance = 4.96", StringComparison.Ordinal)
                                                       && theLog.Contains("e-15 is not equal to expected 1.4915699300398263e-07", StringComparison.Ordinal)),
        })));

    // A 2D offset's log whose only errors are the three of an offset not done (upstream's newer scripts' TODOs)
    private static bool IsOnlyNotDone(string theLog)
    {
        string[] anErrors = [.. theLog.Split('\n').Select(l => l.Trim()).Where(l => l.StartsWith("Error", StringComparison.Ordinal))];
        return anErrors.Length == 3 && anErrors.Contains("Error: Offset is not done.") && anErrors.Contains("Error: The command cannot be built")
               && anErrors.Contains("Error : The offset cannot be built.");
    }

    // A data exchange script's log whose only differences from its reference data are the counts of shapes and faces,
    // the current ones those given
    private static bool HasOnlyShapeCountDifferences(string theLog, string theFaces)
    {
        string[] anErrors = [.. theLog.Split('\n').Select(l => l.Trim()).Where(l => l.StartsWith("Error", StringComparison.Ordinal))];
        string[] aCurrent = [.. theLog.Split('\n').Select(l => l.Trim()).Where(l => l.StartsWith("Current data", StringComparison.Ordinal))];
        return anErrors.Length == 1 && anErrors[0].StartsWith("Error : 2 differences with reference data found", StringComparison.Ordinal)
               && aCurrent.Length == 2
               && aCurrent.All(l => (l.Contains("- NBSHAPES ", StringComparison.Ordinal) || l.Contains("- STATSHAPE ", StringComparison.Ordinal))
                                    && l.Contains(theFaces, StringComparison.Ordinal));
    }

    // A log whose one difference from the reference is its TOLERANCE line, with the figures given
    private static bool HasOnlyToleranceDifference(string theLog, string theFigures)
    {
        string[] anErrors = [.. theLog.Split('\n').Select(l => l.Trim()).Where(l => l.StartsWith("Error", StringComparison.Ordinal))];
        string[] aCurrent = [.. theLog.Split('\n').Select(l => l.Trim()).Where(l => l.StartsWith("Current data", StringComparison.Ordinal))];
        return anErrors.Length == 1 && anErrors[0].StartsWith("Error : 1 differences with reference data found", StringComparison.Ordinal)
               && aCurrent.Length == 1 && aCurrent[0].Contains("- TOLERANCE ", StringComparison.Ordinal)
               && aCurrent[0].Contains(theFigures, StringComparison.Ordinal);
    }

    // A log whose differences from the reference are all on TOLERANCE lines, with nothing else faulty but what the script's
    // own TODO lines expect
    private static bool HasOnlyToleranceDifferences(string theLog)
    {
        string[] aLines = [.. theLog.Split('\n').Select(l => l.Trim())];
        string[] anErrors = [.. aLines.Where(l => l.StartsWith("Error", StringComparison.Ordinal))];
        string[] aCurrent = [.. aLines.Where(l => l.StartsWith("Current data", StringComparison.Ordinal))];
        return anErrors.Length == 1 && anErrors[0].StartsWith($"Error : {aCurrent.Length} differences with reference data found", StringComparison.Ordinal)
               && aCurrent.Length > 0 && aCurrent.All(l => l.Contains("- TOLERANCE ", StringComparison.Ordinal))
               && aLines.Where(l => !l.StartsWith("TODO", StringComparison.Ordinal) && l.EndsWith(": Faulty", StringComparison.Ordinal))
                        .All(l => l.StartsWith("TOLERANCE", StringComparison.Ordinal) || IsExpected(aLines, l))
               && !theLog.Contains("Tcl Exception", StringComparison.Ordinal);
    }

    // Whether one of the log's TODO lines expects the line
    private static bool IsExpected(string[] theLines, string theLine)
        => theLines.Any(l => l.StartsWith("TODO", StringComparison.Ordinal) && l.Contains(theLine, StringComparison.Ordinal));

    // Whether a log holds a faulty line its script's TODO lines expect
    private static bool HasExpectedProblem(string theLog)
    {
        string[] aLines = [.. theLog.Split('\n').Select(l => l.Trim())];
        return aLines.Any(l => !l.StartsWith("TODO", StringComparison.Ordinal) && l.EndsWith(": Faulty", StringComparison.Ordinal) && IsExpected(aLines, l));
    }

    private static readonly HashSet<string> HonestToleranceCaseSet = new(HonestToleranceCases, StringComparer.Ordinal);

    // A log with no error or faulty shape beside the script's own TODO lines
    private static bool PassesItsScript(string theLog)
    {
        string[] aLines = [.. theLog.Split('\n').Select(l => l.Trim()).Where(l => !l.StartsWith("TODO", StringComparison.Ordinal))];
        return !aLines.Any(l => l.StartsWith("Error", StringComparison.Ordinal) || l.StartsWith("Faulty", StringComparison.Ordinal))
               && !theLog.Contains("has self-intersection", StringComparison.Ordinal);
    }

    // The 2D offset's cases whose script counts the vertices and edges of OCCT 8.0.1's result, which cut the wire at the
    // ends of nearly straight stretches and not at a G1 join that changes concavity (decision 2423): the counts are
    // the only errors, beside the script's own TODO lines, and nothing is faulty
    private static Dictionary<string, (string, Func<string, bool>)> WithInflections(Dictionary<string, (string, Func<string, bool>)> theCases)
    {
        foreach (string anId in InflectionCases)
        {
            theCases[anId] = ("OCCT 8.0.1's script counts the edges of a medial axis cut at inflections it found wrongly (decision 2423)",
                              theLog =>
                              {
                                  string[] aLines = [.. theLog.Split('\n').Select(l => l.Trim()).Where(l => !l.StartsWith("TODO", StringComparison.Ordinal))];
                                  string[] anErrors = [.. aLines.Where(l => l.Contains("Error", StringComparison.Ordinal))];
                                  return anErrors.Length > 0 && anErrors.All(l => OffsetCountError.IsMatch(l))
                                         && !aLines.Any(l => l.StartsWith("Faulty", StringComparison.Ordinal))
                                         && !theLog.Contains("has self-intersection", StringComparison.Ordinal);
                              });
        }

        return theCases;
    }

    // The 2D offset's cases whose script counts the vertices and edges of OCCT's result, which a finer polyline for an edge
    // curving tighter than the distance changes (decision 1980): the result is otherwise as checked, closed where it
    // should be and of the script's length, nothing faulty, and the counts are the only errors
    private static Dictionary<string, (string, Func<string, bool>)> WithFinerOffsetPolylines(Dictionary<string, (string, Func<string, bool>)> theCases)
    {
        foreach (string anId in FinerOffsetPolylineCases)
        {
            theCases[anId] = ("OCCT's script counts the edges of its coarser polyline for a curve tighter than the distance (decision 1980)",
                              theLog =>
                              {
                                  string[] anErrors = [.. theLog.Split('\n').Select(l => l.Trim()).Where(l => l.Contains("Error", StringComparison.Ordinal))];
                                  return anErrors.Length > 0 && anErrors.All(l => OffsetCountError.IsMatch(l))
                                         && !theLog.Contains("Faulty", StringComparison.Ordinal)
                                         && !theLog.Contains("has self-intersection", StringComparison.Ordinal);
                              });
        }

        return theCases;
    }

    private static Dictionary<string, (string, Func<string, bool>)> WithMassReferences(Dictionary<string, (string, Func<string, bool>)> theCases)
    {
        foreach (string anId in MassReferenceCases.Figures.Keys)
        {
            theCases[anId] = ("OCCT's script holds a figure from its precise mass properties, which don't refine along U (decision 1784)",
                              theLog => MassReferenceCases.OnlyThePinnedFiguresDiffer(anId, theLog));
        }

        return theCases;
    }

    /// <summary>
    /// The commands a case calls, found without running it, and those of them the interpreter lacks. Commands
    /// are the first words of commands, including those in script arguments (if, foreach, proc, catch, ...) and
    /// brackets, also inside expressions. A call to a procedure (defined by the case's begin files or by the
    /// DrawResources the interpreter loaded) counts the commands its body calls, so the missing commands are the
    /// primitives still to port. Words that are themselves substituted are skipped.
    /// </summary>
    public DrawCaseScan Scan(DrawTestCase theCase, DrawInterpreter theInterpreter)
    {
        var aCommands = new HashSet<string>(StringComparer.Ordinal);
        var aDefined = new HashSet<string>(StringComparer.Ordinal);
        Dictionary<string, string>? aBodies = FollowsCalledProcsOnly ? new(StringComparer.Ordinal) : null;
        try
        {
            Collect(Script(theCase), aCommands, aDefined, theDepth: 0, aBodies);
            // the case's own procedures, once called (FollowsCalledProcsOnly)
            var aCalled = new Stack<string>(aCommands);
            var aDone = new HashSet<string>(StringComparer.Ordinal);
            while (aBodies is not null && aCalled.TryPop(out string? aCall))
            {
                if (!aDone.Add(aCall) || !aBodies.TryGetValue(aCall, out string? aBody))
                {
                    continue;
                }

                var aBodyCommands = new HashSet<string>(StringComparer.Ordinal);
                Collect(aBody, aBodyCommands, aDefined, theDepth: 1, aBodies);
                foreach (string aNew in aBodyCommands.Where(aCommands.Add))
                {
                    aCalled.Push(aNew);
                }
            }
        }
        catch (DrawException)
        {
            aCommands.Add("<unparsable>");
        }

        // Follow calls into the interpreter's procedures (the case's own procedures were collected in place)
        var aPending = new Stack<string>(aCommands.Where(c => !aDefined.Contains(c)));
        var aVisited = new HashSet<string>(StringComparer.Ordinal);
        while (aPending.TryPop(out string? aName))
        {
            if (!aVisited.Add(aName) || ProcCalls(theInterpreter, aName) is not { } aCalls)
            {
                continue;
            }

            foreach (string aCall in aCalls)
            {
                aCommands.Add(aCall);
                aPending.Push(aCall);
            }
        }

        // unit 8G2: commands a group's end script calls through a variable chosen by the case's data file
        foreach ((string aGroup, Regex aFilePattern, string[] aFileCommands) in DataFileCommands)
        {
            if (aGroup != theCase.Group)
            {
                continue;
            }
            Match? aFile = s_theDeFileName.Matches(File.ReadAllText(theCase.Path)).LastOrDefault();
            if (aFile is not null && aFilePattern.IsMatch(aFile.Groups[1].Value))
            {
                aCommands.UnionWith(aFileCommands);
            }
        }

        var aMissing = aCommands.Where(c => !theInterpreter.HasCommand(c) && !aDefined.Contains(c)).ToHashSet(StringComparer.Ordinal);
        if (KnowsDataFileBranches)
        {
            foreach ((string aGroup, string[] aBranchCommands, Regex aSkippedFor) in DataFileBranches)
            {
                if (aGroup != theCase.Group)
                {
                    continue;
                }

                // the case's data file, as the case sets it (the last set wins, as when it runs)
                Match? aSet = s_theFileName.Matches(File.ReadAllText(theCase.Path)).LastOrDefault();
                if (aSet is null || aSet.Groups[1].Value is "\"\"" or "{}" || aSkippedFor.IsMatch(aSet.Groups[1].Value))
                {
                    aMissing.ExceptWith(aBranchCommands);
                }
            }
        }

        foreach ((string aGroup, string[] aBranchCommands, string aVariable) in VariableBranches)
        {
            if (aGroup == theCase.Group
                && !Regex.IsMatch(File.ReadAllText(theCase.Path), @"\bset\s+" + Regex.Escape(aVariable) + @"\b", RegexOptions.CultureInvariant))
            {
                aMissing.ExceptWith(aBranchCommands);
            }
        }

        if (KnowsValueBranches)
        {
            foreach (IGrouping<(string Group, string Variable), (string Group, string Variable, string?[] Values, string[] Commands)> aBranches
                     in ValueBranches.Where(b => b.Group == theCase.Group).GroupBy(b => (b.Group, b.Variable)))
            {
                // the value the grid's begin script or the case sets (the last set wins)
                string aGridBegin = ReadIfExists(Path.Combine(TestsDirectory, theCase.Group, theCase.Grid, "begin"));
                string aCaseText = File.ReadAllText(theCase.Path);
                // a quoted value whole (unit 8G1: the xcaf group's "SHAPES VOLUME"), else the word
                var aSetRegex = new Regex(@"^\s*set\s+" + Regex.Escape(aBranches.Key.Variable) + @"\s+(?:""([^""]*)""|(\S+))", RegexOptions.Multiline | RegexOptions.CultureInvariant);
                string aText = aGridBegin + "\n" + aCaseText;
                Match? aSet = aSetRegex.Matches(aText).LastOrDefault();
                string? aValue = aSet is null ? null : aSet.Groups[1].Success ? aSet.Groups[1].Value : aSet.Groups[2].Value;
                bool isKnown = aBranches.Any(b => b.Values.Contains(aValue));
                IReadOnlySet<string> anOwn = CommandsCalledBy(aText);
                foreach ((string _, string _, string?[] aValues, string[] aBranchCommands) in aBranches)
                {
                    bool isTaken = aValues.Contains(aValue) || (!isKnown && aValues.Contains(null));
                    if (!isTaken)
                    {
                        aMissing.ExceptWith(aBranchCommands.Where(c => !anOwn.Contains(c)));
                    }
                }
            }
        }

        return new DrawCaseScan(theCase, aCommands, aMissing);
    }

    /// <summary>The commands a procedure of the interpreter calls, or null when the name isn't a procedure.</summary>
    public IReadOnlySet<string>? ProcCalls(DrawInterpreter theInterpreter, string theName)
    {
        string? aBody = theInterpreter.ProcBody(theName);
        if (aBody is null)
        {
            return null;
        }

        return myProcCalls.GetOrAdd(theName + "\0" + aBody, _ =>
        {
            var aCalls = new HashSet<string>(StringComparer.Ordinal);
            try
            {
                Collect(aBody, aCalls, new HashSet<string>(StringComparer.Ordinal), theDepth: 0);
            }
            catch (DrawException)
            {
            }

            if (IndirectCalls.TryGetValue(theName, out string[]? anIndirect))
            {
                aCalls.UnionWith(anIndirect);
            }

            return aCalls;
        });
    }

    /// <summary>The commands a script calls (see <see cref="Scan"/>), without following procedures.</summary>
    public static IReadOnlySet<string> CommandsCalledBy(string theScript)
    {
        var aCommands = new HashSet<string>(StringComparer.Ordinal);
        Collect(theScript, aCommands, new HashSet<string>(StringComparer.Ordinal), theDepth: 0);
        return aCommands;
    }

    // Commands whose arguments are data, never scripts: their braced words are not scanned
    private static readonly HashSet<string> s_dataCommands = new(StringComparer.Ordinal)
    {
        "set", "puts", "list", "lappend", "append", "regexp", "regsub", "help", "string", "format", "lsearch", "lsort",
        "lindex", "llength", "lrange", "return", "error", "dict", "array", "split", "join", "concat", "scan", "subst",
        "dputs", "lassign", "linsert", "lreplace", "global", "upvar", "variable", "unset", "info", "file", "source",
    };

    private static void Collect(string theScript, HashSet<string> theCommands, HashSet<string> theDefined, int theDepth,
                                Dictionary<string, string>? theProcBodies = null)
    {
        if (theDepth > 20)
        {
            return;
        }

        IReadOnlyList<Command> aScript;
        try
        {
            aScript = TclParser.Parse(theScript);
        }
        catch (DrawException) when (theDepth > 0)
        {
            // A braced body that doesn't parse only fails if it runs (OCCT has a few, in branches never taken)
            return;
        }

        foreach (Command aCommand in aScript)
        {
            IReadOnlyList<Word> aWords = aCommand.Words;
            string? aName = aWords[0].Literal;
            if (aName is not null)
            {
                theCommands.Add(aName.StartsWith("::", StringComparison.Ordinal) ? aName.TrimStart(':') : aName);
                if (aName == "proc" && aWords.Count > 1 && aWords[1].Literal is { } aProc)
                {
                    theDefined.Add(aProc.TrimStart(':'));
                    if (IndirectCalls.TryGetValue(aProc.TrimStart(':'), out string[]? anIndirect))
                    {
                        theCommands.UnionWith(anIndirect);
                    }
                }
            }

            for (int i = 0; i < aWords.Count; i++)
            {
                Word aWord = aWords[i];

                // Bracketed parts always run
                foreach (WordPart aPart in aWord.Parts)
                {
                    CollectSubstitutions(aPart, theCommands, theDefined, theDepth, theProcBodies);
                }

                if (i == 0 || aWord.Literal is not { } aText)
                {
                    continue;
                }

                // a procedure's body, kept until something calls it (FollowsCalledProcsOnly)
                if (theProcBodies is not null && aName == "proc" && i == 3 && aWords[1].Literal is { } aProcName)
                {
                    theProcBodies[aProcName.TrimStart(':')] = aText;
                    continue;
                }

                switch (Role(aName, aWords, i))
                {
                    case ArgumentRole.Script:
                        Collect(aText, theCommands, theDefined, theDepth + 1, theProcBodies);
                        break;
                    case ArgumentRole.Expression:
                        foreach (WordPart aPart in TclParser.ParseSubst(aText, theBackslashes: false))
                        {
                            CollectSubstitutions(aPart, theCommands, theDefined, theDepth, theProcBodies);
                        }

                        break;
                    case ArgumentRole.SwitchBody:
                    {
                        IReadOnlyList<string> aPairs = TclList.IsList(aText) ? TclList.Parse(aText) : [];
                        for (int k = 1; k < aPairs.Count; k += 2)
                        {
                            Collect(aPairs[k], theCommands, theDefined, theDepth + 1, theProcBodies);
                        }

                        break;
                    }

                    case ArgumentRole.Unknown when aWord.IsBraced && aText.Contains('\n'):
                        // A braced multi-line argument of an unknown command is most likely a script
                        Collect(aText, theCommands, theDefined, theDepth + 1, theProcBodies);
                        break;
                }
            }
        }
    }

    private static void CollectSubstitutions(WordPart thePart, HashSet<string> theCommands, HashSet<string> theDefined, int theDepth,
                                             Dictionary<string, string>? theProcBodies = null)
    {
        switch (thePart)
        {
            case WordPart.Command aBracketed:
                Collect(aBracketed.Script, theCommands, theDefined, theDepth + 1, theProcBodies);
                break;
            case WordPart.Variable { Index: { } anIndex }:
                foreach (WordPart anIndexPart in anIndex)
                {
                    CollectSubstitutions(anIndexPart, theCommands, theDefined, theDepth, theProcBodies);
                }

                break;
        }
    }

    private enum ArgumentRole
    {
        Unknown,
        Data,
        Script,
        Expression,
        SwitchBody,
    }

    /// <summary>What the argument at <paramref name="theIndex"/> of a command is: a script, an expression, or data.</summary>
    private static ArgumentRole Role(string? theCommand, IReadOnlyList<Word> theWords, int theIndex)
    {
        int aCount = theWords.Count;
        string? Literal(int k) => k < aCount ? theWords[k].Literal : null;
        switch (theCommand)
        {
            case "if":
            {
                // if expr ?then? body ?elseif expr ?then? body? ... ?else? ?body?
                string? aWord = Literal(theIndex);
                if (aWord is "then" or "else" or "elseif")
                {
                    return ArgumentRole.Data;
                }

                return theIndex == 1 || Literal(theIndex - 1) == "elseif" ? ArgumentRole.Expression : ArgumentRole.Script;
            }

            case "while":
                return theIndex == 1 ? ArgumentRole.Expression : ArgumentRole.Script;
            case "for":
                return theIndex == 2 ? ArgumentRole.Expression : ArgumentRole.Script;
            case "foreach" or "lmap":
                return theIndex == aCount - 1 ? ArgumentRole.Script : ArgumentRole.Data;
            case "proc":
                return theIndex == 3 ? ArgumentRole.Script : ArgumentRole.Data;
            case "catch" or "time":
                return theIndex == 1 ? ArgumentRole.Script : ArgumentRole.Data;
            case "eval":
                // The words are concatenated into one script; the first is (usually) its command
                return theIndex == 1 ? ArgumentRole.Script : ArgumentRole.Data;
            case "uplevel":
            {
                int aScript = aCount > 2 && Literal(1) is { } aLevel && DrawInterpreter.IsLevel(aLevel) ? 2 : 1;
                return theIndex == aScript ? ArgumentRole.Script : ArgumentRole.Data;
            }

            case "try":
                return theIndex == 1 || Literal(theIndex - 1) == "finally" || (theIndex >= 4 && Literal(theIndex - 3) is "on" or "trap")
                           ? ArgumentRole.Script
                           : ArgumentRole.Data;
            case "expr":
                return ArgumentRole.Expression;
            case "switch":
                return theIndex == aCount - 1 && theWords[theIndex].IsBraced && theIndex >= 2 ? ArgumentRole.SwitchBody : ArgumentRole.Data;
            case "namespace":
                return Literal(1) == "eval" && theIndex >= 3 ? ArgumentRole.Script : ArgumentRole.Data;
            case "after":
                return theIndex >= 2 ? ArgumentRole.Script : ArgumentRole.Data;

            // StandardCommands.tcl's procedures that run a script (unit 7W): `repeat n script`, `do var start end ?incr? body`;
            // their scripts are often one line, which the guess for unknown commands (a braced multi-line word) misses
            case "repeat":
                return theIndex == 2 ? ArgumentRole.Script : ArgumentRole.Data;
            case "do":
                return theIndex == aCount - 1 && theIndex >= 4 ? ArgumentRole.Script : ArgumentRole.Data;
            case "dict":
                return Literal(1) == "for" && theIndex == 4 ? ArgumentRole.Script : ArgumentRole.Data;
            case not null when s_dataCommands.Contains(theCommand):
                return ArgumentRole.Data;
            default:
                return ArgumentRole.Unknown;
        }
    }

    private static string ReadIfExists(string thePath) => File.Exists(thePath) ? File.ReadAllText(thePath) : "";
}
