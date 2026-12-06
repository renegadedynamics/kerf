// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Concurrent;
using System.IO.Compression;
using System.Reflection;
using System.Text;
using Xunit.Sdk;

namespace OcctNative;

/// <summary>
/// Native OCCT, recorded (unit 10A, decision 1336). The oracle tests call native OCCT through <c>N.</c>, which names
/// this namespace: a facade with the members of build123d.NET's native wrappers the tests used (<c>Native.g.cs</c>,
/// generated in unit 10A and frozen since native OCCT went in unit 10B). Each call is a step on the running test's tape:
/// its results (values, the types of the objects it returns, its exception, the files it wrote) are read from the test's
/// recording, embedded in the assembly (<c>Recordings/*.tape.gz</c>), after checking that it is the call recorded, with
/// the same arguments. No native code runs, and the recordings can't be made again.
/// </summary>
/// <remarks>
/// The port's side always runs. A test therefore compares the port with native's results as recorded, exactly as it
/// compared them live; a port whose results change makes the test ask native different questions, which fails as a
/// call not recorded.
/// </remarks>
public static partial class Tape
{
    // the running test's session, in a holder: a theory's row (Row, called in the test) replaces it for the After hook,
    // which an AsyncLocal changed inside the test method wouldn't see
    private sealed class Holder
    {
        public Session? Value;
    }

    private static readonly AsyncLocal<Holder?> s_holder = new();

    private static Holder s_session => s_holder.Value ??= new Holder();
    private static readonly ConcurrentDictionary<string, Dictionary<string, byte[]>> s_files = new(StringComparer.Ordinal);

    /// <summary>The running test's session.</summary>
    internal static Session Current => s_holder.Value?.Value
                                      ?? throw new InvalidOperationException("A native call outside a test: native OCCT is recorded per test "
                                                                             + "(a static field or a constructor can't call it)");

    /// <summary>Starts a test's tape: its recording file is the test class's, its key the method's.</summary>
    internal static void Begin(MethodInfo theMethod)
    {
        Type aClass = theMethod.ReflectedType ?? theMethod.DeclaringType!;
        s_holder.Value = new Holder { Value = new Session(aClass.Name, theMethod.Name) };
    }

    /// <summary>
    /// Names the row of a theory (or another subdivision of a test) whose calls follow: each row has a tape of its own,
    /// so rows can run alone. Ends the previous row's tape.
    /// </summary>
    public static void Row(object theRow)
    {
        Session aSession = Current;
        aSession.Finish();
        s_session.Value = new Session(aSession.File, $"{aSession.BaseKey}[{RowName(aSession, theRow)}]", aSession.BaseKey)
        {
            OtherArgumentsReason = aSession.OtherArgumentsReason,
        };
    }

    /// <summary>
    /// Plan 3.2's second level for the running test (Kerf unit 10H3): the port's inputs to native differ from the
    /// recording's only as <paramref name="theReason"/> says (bookkeeping, not geometry), so native's recorded results
    /// still answer them, and the calls are checked to be the ones recorded without their arguments. The test's own
    /// comparisons (geometry, with the Free flags masked) stay as they were.
    /// </summary>
    public static void AcceptOtherArguments(string theReason) => Current.OtherArgumentsReason = theReason;

    /// <summary>
    /// Decision 1415's reason: since unit 10H3, BRepLib_MakeWire merges a vertex in a working overlay and the wire keeps
    /// the caller's edges it didn't change, which, being frozen, keep their Free flag; the copies it made before had it
    /// cleared. The wires the test builds and gives native differ only in that flag.
    /// </summary>
    public const string WireKeepsCallersEdges = "MakeWire keeps the caller's unchanged edges (their Free flag differs from the copies')";

    /// <summary>
    /// A row's name as recorded: an enum value of the kernel's was recorded under its OCCT name (Approx_Centripetal),
    /// which unit 10E renamed (Centripetal), so the recorded name is found from the enum type's OCCT package.
    /// </summary>
    private static string RowName(Session theSession, object theRow)
    {
        string aName = theRow.ToString() ?? "";
        if (theRow is not System.Enum || Load(theSession.File).ContainsKey($"{theSession.BaseKey}[{aName}]"))
        {
            return aName;
        }

        string anOcctType = global::Kerf.Engine.Foundation.OcctTypeNames.Of(theRow.GetType());
        string aPackage = anOcctType.Contains('_') ? anOcctType[..anOcctType.IndexOf('_')] : anOcctType;
        foreach (string aCandidate in new[] { aPackage + "_" + aName, aPackage + "_" + aName.ToUpperInvariant() })
        {
            if (Load(theSession.File).ContainsKey($"{theSession.BaseKey}[{aCandidate}]"))
            {
                return aCandidate;
            }
        }

        return aName;
    }

    /// <summary>Ends the test's tape, checked used up.</summary>
    internal static void End(bool theCheck)
    {
        Session? aSession = s_session.Value;
        s_session.Value = null;
        if (aSession is not null)
        {
            aSession.Finish(theCheck);
        }
    }

    /// <summary>
    /// Passes over the recorded calls up to and including call <paramref name="theLastCall"/>, which the test no longer
    /// makes as <paramref name="theReason"/> says (the port's results that fed native's arguments there changed for a
    /// recorded reason): their results are read and dropped, and the running check of the arguments is set to the one
    /// recorded after that call, <paramref name="theRunning"/>, so the calls after them are checked as before.
    /// </summary>
    public static void SkipRecorded(int theLastCall, uint theRunning, string theReason) => Current.SkipRecorded(theLastCall, theRunning, theReason);

    /// <summary>
    /// One item of a test's loop of independent items (a pair of shapes, a face, a case): its body runs and compares as
    /// before, unless the item is listed as known to differ from native's recording (<see cref="KnownItem"/>). A known item
    /// runs its whole body, to its end, in port-only mode (decision 5006): every comparison its body makes of a port value
    /// with native's (<see cref="PortOnly(string, string, string, bool)"/>, called by the comparison helpers) is made
    /// instead with a snapshot of the port's own value there, recorded once with <c>KERF_TAPE_SNAPSHOT=1</c> and committed,
    /// exactly (a double to its bits, a shape by its text); the body goes on as if the two had agreed. Native's calls are
    /// replayed as before while they are the ones recorded; from the first that isn't (the item's divergence: the port's
    /// results feed native's arguments, or the port asks what native wasn't asked) native is no longer asked, and each call
    /// is answered with the first answer the recording holds for its member, which only keeps the body going: no comparison
    /// reads it. Where a call can't be answered so (a member the recording never answers), the item is refused: its body
    /// needs native's answers to go on, and native can't be run here. The item's remaining recorded steps are then passed
    /// over to the point the recording's item ended (<see cref="TapePoint"/>), and the items after it are compared as
    /// before. <paramref name="theDraws"/> is the random generator the items draw from, set where the recording's was after
    /// the item. Every difference the body still adds to the test's lists is a failure of the test, as anywhere else, so a
    /// check of the port against itself (serial against parallel, inputs unchanged) holds in a known item too. With
    /// <c>KERF_TAPE_POINTS</c> naming a file, every item's end point is written there as well, to list a known item from a
    /// build whose replay still matches the recording.
    /// </summary>
    public static void Item(string theItem, Action theBody, IDraws? theDraws = null)
    {
        Session aSession = Current;
        if (!aSession.StartItem(theItem, out KnownItemOf? aKnown))
        {
            theBody();
            aSession.WritePoint(theItem, theDraws);
            return;
        }
        Exception? aThrown = null;
        try
        {
            theBody();
        }
        catch (Exception e)
        {
            aThrown = e;
        }
        if (aSession.EndKnownItem(aKnown!, aThrown) is { } anEnd)
        {
            theDraws?.DrawTo(anEnd.Draws);
        }
    }

    /// <summary>Whether a known item's body is running, in port-only mode (<see cref="Item"/>).</summary>
    public static bool IsPortOnly => s_holder.Value?.Value is { IsInKnownItem: true };

    /// <summary>
    /// Refuses the running known item if it is past its divergence (<see cref="Item"/>): the body is about to give the port
    /// native's result as its input, or to decide by native's answer whether to compare at all, and past the divergence
    /// native's answers are stand-ins, which mustn't decide what the port is given or what is pinned (decision 5006). Does
    /// nothing outside a known item or before its divergence, where native's answers are the recording's own.
    /// <paramref name="theWhat"/> says what needs native's answer.
    /// </summary>
    public static void NeedsNative(string theWhat)
    {
        if (s_holder.Value?.Value is { IsPastDivergence: true } aSession)
        {
            aSession.RefuseNeedsNative(theWhat);
        }
    }

    /// <summary>
    /// A comparison of the port's value <paramref name="thePort"/> with native's <paramref name="theNative"/>, as text
    /// (<see cref="Text(double)"/>, <see cref="TextOf(string)"/>), in which the comparison helper found them the same or
    /// not (<paramref name="isSame"/>, by its own rule). Outside a known item it does nothing and returns false: the helper
    /// compares as before. Inside one (<see cref="Item"/>) it returns true, and the port's value is compared with the
    /// item's snapshot instead, exactly, as the comparison named <paramref name="theWhat"/>; native's value is written with
    /// it where it was native's answer to the same question (before the item's divergence) and differed. The helper then
    /// goes on as if the two had agreed, so the body runs to its end.
    /// </summary>
    public static bool PortOnly(string theWhat, string thePort, string theNative, bool isSame)
    {
        if (s_holder.Value?.Value is not { IsInKnownItem: true } aSession)
        {
            return false;
        }
        aSession.Snapshot(theWhat, thePort, theNative, isSame);
        return true;
    }

    /// <summary>As <see cref="PortOnly(string, string, string, bool)"/>, for doubles compared to their bits.</summary>
    public static bool PortOnly(string theWhat, double thePort, double theNative)
        => IsPortOnly && PortOnly(theWhat, Text(thePort), Text(theNative), BitConverter.DoubleToInt64Bits(thePort) == BitConverter.DoubleToInt64Bits(theNative));

    /// <summary>As <see cref="PortOnly(string, string, string, bool)"/>, for doubles compared within a tolerance.</summary>
    public static bool PortOnly(string theWhat, double thePort, double theNative, bool isSame)
        => IsPortOnly && PortOnly(theWhat, Text(thePort), Text(theNative), isSame);

    /// <summary>As <see cref="PortOnly(string, string, string, bool)"/>, for whole numbers.</summary>
    public static bool PortOnly(string theWhat, long thePort, long theNative)
        => IsPortOnly && PortOnly(theWhat, thePort.ToString(System.Globalization.CultureInfo.InvariantCulture),
                                  theNative.ToString(System.Globalization.CultureInfo.InvariantCulture), thePort == theNative);

    /// <summary>As <see cref="PortOnly(string, string, string, bool)"/>, for flags.</summary>
    public static bool PortOnly(string theWhat, bool thePort, bool theNative)
        => IsPortOnly && PortOnly(theWhat, thePort ? "True" : "False", theNative ? "True" : "False", thePort == theNative);

    /// <summary>A double as a snapshot holds it: its shortest round-trip text, which gives back every bit (a NaN with its bits).</summary>
    public static string Text(double theValue)
        => double.IsNaN(theValue) ? $"NaN({BitConverter.DoubleToInt64Bits(theValue):X16})" : theValue.ToString("R", System.Globalization.CultureInfo.InvariantCulture);

    /// <summary>
    /// A text (a shape's BRep text, a history) as a snapshot holds it: itself if short and on one line, else its lines (or
    /// its characters, on one line) and the first 16 hex digits of SHA-256 of it, line ends as LF.
    /// </summary>
    public static string TextOf(string theText)
    {
        string aText = theText.Replace("\r\n", "\n", StringComparison.Ordinal);
        bool isLines = aText.Contains('\n', StringComparison.Ordinal);
        return aText.Length <= 160 && !isLines
            ? aText
            : string.Create(System.Globalization.CultureInfo.InvariantCulture,
                            $"{(isLines ? aText.Count(c => c == '\n') : aText.Length)} {(isLines ? "lines" : "characters")}, SHA-256 {KnownDifferences.Hash(aText)}");
    }

    // KERF_TAPE_SNAPSHOT=1: the known items' snapshots are written (Recorded/Snapshots), not checked: a deliberate refresh,
    // whose diff is reviewed in its commit
    private static readonly bool s_snapshot = Environment.GetEnvironmentVariable("KERF_TAPE_SNAPSHOT") == "1";

    // The most calls a known item's body may make past its divergence, each answered without native: more is a loop that
    // needs native's answers to end
    private const int MaxAnsweredPast = 200_000;

    /// <summary>
    /// Lists an item of the running test (<see cref="Item"/>) known to differ from native's recording for the recorded
    /// reason <paramref name="theReason"/>: a decision of Kerf's changed the port's results there. The item runs in
    /// port-only mode, its comparisons made with its snapshot. <paramref name="theEnd"/> is where the recording's item
    /// ended. The test fails if the item isn't reached, if its snapshot differs, or if it agrees with native's recording
    /// throughout (its difference has gone, so it should be unlisted).
    /// </summary>
    public static void KnownItem(string theItem, TapePoint theEnd, string theReason) => Current.KnownItem(new KnownItemOf(theItem, theEnd, theReason));

    // KERF_TAPE_POINTS: the file every item's end point is written to (Item)
    private static readonly string? s_points = Environment.GetEnvironmentVariable("KERF_TAPE_POINTS") is { Length: > 0 } p ? p : null;

    // KERF_TAPE_DISCOVER: the end points (KERF_TAPE_POINTS) a build whose replay matched the recording wrote: every item is
    // then run as a known item would be, and one that differs from native's recording is written out (DISCOVERED, to
    // KERF_TAPE_COVERAGE's file) to be listed
    private static readonly Dictionary<string, TapePoint>? s_discover = ReadPoints(Environment.GetEnvironmentVariable("KERF_TAPE_DISCOVER"));

    private static Dictionary<string, TapePoint>? ReadPoints(string? thePath)
    {
        if (string.IsNullOrEmpty(thePath))
        {
            return null;
        }
        var aPoints = new Dictionary<string, TapePoint>(StringComparer.Ordinal);
        var aPoint = new System.Text.RegularExpressions.Regex(@"^new TapePoint\((\d+), (\d+), (\d+), (\d+), (\d+)\)$");
        IFormatProvider anInvariant = System.Globalization.CultureInfo.InvariantCulture;
        foreach (string aLine in System.IO.File.ReadAllLines(thePath))
        {
            string[] aParts = aLine.Split('\t');
            System.Text.RegularExpressions.Match m = aPoint.Match(aParts[2]);
            aPoints[aParts[0] + "\t" + aParts[1]] = new TapePoint(int.Parse(m.Groups[1].Value, anInvariant), int.Parse(m.Groups[2].Value, anInvariant),
                                                                  uint.Parse(m.Groups[3].Value, anInvariant), int.Parse(m.Groups[4].Value, anInvariant),
                                                                  long.Parse(m.Groups[5].Value, anInvariant));
        }
        return aPoints;
    }

    // KERF_TAPE_COVERAGE: the file each test's count of calls compared and passed over is written to (Session.Finish)
    private static readonly string? s_coverage = Environment.GetEnvironmentVariable("KERF_TAPE_COVERAGE") is { Length: > 0 } c ? c : null;

    private static readonly Lock s_fileLock = new();

    private static void AppendLine(string thePath, string theLine)
    {
        lock (s_fileLock)
        {
            System.IO.File.AppendAllText(thePath, theLine + "\n");
        }
    }

    internal sealed record KnownItemOf(string Item, TapePoint End, string Reason);

    // ---------------------------------------------------------------------------------------------------------------
    // Snapshots (decision 5006)

    private const string SnapshotHeader =
        "# The port's own values in the known items of this test's replay (decision 5006), compared exactly in place of native's.";

    private const string SnapshotHeader2 =
        "# Written by KERF_TAPE_SNAPSHOT=1, never by hand: review the diff of every refresh in its commit.";

    // A snapshot's file name: the test's class and method (and row), safe on every file system; embedded under the prefix
    internal const string SnapshotResourcePrefix = "Snapshots.";

    internal static string SnapshotName(string theFile, string theKey)
        => string.Concat($"{theFile}.{theKey}".Select(ch => char.IsLetterOrDigit(ch) || ch is '.' or '_' or '-' ? ch : '_'));

    /// <summary>The known items' snapshots of a test (item to its entries, in order), from the embedded resource; null if none.</summary>
    private static Dictionary<string, List<string>>? LoadSnapshot(string theFile, string theKey)
    {
        using Stream? aStream = typeof(Tape).Assembly.GetManifestResourceStream($"{SnapshotResourcePrefix}{SnapshotName(theFile, theKey)}.txt");
        if (aStream is null)
        {
            return null;
        }
        using var aReader = new StreamReader(aStream, Encoding.UTF8);
        var aItems = new Dictionary<string, List<string>>(StringComparer.Ordinal);
        List<string>? anEntries = null;
        while (aReader.ReadLine() is { } aLine)
        {
            if (aLine.Length == 0 || aLine[0] == '#')
            {
                continue;
            }
            if (aLine.StartsWith("item\t", StringComparison.Ordinal))
            {
                anEntries = [];
                aItems.Add(Unescape(aLine[5..]), anEntries);
            }
            else if (aLine[0] == '\t' && anEntries is not null)
            {
                anEntries.Add(Unescape(aLine[1..]));
            }
            else
            {
                throw new InvalidDataException($"{theFile}.{theKey}'s snapshot has a line it can't read: {aLine}");
            }
        }
        return aItems;
    }

    // KERF_TAPE_SNAPSHOT: writes a test's snapshot into the source tree, beside the project (Recorded/Snapshots)
    private static void WriteSnapshot(string theFile, string theKey, List<(string Item, List<string> Entries)> theItems)
    {
        string? aDirectory = AppContext.BaseDirectory;
        while (aDirectory is not null && !System.IO.File.Exists(Path.Combine(aDirectory, "Kerf.Kernel.Oracle.Tests.csproj")))
        {
            aDirectory = Path.GetDirectoryName(aDirectory.TrimEnd(Path.DirectorySeparatorChar, Path.AltDirectorySeparatorChar));
        }
        if (aDirectory is null)
        {
            throw new InvalidOperationException("KERF_TAPE_SNAPSHOT: the test project's folder can't be found above " + AppContext.BaseDirectory);
        }
        string aFolder = Path.Combine(aDirectory, "Recorded", "Snapshots");
        Directory.CreateDirectory(aFolder);
        var aText = new StringBuilder();
        aText.Append(SnapshotHeader).Append('\n').Append(SnapshotHeader2).Append('\n');
        foreach ((string anItem, List<string> anEntries) in theItems)
        {
            aText.Append("item\t").Append(Escape(anItem)).Append('\n');
            foreach (string anEntry in anEntries)
            {
                aText.Append('\t').Append(Escape(anEntry)).Append('\n');
            }
        }
        System.IO.File.WriteAllText(Path.Combine(aFolder, SnapshotName(theFile, theKey) + ".txt"), aText.ToString(), new UTF8Encoding(false));
    }

    private static string Escape(string theText)
        => theText.Replace("\\", "\\\\", StringComparison.Ordinal).Replace("\t", "\\t", StringComparison.Ordinal)
                  .Replace("\r", "\\r", StringComparison.Ordinal).Replace("\n", "\\n", StringComparison.Ordinal);

    private static string Unescape(string theText)
    {
        var aText = new StringBuilder(theText.Length);
        for (int i = 0; i < theText.Length; i++)
        {
            if (theText[i] != '\\' || i + 1 == theText.Length)
            {
                aText.Append(theText[i]);
                continue;
            }
            i++;
            aText.Append(theText[i] switch { 't' => '\t', 'r' => '\r', 'n' => '\n', _ => theText[i] });
        }
        return aText.ToString();
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Calls

    /// <summary>
    /// Replays one call: <paramref name="theSelf"/> is the object called (null for a static member or a constructor),
    /// <paramref name="theSignature"/> the member, <paramref name="theArgs"/> its arguments (null for an out parameter).
    /// Returns the results: the return value (if not void), then the out and ref parameters', each as the facade's own
    /// value (a facade object, an enum as a long).
    /// </summary>
    public static object?[] Call(NativeHandle? theSelf, string theSignature, params object?[] theArgs)
        => Current.Call(theSelf, theSignature, theArgs);

    /// <summary>A constructor's call: the object's number on the tape.</summary>
    public static Made New(string theSignature, params object?[] theArgs)
    {
        Session aSession = Current;
        aSession.Call(null, theSignature, theArgs);
        return new Made(aSession.NextId());
    }

    /// <summary>
    /// A value the test computed from native objects outside the facade (build123d.NET's scenarios, run on native OCCT
    /// when recorded), read back by <paramref name="theRead"/>; a facade object inside it comes from
    /// <see cref="TapeReader.Object{T}"/>.
    /// </summary>
    public static T Value<T>(string theWhat, Func<TapeReader, T> theRead) => Current.Value(theWhat, theRead);

    /// <summary>A recorded value in one of the tape's own types (string, numbers, arrays of them).</summary>
    public static T Value<T>(string theWhat) => Value(theWhat, r => (T)r.Value()!);

    /// <summary>
    /// A number of random cases: <paramref name="theLive"/> when native OCCT ran live (before unit 10A),
    /// <paramref name="theRecorded"/> as recorded, which is what runs (decision 1337).
    /// </summary>
    public static int Cases(int theLive, int theRecorded) => theRecorded;

    /// <summary>
    /// A loop's items, as recorded (decision 1337): when recording, the items were taken in turn while the loop's
    /// recording stayed under a budget of bytes (<paramref name="theBudget"/>); the replay takes the items recorded. In
    /// order and lazily (for items from a random generator, or that make native calls themselves), the loop stops at the
    /// first item not taken; with <paramref name="isSpread"/> (a corpus), the items are taken in a spread order (every
    /// seventh first, then the next...) so the sample reaches across the corpus, and those not taken are skipped.
    /// <paramref name="theWeight"/> and <paramref name="theMaxWeight"/> leave out, as recorded, the items too large to keep
    /// (a corpus file's size, say).
    /// </summary>
    public static IEnumerable<T> Budget<T>(IEnumerable<T> theItems, long theBudget = DefaultBudget, bool isSpread = false,
                                           Func<T, long>? theWeight = null, long theMaxWeight = long.MaxValue)
    {
        _ = theBudget;
        if (theWeight is not null)
        {
            theItems = theItems.Where(t => theWeight(t) <= theMaxWeight);
        }
        Session aSession = Current;
        IEnumerable<T> anOrder = isSpread
            ? theItems.Select((t, i) => (t, i)).ToList().OrderBy(p => p.i % 7).ThenBy(p => p.i).Select(p => p.t)
            : theItems;
        foreach (T anItem in anOrder)
        {
            if (aSession.Take())
            {
                yield return anItem;
            }
            else if (!isSpread)
            {
                yield break;
            }
        }
    }

    /// <summary>The recorded bytes a loop under <see cref="Budget{T}"/> took by default (uncompressed).</summary>
    public const long DefaultBudget = 750_000;

    /// <summary>A file's size, as a weight for <see cref="Budget{T}"/>.</summary>
    public static long FileSize(string thePath) => new FileInfo(thePath).Length;

    /// <summary>A loop of <paramref name="theCount"/> cases (0 to count - 1), in order, as recorded: see <see cref="Budget{T}"/>.</summary>
    public static IEnumerable<int> Budget(int theCount, long theBudget = DefaultBudget) => Budget(Enumerable.Range(0, theCount), theBudget);

    /// <summary>The results' converted forms: an array of facade objects, typed.</summary>
    public static T[] Array<T>(object? theValue) => theValue switch
    {
        null => null!,
        T[] aTyped => aTyped,
        object?[] anArray => [.. anArray.Select(o => (T)o!)],
        _ => throw new InvalidCastException($"Not an array of {typeof(T).Name}: {theValue.GetType().Name}"),
    };

    /// <summary>A recorded enum value as its type.</summary>
    public static T Enum<T>(object? theValue) where T : struct, System.Enum => (T)System.Enum.ToObject(typeof(T), Convert.ToInt64(theValue));

    /// <summary>A constructor's result: the object's number on the tape.</summary>
    public readonly record struct Made(int Id);

    /// <summary>
    /// A point on a test's recording where an item ended (<see cref="KnownItem"/>), as a replay that matched the recording
    /// had it there: the steps read (<paramref name="Calls"/> calls and values, to <paramref name="Position"/> bytes), the
    /// arguments' running check, the objects numbered, and the item's random generator's draws (<see cref="IDraws"/>).
    /// </summary>
    public readonly record struct TapePoint(int Calls, int Position, uint Running, int Ids, long Draws);

    /// <summary>A random generator whose draws can be counted and caught up with (<see cref="Item"/>).</summary>
    public interface IDraws
    {
        /// <summary>The values drawn so far, each one sample of the generator.</summary>
        long Draws { get; }

        /// <summary>Draws and drops values until <paramref name="theDraws"/> have been drawn.</summary>
        void DrawTo(long theDraws);
    }

    // ---------------------------------------------------------------------------------------------------------------
    // Files

    /// <summary>The recordings of a test class (test key to tape), from the embedded resource.</summary>
    private static Dictionary<string, byte[]> Load(string theFile)
        => s_files.GetOrAdd(theFile, f =>
        {
            Stream? aStream = typeof(Tape).Assembly.GetManifestResourceStream($"Recordings.{f}.tape.gz");
            var aTapes = new Dictionary<string, byte[]>(StringComparer.Ordinal);
            if (aStream is null)
            {
                return aTapes;
            }
            using (aStream)
            {
                using var aGz = new GZipStream(aStream, CompressionMode.Decompress);
                using var aReader = new BinaryReader(aGz, Encoding.UTF8);
                if (aReader.ReadString() != Magic)
                {
                    throw new InvalidDataException($"{f}.tape.gz: not a tape file");
                }
                int aCount = aReader.ReadInt32();
                for (int i = 0; i < aCount; i++)
                {
                    string aKey = aReader.ReadString();
                    aTapes[aKey] = aReader.ReadBytes(aReader.ReadInt32());
                }
            }
            return aTapes;
        });

    private const string Magic = "occtnet-native-tape-1";

    // ---------------------------------------------------------------------------------------------------------------
    // A test's tape

    internal sealed class Session(string theFile, string theKey, string? theBaseKey = null)
    {
        public string File { get; } = theFile;
        public string Key { get; } = theKey;
        public string BaseKey { get; } = theBaseKey ?? theKey;
        private TapeReader? myReader;
        private byte[]? myBytes;
        private readonly Lock myLock = new();
        private int myCalls;
        private int myIds;
        private uint myRunning = 2166136261;

        // the calls and values passed over, not compared (SkipRecorded, the rest of a known item's recorded steps)
        private int myPassedOver;

        // the calls and values a known item's body made past its divergence, answered without native (Item)
        private int myAnsweredPast;

        /// <summary>
        /// Plan 3.2's second level (Kerf unit 10H3): the calls are checked to be the ones recorded, not that their
        /// arguments are the same; the reason is written in the test and in a decision.
        /// </summary>
        public string? OtherArgumentsReason { get; set; }

        /// <summary>A budgeted loop's decision for an item, read back.</summary>
        public bool Take()
        {
            lock (myLock)
            {
                if (IsPastDivergence)
                {
                    Refuse("a budgeted loop's item past its divergence");
                }
                TapeReader.Mark aMark = Reader.Here;
                string? aStep = myItem is not null && AtItemEnd(aMark) ? null : Reader.String();
                if (aStep != "take" && myItem is not null)
                {
                    Reader.Back(aMark);
                    BeginPast($"a budgeted loop's item where the recording has {aStep ?? "its item's end"}");
                    Refuse("a budgeted loop's item past its divergence");
                }
                if (aStep != "take")
                {
                    throw new InvalidOperationException($"{File}.{Key}: a budgeted loop's item, where the recording has {aStep}");
                }
                return Reader.Byte() != 0;
            }
        }

        /// <summary>The next object's number.</summary>
        public int NextId() => Interlocked.Increment(ref myIds);

        private byte[] Bytes
        {
            get
            {
                if (myBytes is null)
                {
                    if (!Load(File).TryGetValue(Key, out byte[]? aBytes))
                    {
                        throw new InvalidOperationException($"No recording of native OCCT for {File}.{Key}: the recordings can't be "
                                                            + "made again since native OCCT went (unit 10B; kernel/docs/oracle-testing.md)");
                    }
                    myBytes = aBytes;
                }
                return myBytes;
            }
        }

        private TapeReader Reader => myReader ??= new TapeReader(Bytes, NextId);

        // The known item running (Item), the step it diverged at (0 before) and how, its snapshot's entries made, those
        // expected (null while recording one), the differences from them, whether any entry differed from native's
        // answer to the same question, and why it is refused, if it is
        private KnownItemOf? myItem;
        private bool myDiscovering;
        private int myDivergedAt;
        private string? myDivergence;
        private int myAnsweredInItem;
        private readonly List<string> myEntries = [];
        private List<string>? myExpected;
        private readonly List<string> myMismatches = [];
        private bool myDiffersFromNative;
        private string? myRefusal;

        // the test's snapshot (item to entries), loaded once; those written with KERF_TAPE_SNAPSHOT; the comparisons made
        private Dictionary<string, List<string>>? mySnapshot;
        private bool mySnapshotLoaded;
        private readonly List<(string Item, List<string> Entries)> myWritten = [];
        private int mySnapshotComparisons;

        /// <summary>Whether a known item is running (<see cref="Tape.PortOnly(string, string, string, bool)"/>).</summary>
        public bool IsInKnownItem => myItem is not null;

        /// <summary>Whether the known item running has diverged from the recording: native is no longer asked.</summary>
        public bool IsPastDivergence => myItem is not null && myDivergedAt > 0;

        /// <summary>
        /// One comparison of the running known item, made with its snapshot (<see cref="Tape.PortOnly(string, string,
        /// string, bool)"/>): its entry is the port's value, and native's where native was asked the same question and
        /// answered otherwise.
        /// </summary>
        public void Snapshot(string theWhat, string thePort, string theNative, bool isSame)
        {
            lock (myLock)
            {
                bool isNative = !isSame && myDivergedAt == 0;
                myDiffersFromNative |= isNative;
                AddEntry(isNative ? $"{theWhat}: port {thePort}; native {theNative}" : $"{theWhat}: port {thePort}");
            }
        }

        // An entry of the running known item's snapshot: recorded, or compared exactly with the one at its place
        private void AddEntry(string theEntry)
        {
            int anIndex = myEntries.Count;
            myEntries.Add(theEntry);
            mySnapshotComparisons++;
            if (myExpected is null)
            {
                return;
            }
            string? anExpected = anIndex < myExpected.Count ? myExpected[anIndex] : null;
            if (anExpected != theEntry)
            {
                myMismatches.Add(anExpected is null
                    ? $"comparison {anIndex + 1}, beyond the snapshot's {myExpected.Count}: \"{theEntry}\""
                    : $"comparison {anIndex + 1}: the snapshot has \"{anExpected}\", the port now \"{theEntry}\"");
            }
        }

        // Whether the step at theStep is past the end of the running known item's recording
        private bool AtItemEnd(TapeReader.Mark theStep) => Reader.AtEnd || theStep.Position >= myItem!.End.Position;

        // The known item's divergence, at the step after the last one read: noted with the whole running check of the
        // port's arguments to native, which covers every argument given to it up to there (each step records one byte of
        // it only). From here native is no longer asked
        private void BeginPast(string theWhat)
        {
            myDivergedAt = myCalls + 1;
            myDivergence = theWhat;
            AddEntry(string.Create(System.Globalization.CultureInfo.InvariantCulture,
                                   $"tape: diverges at step {myDivergedAt}, {theWhat}; the arguments' running check {myRunning:X8}"));
        }

        // Tape.NeedsNative: the body needs native's own answer past the divergence, and has only a stand-in
        [System.Diagnostics.CodeAnalysis.DoesNotReturn]
        public void RefuseNeedsNative(string theWhat)
        {
            lock (myLock)
            {
                Refuse(theWhat);
            }
        }

        // The body can't go on without native's answers: the item is refused (EndKnownItem says why, whatever the body did
        // with the exception)
        [System.Diagnostics.CodeAnalysis.DoesNotReturn]
        private void Refuse(string theWhat)
        {
            myRefusal ??= theWhat;
            throw new KnownItemRefusedException($"{File}.{Key}: the known item {myItem?.Item} is refused: {theWhat}");
        }

        // the test's known items, by name, and those met
        private readonly Dictionary<string, KnownItemOf> myKnownItems = new(StringComparer.Ordinal);
        private readonly HashSet<string> myKnownItemsMet = new(StringComparer.Ordinal);

        public void KnownItem(KnownItemOf theItem)
        {
            if (string.IsNullOrWhiteSpace(theItem.Reason) || theItem.End.Calls < myCalls || !myKnownItems.TryAdd(theItem.Item, theItem))
            {
                throw new InvalidOperationException($"{File}.{Key}: the known item {theItem.Item} has no reason, ends before a call already made, "
                                                    + "or is listed twice");
            }
        }

        // Whether theItem is a known one, which then runs in port-only mode
        public bool StartItem(string theItem, out KnownItemOf? theKnown)
        {
            lock (myLock)
            {
                if (!myKnownItems.TryGetValue(theItem, out theKnown))
                {
                    if (s_discover is null || !s_discover.TryGetValue(File + "." + Key + "\t" + theItem, out TapePoint anEnd))
                    {
                        return false;
                    }
                    theKnown = new KnownItemOf(theItem, anEnd, "discovered (KERF_TAPE_DISCOVER)");
                    myDiscovering = true;
                }
                else if (myCalls > theKnown.End.Calls)
                {
                    throw new InvalidOperationException($"{File}.{Key}: the known item {theItem} starts after call {myCalls}, past its "
                                                        + $"recorded end at call {theKnown.End.Calls}");
                }
                if (!mySnapshotLoaded)
                {
                    mySnapshot = s_snapshot ? null : LoadSnapshot(File, Key);
                    mySnapshotLoaded = true;
                }
                myItem = theKnown;
                myDivergedAt = 0;
                myDivergence = null;
                myAnsweredInItem = 0;
                myEntries.Clear();
                myMismatches.Clear();
                myDiffersFromNative = false;
                myRefusal = null;
                myExpected = s_snapshot || myDiscovering ? null
                             : mySnapshot?.GetValueOrDefault(theItem)
                               ?? throw new InvalidOperationException(
                                   $"{File}.{Key}: the known item {theItem} has no snapshot (Recorded/Snapshots/{SnapshotName(File, Key)}.txt): "
                                   + "record it with KERF_TAPE_SNAPSHOT=1 and review it in its commit (decision 5006)");
                return true;
            }
        }

        // After a known item's body: its tape is noted (diverged and where, ended short, or as recorded), its recorded
        // steps passed over to its end, where the replay takes up again, and its snapshot checked. Fails if the body was
        // refused or threw, if the snapshot differs, or if the item agrees with native's recording throughout. Returns the
        // item's end, or null for an item discovered as recorded
        public TapePoint? EndKnownItem(KnownItemOf theKnown, Exception? theThrown)
        {
            lock (myLock)
            {
                try
                {
                    return EndKnownItemCore(theKnown, theThrown);
                }
                finally
                {
                    myItem = null;
                    myDivergedAt = 0;
                    myDiscovering = false;
                    myExpected = null;
                }
            }
        }

        private TapePoint? EndKnownItemCore(KnownItemOf theKnown, Exception? theThrown)
        {
            string aWhere = $"{File}.{Key}: the known item {theKnown.Item}";
            if (myRefusal is not null)
            {
                throw new InvalidOperationException(
                    $"{aWhere} is refused: past its divergence at step {myDivergedAt} ({myDivergence}), its body needs native's answers to go on "
                    + $"({myRefusal}), and native can't be run here; compare it otherwise (decision 5006)", theThrown);
            }
            if (theThrown is not null)
            {
                if (myDivergedAt == 0)
                {
                    System.Runtime.ExceptionServices.ExceptionDispatchInfo.Capture(theThrown).Throw();
                }
                throw new InvalidOperationException(
                    $"{aWhere} threw past its divergence at step {myDivergedAt} ({myDivergence}), in its body's own code, where native's "
                    + $"answers only keep it going: {theThrown.GetType().Name}: {theThrown.Message}", theThrown);
            }
            TapePoint anEnd = theKnown.End;
            TapeReader aReader = Reader;
            bool isAsRecorded = false;
            if (myDivergedAt > 0)
            {
                AddEntry(string.Create(System.Globalization.CultureInfo.InvariantCulture,
                                       $"tape: its body ends after {myAnsweredInItem} calls past its divergence; the arguments' running check {myRunning:X8}"));
            }
            else if (aReader.Here.Position == anEnd.Position && myCalls == anEnd.Calls && myRunning == anEnd.Running)
            {
                isAsRecorded = true;
                AddEntry($"tape: replays as recorded, to step {myCalls}");
            }
            else if (aReader.Here.Position == anEnd.Position)
            {
                AddEntry(string.Create(System.Globalization.CultureInfo.InvariantCulture,
                                       $"tape: replays the recording's item to step {myCalls}, with other arguments; the arguments' running check {myRunning:X8}"));
            }
            else
            {
                AddEntry(string.Create(System.Globalization.CultureInfo.InvariantCulture,
                                       $"tape: ends short of the recording's item, after step {myCalls}; the arguments' running check {myRunning:X8}"));
            }
            while (aReader.Here.Position < anEnd.Position)
            {
                SkipStep(aReader);
            }
            if (aReader.Here.Position != anEnd.Position || myCalls != anEnd.Calls)
            {
                throw new InvalidOperationException($"{aWhere} ends at call {anEnd.Calls}, byte {anEnd.Position}; passing over its steps came "
                                                    + $"to call {myCalls}, byte {aReader.Here.Position}");
            }
            myRunning = anEnd.Running;
            myIds = anEnd.Ids;
            myKnownItemsMet.Add(theKnown.Item);
            bool isGone = isAsRecorded && !myDiffersFromNative;
            if (myDiscovering)
            {
                if (!isGone)
                {
                    WriteDiscovered(theKnown);
                }
                return isGone ? null : anEnd;
            }
            if (isGone)
            {
                throw new InvalidOperationException(
                    $"{aWhere} replays as recorded and agrees with native's recording in every comparison: the difference has gone, so the "
                    + "known item should too (decision 5006)");
            }
            if (myExpected is null)
            {
                myWritten.Add((theKnown.Item, [.. myEntries]));
                return anEnd;
            }
            if (myMismatches.Count > 0 || myEntries.Count != myExpected.Count)
            {
                throw new InvalidOperationException(
                    $"{aWhere}'s snapshot of the port's own values differs (decision 5006): {myEntries.Count} comparisons made, "
                    + $"{myExpected.Count} in the snapshot, {myMismatches.Count} differing: {string.Join("; ", myMismatches.Take(5))}"
                    + (myEntries.Count < myExpected.Count ? $"; the first not made: \"{myExpected[myEntries.Count]}\"" : "")
                    + ". A change made on purpose is recorded again with KERF_TAPE_SNAPSHOT=1, and its diff reviewed in its commit");
            }
            return anEnd;
        }

        // KERF_TAPE_DISCOVER: an item found to differ from native's recording, with its end point, to list it (Tape.Item)
        private void WriteDiscovered(KnownItemOf theItem)
        {
            if (s_coverage is null)
            {
                return;
            }
            TapePoint anEnd = theItem.End;
            AppendLine(s_coverage, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"DISCOVERED\t{File}.{Key}\t{theItem.Item}\tnew TapePoint({anEnd.Calls}, {anEnd.Position}, {anEnd.Running}, {anEnd.Ids}, {anEnd.Draws})"));
        }

        // KERF_TAPE_POINTS: an item's end point, to list it as known (Tape.Item)
        public void WritePoint(string theItem, IDraws? theDraws)
        {
            if (s_points is null)
            {
                return;
            }
            lock (myLock)
            {
                AppendLine(s_points, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                                                   $"{File}.{Key}\t{theItem}\tnew TapePoint({myCalls}, {Reader.Here.Position}, {myRunning}, {myIds}, {theDraws?.Draws ?? 0})"));
            }
        }

        public void Finish(bool theCheck = true)
        {
            if (s_coverage is not null && myReader is not null)
            {
                // the calls the recording holds: those read, and the rest counted by reading on, then going back
                int aRead = myCalls, aPassed = myPassedOver, anIds = myIds;
                TapeReader.Mark aHere = myReader.Here;
                while (!myReader.AtEnd)
                {
                    SkipStep(myReader);
                }
                int aTotal = myCalls;
                myReader.Back(aHere);
                (myCalls, myPassedOver, myIds) = (aRead, aPassed, anIds);
                int aCompared = aRead - aPassed;
                AppendLine(s_coverage, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                                                     $"{File}.{Key}\tcompared {aCompared} of {aTotal} recorded calls and values ({100.0 * aCompared / Math.Max(1, aTotal):F1}%), "
                                                     + $"{aPassed} passed over, {myAnsweredPast} answered past a known item's divergence without native, "
                                                     + $"{myKnownItemsMet.Count} known items, {mySnapshotComparisons} snapshot comparisons"));
            }
            if (s_snapshot && theCheck && myWritten.Count > 0)
            {
                WriteSnapshot(File, Key, myWritten);
            }
            if (theCheck)
            {
                string[] aMissed = [.. myKnownItems.Keys.Where(k => !myKnownItemsMet.Contains(k)).Order(StringComparer.Ordinal)];
                if (aMissed.Length > 0)
                {
                    throw new InvalidOperationException($"{File}.{Key}: known items not reached: {string.Join("; ", aMissed)}");
                }
                // a test whose known items never loaded its snapshot (it lists none, or none ran) still has it read here,
                // so an orphan file, or one whose last known item has gone, fails instead of lying unread (review 4's note)
                if (!mySnapshotLoaded && !s_snapshot)
                {
                    mySnapshot = LoadSnapshot(File, Key);
                    mySnapshotLoaded = true;
                    if (mySnapshot is not null && myKnownItems.Count == 0)
                    {
                        throw new InvalidOperationException($"{File}.{Key}: Recorded/Snapshots/{SnapshotName(File, Key)}.txt is a snapshot of a "
                                                            + "test that lists no known items: delete it (decision 5006)");
                    }
                }
                string[] aStale = [.. (mySnapshot?.Keys ?? Enumerable.Empty<string>()).Where(k => !myKnownItems.ContainsKey(k)).Order(StringComparer.Ordinal)];
                if (aStale.Length > 0)
                {
                    throw new InvalidOperationException($"{File}.{Key}: the snapshot holds items no longer known: {string.Join("; ", aStale)}: "
                                                        + "record it again with KERF_TAPE_SNAPSHOT=1");
                }
            }
            if (theCheck && myReader is not null && !myReader.AtEnd)
            {
                throw new InvalidOperationException($"{File}.{Key}: the test made {myCalls} native calls, fewer than recorded");
            }
        }

        public void SkipRecorded(int theLastCall, uint theRunning, string theReason)
        {
            lock (myLock)
            {
                if (string.IsNullOrWhiteSpace(theReason) || theLastCall < myCalls)
                {
                    throw new InvalidOperationException($"{File}.{Key}: no reason, or call {theLastCall} already made");
                }
                TapeReader aReader = Reader;
                while (myCalls < theLastCall)
                {
                    if (aReader.AtEnd)
                    {
                        throw new InvalidOperationException($"{File}.{Key}: the recording ends at call {myCalls}, before {theLastCall}");
                    }
                    SkipStep(aReader);
                }
                myRunning = theRunning;
            }
        }

        // Reads and drops one recorded step, as a replay of it would have read it (its strings and its objects' numbers):
        // a budgeted loop's decision, a value (each recorded value is one tagged value), or a call
        private void SkipStep(TapeReader theReader)
        {
            string aStep = theReader.String()!;
            if (aStep == "take")
            {
                theReader.Byte();
                return;
            }
            myCalls++;
            myPassedOver++;
            if (aStep.StartsWith("value ", StringComparison.Ordinal))
            {
                theReader.String();
                theReader.Value();
                return;
            }
            byte aHeader = theReader.Byte();
            theReader.Byte();
            if ((aHeader & 1) != 0)
            {
                theReader.Exception();
                return;
            }
            if (aStep.Contains("..ctor(", StringComparison.Ordinal))
            {
                NextId(); // as New numbers the object it made
            }
            for (int i = 0; i < aHeader >> 2; i++)
            {
                theReader.Value();
            }
            if ((aHeader & 2) != 0)
            {
                int aFiles = theReader.Int();
                for (int i = 0; i < aFiles; i++)
                {
                    theReader.Int();
                    theReader.Value();
                }
            }
        }

        public object?[] Call(NativeHandle? theSelf, string theSignature, object?[] theArgs)
        {
            lock (myLock)
            {
                // a running hash of every call's arguments, of which each step keeps a byte: a difference in arguments
                // shows at once, or a few calls later
                myRunning = (myRunning ^ ArgHash(theSelf, theArgs)) * 16777619;
                if (IsPastDivergence)
                {
                    return Answer(theSignature, theArgs);
                }
                myCalls++;
                byte aCheck = (byte)(myRunning ^ (myRunning >> 8) ^ (myRunning >> 16) ^ (myRunning >> 24));
                return Replay(theSignature, theArgs, aCheck);
            }
        }

        // A step: the member, a header byte (bit 0: it threw; bit 1: it wrote files; the rest: how many results), the
        // arguments' check byte, then the results (tagged values) or the exception, then the files written.

        private object?[] Replay(string theSignature, object?[] theArgs, byte theCheck)
        {
            TapeReader aReader = Reader;
            if (myItem is not null && AtItemEnd(aReader.Here))
            {
                // a known item asks more than the recording's item holds: it diverges here
                myCalls--;
                BeginPast($"native call {theSignature} where the recording's item has ended");
                return Answer(theSignature, theArgs);
            }
            if (aReader.AtEnd)
            {
                throw new InvalidOperationException($"{File}.{Key}: native call {myCalls} ({theSignature}) wasn't recorded: the test makes more calls than it did");
            }
            TapeReader.Mark aStep = aReader.Here;
            string aRecorded = aReader.String()!;
            byte aHeader = aRecorded == "take" ? (byte)0 : aReader.Byte();
            byte aCheck = aRecorded == "take" ? (byte)0 : aReader.Byte();
            bool isOther = aRecorded != theSignature || (aCheck != theCheck && OtherArgumentsReason is null);
            if (isOther && myItem is not null)
            {
                // a known item's divergence: native is no longer asked
                aReader.Back(aStep);
                myCalls--;
                BeginPast(aRecorded == theSignature ? $"native call {theSignature} with other arguments" : $"native call {theSignature} where the recording has {aRecorded}");
                return Answer(theSignature, theArgs);
            }
            if (isOther)
            {
                throw new InvalidOperationException(
                    $"{File}.{Key}: native call {myCalls} is {theSignature}{(aRecorded == theSignature ? " with other arguments (here or a few calls before)" : "")}; "
                    + $"the recording has {aRecorded} here. The port's results feed native's arguments, or the test changed: compare "
                    + "differently (phase10-plan.md 3.2), as native OCCT can't be recorded again");
            }
            return Results(aReader, aHeader, theArgs);
        }

        // A step's results, read after its header and check: thrown if it threw; the files it wrote written again, to the
        // paths of theArgs
        private static object?[] Results(TapeReader theReader, byte theHeader, object?[] theArgs)
        {
            if ((theHeader & 1) != 0)
            {
                throw theReader.Exception();
            }
            var aResults = new object?[theHeader >> 2];
            for (int i = 0; i < aResults.Length; i++)
            {
                aResults[i] = theReader.Value();
            }
            if ((theHeader & 2) != 0)
            {
                int aFiles = theReader.Int();
                for (int i = 0; i < aFiles; i++)
                {
                    int anArg = theReader.Int();
                    byte[] aBytes = (byte[])theReader.Value()!;
                    System.IO.File.WriteAllBytes((string)theArgs[anArg]!, aBytes);
                }
            }
            return aResults;
        }

        // Each member's first answer on the tape, preferably one that neither threw nor gave a null object, where it
        // starts, with the strings met before it (built when a known item first diverges)
        private Dictionary<string, TapeReader.Mark>? myAnswers;
        private IReadOnlyList<string>? myStrings;

        // A call past a known item's divergence, answered without native: with the first answer the recording holds for its
        // member, which keeps the body going and is read by no comparison (a constructor needs none). A member the
        // recording never answers refuses the item, as does a body that asks more than a loop's worth
        private object?[] Answer(string theSignature, object?[] theArgs)
        {
            myAnsweredPast++;
            if (++myAnsweredInItem > MaxAnsweredPast)
            {
                Refuse($"more than {MaxAnsweredPast} native calls past its divergence (a loop that needs native's answers to end)");
            }
            if (!Answers().TryGetValue(theSignature, out TapeReader.Mark aMark))
            {
                if (theSignature.Contains("..ctor(", StringComparison.Ordinal))
                {
                    return [];
                }
                Refuse($"native call {theSignature}, which the recording never answers");
            }
            TapeReader aReader = TapeReader.At(Bytes, aMark, myStrings!, NextId);
            aReader.String();
            byte aHeader = aReader.Byte();
            aReader.Byte();
            return Results(aReader, aHeader, theArgs);
        }

        private Dictionary<string, TapeReader.Mark> Answers()
        {
            if (myAnswers is not null)
            {
                return myAnswers;
            }
            var anAnswers = new Dictionary<string, TapeReader.Mark>(StringComparer.Ordinal);
            var aGood = new HashSet<string>(StringComparer.Ordinal);
            var aScan = new TapeReader(Bytes, static () => 0);
            while (!aScan.AtEnd)
            {
                TapeReader.Mark aMark = aScan.Here;
                string aStep = aScan.String()!;
                bool isGood;
                if (aStep == "take")
                {
                    aScan.Byte();
                    continue;
                }
                if (aStep.StartsWith("value ", StringComparison.Ordinal))
                {
                    aScan.String();
                    isGood = aScan.Value() is not null;
                }
                else
                {
                    byte aHeader = aScan.Byte();
                    aScan.Byte();
                    isGood = (aHeader & 1) == 0;
                    if (!isGood)
                    {
                        aScan.Exception();
                    }
                    else
                    {
                        for (int i = 0; i < aHeader >> 2; i++)
                        {
                            isGood &= aScan.Value() is not null;
                        }
                        if ((aHeader & 2) != 0)
                        {
                            int aFiles = aScan.Int();
                            for (int i = 0; i < aFiles; i++)
                            {
                                aScan.Int();
                                aScan.Value();
                            }
                        }
                    }
                }
                if (!aGood.Contains(aStep) && (isGood || !anAnswers.ContainsKey(aStep)))
                {
                    anAnswers[aStep] = aMark;
                    if (isGood)
                    {
                        aGood.Add(aStep);
                    }
                }
            }
            myStrings = aScan.Strings;
            return myAnswers = anAnswers;
        }

        /// <summary>A recorded value.</summary>
        public T Value<T>(string theWhat, Func<TapeReader, T> theRead)
        {
            lock (myLock)
            {
                if (IsPastDivergence)
                {
                    return AnswerValue(theWhat, theRead);
                }
                myCalls++;
                TapeReader.Mark aStep = Reader.Here;
                string? aRecorded = myItem is not null && AtItemEnd(aStep) ? null : Reader.AtEnd ? null : Reader.String();
                if (aRecorded != "value " + theWhat && myItem is not null)
                {
                    Reader.Back(aStep);
                    myCalls--;
                    BeginPast($"the value {theWhat} where the recording has {aRecorded ?? "its item's end"}");
                    return AnswerValue(theWhat, theRead);
                }
                if (aRecorded != "value " + theWhat)
                {
                    throw new InvalidOperationException($"{File}.{Key}: step {myCalls} is the value {theWhat}; the recording has {aRecorded} here");
                }
                string? anEnd = Reader.String();
                if (anEnd != "value end " + theWhat)
                {
                    throw new InvalidOperationException($"{File}.{Key}: the value {theWhat} isn't where the recording has it ({anEnd})");
                }
                return theRead(Reader);
            }
        }

        // A recorded value past a known item's divergence: the first the recording holds under its name (Answer)
        private T AnswerValue<T>(string theWhat, Func<TapeReader, T> theRead)
        {
            myAnsweredPast++;
            if (++myAnsweredInItem > MaxAnsweredPast)
            {
                Refuse($"more than {MaxAnsweredPast} native calls past its divergence (a loop that needs native's answers to end)");
            }
            if (!Answers().TryGetValue("value " + theWhat, out TapeReader.Mark aMark))
            {
                Refuse($"the value {theWhat}, which the recording never holds");
            }
            TapeReader aReader = TapeReader.At(Bytes, aMark, myStrings!, NextId);
            aReader.String();
            aReader.String();
            return theRead(aReader);
        }

        /// <summary>
        /// The arguments' hash: numbers to the bit, strings by text, rooted paths by their file's content (temporary names
        /// change from run to run), facade objects by their number on the tape.
        /// </summary>
        private static uint ArgHash(NativeHandle? theSelf, object?[] theArgs)
        {
            var aHash = new Fnv();
            aHash.Add(theSelf?.Id ?? 0);
            foreach (object? anArg in theArgs)
            {
                Add(ref aHash, anArg);
            }
            return aHash.Value;
        }

        private static void Add(ref Fnv theHash, object? theArg)
        {
            switch (theArg)
            {
                case null:
                    theHash.Add(-1L);
                    break;
                case NativeHandle aHandle:
                    theHash.Add(aHandle.Id);
                    break;
                case string aText when IsPath(aText):
                    theHash.Add(System.IO.File.Exists(aText) ? "file " + Convert.ToHexString(System.Security.Cryptography.SHA256.HashData(FileContent(aText)))
                                : Directory.Exists(aText) ? "directory" : "no file");
                    break;
                case string aText:
                    theHash.Add(aText);
                    break;
                case bool b:
                    theHash.Add(b ? 1L : 0L);
                    break;
                case double d:
                    theHash.Add(BitConverter.DoubleToInt64Bits(d));
                    break;
                case float f:
                    theHash.Add(BitConverter.SingleToInt32Bits(f));
                    break;
                case System.Enum e:
                    theHash.Add(Convert.ToInt64(e));
                    break;
                case int or long or ulong or byte or short:
                    theHash.Add(Convert.ToInt64(theArg));
                    break;
                case System.Collections.IEnumerable aSequence:
                    long aCount = 0;
                    foreach (object? anItem in aSequence)
                    {
                        Add(ref theHash, anItem);
                        aCount++;
                    }
                    theHash.Add(aCount);
                    break;
                default:
                    theHash.Add(theArg.ToString() ?? "");
                    break;
            }
        }
    }

    /// <summary>A file's content as an argument: a STEP file as native wrote it, with its FILE_NAME (its time stamp) left out.</summary>
    private static byte[] FileContent(string thePath)
    {
        byte[] aBytes = System.IO.File.ReadAllBytes(thePath);
        if (aBytes.Length > 12 && Encoding.ASCII.GetString(aBytes, 0, 12) == "ISO-10303-21")
        {
            string aText = global::Kerf.Tests.Shared.NativeStepText.Of(Encoding.Latin1.GetString(aBytes));
            return Encoding.Latin1.GetBytes(aText.Replace("FILE_NAME(...);", "FILE_NAME();", StringComparison.Ordinal));
        }
        return aBytes;
    }

    /// <summary>Whether a string argument names a file: rooted, with a separator.</summary>
    private static bool IsPath(string theText)
        => theText.Length > 3 && theText.Length < 400 && theText.IndexOfAny(['\n', '\r']) < 0 && Path.IsPathFullyQualified(theText);

    private struct Fnv()
    {
        public uint Value = 2166136261;

        public void Add(long theValue)
        {
            for (int i = 0; i < 8; i++)
            {
                Value = (Value ^ (byte)(theValue >> (8 * i))) * 16777619;
            }
        }

        public void Add(string theText)
        {
            foreach (char c in theText)
            {
                Value = (Value ^ c) * 16777619;
            }
            Add(theText.Length);
        }
    }
}

/// <summary>The base of the facade's objects: its number on the tape (its identity in arguments).</summary>
public abstract class NativeHandle : IDisposable
{
    protected NativeHandle(Tape.Made theMade) => Id = theMade.Id;

    /// <summary>The object's number on its test's tape.</summary>
    public int Id { get; }

    /// <summary>Nothing to release: the tests dispose the facade's objects as they disposed native ones.</summary>
    public void Dispose() => GC.SuppressFinalize(this);
}

/// <summary>An exception native OCCT threw (Kerf.Modeling.Occt's OcctException), replayed.</summary>
public sealed class OcctException(string theOcctType, string theOcctMessage, string? theOperation, string theMessage) : Exception(theMessage)
{
    /// <summary>As the test raises one itself (Kerf.Modeling.Occt's constructor).</summary>
    public OcctException(string theOcctType, string theMessage)
        : this(theOcctType, theMessage, null, theMessage.Length > 0 ? $"{theOcctType}: {theMessage}" : theOcctType)
    {
    }

    public string OcctType { get; } = theOcctType;

    public string OcctMessage { get; } = theOcctMessage;

    public string? Operation { get; } = theOperation;

    public bool IsFault => OcctType.StartsWith("OSD_Exception", StringComparison.Ordinal) || OcctType == "unknown";
}

/// <summary>Reads a tape; <paramref name="theNextId"/> numbers the facade objects it reads (its session's).</summary>
public sealed class TapeReader(byte[] theBytes, Func<int> theNextId)
{
    private int myPos;
    private readonly List<string> myStrings = [];

    internal bool AtEnd => myPos >= theBytes.Length;

    /// <summary>A place on the tape: the bytes read, and the strings met so far (a string is written once, then referred to).</summary>
    internal readonly record struct Mark(int Position, int Strings);

    /// <summary>Where the reader is.</summary>
    internal Mark Here => new(myPos, myStrings.Count);

    /// <summary>The strings met so far, in order.</summary>
    internal IReadOnlyList<string> Strings => myStrings;

    /// <summary>A reader at <paramref name="theMark"/>, knowing the strings met before it (<paramref name="theStrings"/>, those of a reader that passed it).</summary>
    internal static TapeReader At(byte[] theBytes, Mark theMark, IReadOnlyList<string> theStrings, Func<int> theNextId)
    {
        var aReader = new TapeReader(theBytes, theNextId) { myPos = theMark.Position };
        aReader.myStrings.AddRange(theStrings.Take(theMark.Strings));
        return aReader;
    }

    /// <summary>Goes back to <paramref name="theMark"/>, forgetting the strings met since.</summary>
    internal void Back(Mark theMark)
    {
        myPos = theMark.Position;
        myStrings.RemoveRange(theMark.Strings, myStrings.Count - theMark.Strings);
    }

    internal byte Byte() => theBytes[myPos++];

    internal uint UInt32()
    {
        uint aValue = BitConverter.ToUInt32(theBytes, myPos);
        myPos += 4;
        return aValue;
    }

    public long Long()
    {
        ulong aValue = 0;
        for (int aShift = 0; ; aShift += 7)
        {
            byte b = theBytes[myPos++];
            aValue |= (ulong)(b & 0x7F) << aShift;
            if (b < 0x80)
            {
                break;
            }
        }
        return (long)(aValue >> 1) ^ -(long)(aValue & 1);
    }

    public int Int() => (int)Long();

    public string? String()
    {
        int aTag = Int();
        if (aTag == 0)
        {
            return null;
        }
        if (aTag >= 2)
        {
            return myStrings[aTag - 2];
        }
        int aLength = Int();
        string aText = Encoding.UTF8.GetString(theBytes, myPos, aLength);
        myPos += aLength;
        myStrings.Add(aText);
        return aText;
    }

    private T[] Raw<T>() where T : unmanaged
    {
        int aCount = Int();
        var aValues = new T[aCount];
        int aBytes = aCount * System.Runtime.CompilerServices.Unsafe.SizeOf<T>();
        theBytes.AsSpan(myPos, aBytes).CopyTo(System.Runtime.InteropServices.MemoryMarshal.AsBytes(aValues.AsSpan()));
        myPos += aBytes;
        return aValues;
    }

    public object? Value()
    {
        byte aTag = Byte();
        return aTag switch
        {
            0 => null,
            1 => Byte() != 0,
            2 => Int(),
            3 => Long(),
            4 => Raw<ulong>()[0],
            5 => Raw<double>()[0],
            6 => Raw<float>()[0],
            7 => String(),
            8 => Facade.Create(String()!, theNextId()),
            9 => Raw<byte>(),
            10 => Raw<int>(),
            11 => Raw<long>(),
            12 => Raw<double>(),
            13 => Raw<float>(),
            14 => Enumerable.Range(0, Int()).Select(_ => Value()).ToArray(),
            15 => Byte(),
            _ => throw new InvalidDataException($"A bad tag {aTag} on the tape"),
        };
    }

    /// <summary>A facade object (or null), as recorded.</summary>
    public T? Object<T>() where T : class => (T?)Value();

    internal Exception Exception()
    {
        string aType = String()!;
        string aMessage = String()!;
        string anOcctType = String()!;
        string anOcctMessage = String()!;
        string? anOperation = String();
        return Make(aType, aMessage, anOcctType, anOcctMessage, anOperation);
    }

    internal static Exception Make(string theType, string theMessage, string theOcctType, string theOcctMessage, string? theOperation)
    {
        if (theType == "Build123d.Occt.OcctException")
        {
            return new OcctException(theOcctType, theOcctMessage, theOperation, theMessage);
        }
        Type? aType = typeof(object).Assembly.GetType(theType);
        if (aType is not null && typeof(Exception).IsAssignableFrom(aType)
            && aType.GetConstructor([typeof(string)]) is { } aCtor)
        {
            return (Exception)aCtor.Invoke([theMessage]);
        }
        return new InvalidOperationException($"{theType}: {theMessage}");
    }
}

/// <summary>Where a known item's body can't go on without native's answers (<see cref="Tape.Item"/>).</summary>
public sealed class KnownItemRefusedException(string theMessage) : Exception(theMessage);

/// <summary>Starts and ends each test's tape (<see cref="Tape"/>).</summary>
[AttributeUsage(AttributeTargets.Assembly | AttributeTargets.Class | AttributeTargets.Method)]
public sealed class NativeTapeAttribute : BeforeAfterTestAttribute
{
    public override void Before(MethodInfo methodUnderTest) => Tape.Begin(methodUnderTest);

    public override void After(MethodInfo methodUnderTest) => Tape.End(true);
}
