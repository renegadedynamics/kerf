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

    /// <summary>Whether <paramref name="theException"/> is, or holds, the running test's known divergence.</summary>
    public static bool IsKnownDivergence(Exception theException) => theException switch
    {
        KnownDivergenceException => true,
        AggregateException anAggregate => anAggregate.InnerExceptions.Count > 0 && anAggregate.InnerExceptions.All(IsKnownDivergence),
        TargetInvocationException { InnerException: { } anInner } => IsKnownDivergence(anInner),
        _ => false,
    };

    /// <summary>
    /// One item of a test's loop of independent items (a pair of shapes, a face, a case): its body runs and compares as
    /// before, unless the item is listed as known to diverge (<see cref="KnownItem"/>). A known item runs up to its listed
    /// divergence, which must come at the call listed. Past it, the item's body goes on against the recording's item by
    /// member alone: each call recorded there under the member called gives native's recorded results, whatever its
    /// arguments, so the body reaches its own comparisons of the port's results; it stops at the first step that isn't
    /// the one recorded, or at the end of the recording's item. Its remaining recorded steps are then passed over to the
    /// point the recording's item ended (<see cref="TapePoint"/>), and the items after it are compared as before
    /// (decision 5006). <paramref name="theDraws"/> is the random generator the items draw from, set where the
    /// recording's was after the item. <paramref name="theDifferences"/> gives the lists the test collects its
    /// differences from native in: those a known item adds are its own, taken out and checked against those listed with
    /// it, exactly (by hash, as <see cref="KnownDifferences"/> lists them), together with the item's outcome: where it
    /// diverged and where it stopped, each with the whole running check of the port's arguments to native there, what its
    /// body threw past the divergence, and every result of the port's that the test noted (<see cref="Outcome"/>). So a
    /// known item pins the port's own results, not only where it diverges: a changed result fails as an outcome not
    /// listed. With <c>KERF_TAPE_POINTS</c> naming a file, every item's end point is written there as well, to list a
    /// known item from a build whose replay still matches the recording.
    /// </summary>
    public static void Item(string theItem, Action theBody, IDraws? theDraws = null, Func<IEnumerable<List<string>>>? theDifferences = null)
    {
        Session aSession = Current;
        if (!aSession.StartItem(theItem, out KnownItemOf? aKnown))
        {
            theBody();
            aSession.WritePoint(theItem, theDraws);
            return;
        }
        var aBefore = new Dictionary<List<string>, int>(ReferenceEqualityComparer.Instance);
        foreach (List<string> aList in theDifferences?.Invoke() ?? [])
        {
            aBefore[aList] = aList.Count;
        }
        try
        {
            theBody();
        }
        catch (Exception e) when (IsKnownDivergence(e))
        {
        }
        catch (Exception e) when (aSession.IsPastDivergence)
        {
            // native's recorded answers to other questions can lead the test's own code astray: what it then threw is
            // part of the item's outcome, pinned with it
            aSession.Note("its body then threw", $"{e.GetType().Name}: {e.Message.Split('\n')[0].TrimEnd('\r')}", false);
        }
        if (aSession.EndKnownItem(aKnown!) is not ({ } aDiverged, { } anOutcome, bool isPinned))
        {
            return; // KERF_TAPE_DISCOVER: as recorded
        }
        theDraws?.DrawTo(aDiverged.End.Draws);

        // the item's own differences, made before it diverged and past it, and its outcome
        var aMet = new List<string>();
        foreach (List<string> aList in theDifferences?.Invoke() ?? [])
        {
            int aFrom = aBefore.GetValueOrDefault(aList);
            aMet.AddRange(aList.Skip(aFrom));
            aList.RemoveRange(aFrom, aList.Count - aFrom);
        }
        aMet.AddRange(anOutcome);
        if (aDiverged.Reason == Discovered || s_relist)
        {
            aSession.WriteDiscovered(aDiverged, aMet);
            return;
        }
        if (!isPinned)
        {
            throw new InvalidOperationException(
                $"{aSession.File}.{aSession.Key}: the known item {theItem} pins none of the port's results: past its divergence its body "
                + "neither reached its end nor noted a result of the port's (Tape.Outcome), so a changed result would pass unseen (decision 5006)");
        }
        KnownDifferences.Check(null, aMet, aDiverged.Differences.ToDictionary(h => h, _ => aDiverged.Reason, StringComparer.Ordinal));
    }

    /// <summary>
    /// Notes a result of the port's, <paramref name="theText"/> (made only when needed), as part of the running known
    /// item's outcome (<see cref="Item"/>), hashed with its differences, so that the item pins it. Outside a known item
    /// it does nothing. The helpers that turn the port's results into text call it, so every replay's known items pin
    /// the port's results without code of their own.
    /// </summary>
    public static void Outcome(string theWhat, Func<string> theText)
    {
        if (s_holder.Value?.Value is { IsInKnownItem: true } aSession)
        {
            aSession.Note(theWhat, theText(), true);
        }
    }

    /// <summary>A text as an outcome: its lines and the first 16 hex digits of SHA-256 of it, line ends as LF.</summary>
    public static string Digest(string theText)
    {
        string aText = theText.Replace("\r\n", "\n", StringComparison.Ordinal);
        return string.Create(System.Globalization.CultureInfo.InvariantCulture, $"{aText.Count(c => c == '\n')} lines, SHA-256 {KnownDifferences.Hash(aText)}");
    }

    private const string Discovered = "discovered (KERF_TAPE_DISCOVER)";

    // KERF_TAPE_RELIST=1, with KERF_TAPE_COVERAGE: every known item's differences and outcome are written out as
    // KERF_TAPE_DISCOVER writes a discovered item's, to list them again
    private static readonly bool s_relist = Environment.GetEnvironmentVariable("KERF_TAPE_RELIST") == "1";

    /// <summary>
    /// Lists an item of the running test (<see cref="Item"/>) known to diverge from the recording for the recorded reason
    /// <paramref name="theReason"/>: the port's results, changed by a decision of Kerf's, feed native's arguments, so at
    /// native call <paramref name="theDivergesAt"/> (or, where the port's item ends sooner, at the end of its item there)
    /// the call is no longer the one recorded, and native can't be asked again. <paramref name="theEnd"/> is where the
    /// recording's item ended. <paramref name="theDifferences"/> are the hashes (<see cref="KnownDifferences.Hash"/>) of
    /// the differences from native the item finds before it diverges, each to be met. The test fails if the item diverges
    /// elsewhere, or not at all, or isn't reached, or finds a difference not listed, or doesn't find one listed.
    /// </summary>
    public static void KnownItem(string theItem, int theDivergesAt, TapePoint theEnd, string theReason, params string[] theDifferences)
        => Current.KnownItem(new KnownItemOf(theItem, theDivergesAt, theEnd, theReason, theDifferences));

    // KERF_TAPE_POINTS: the file every item's end point is written to (Item)
    private static readonly string? s_points = Environment.GetEnvironmentVariable("KERF_TAPE_POINTS") is { Length: > 0 } p ? p : null;

    // KERF_TAPE_DISCOVER: the end points (KERF_TAPE_POINTS) a build whose replay matched the recording wrote: every item
    // that diverges is then passed over as a known item would be, and written out (DISCOVERED, to KERF_TAPE_COVERAGE's
    // file) to be listed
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

    internal sealed record KnownItemOf(string Item, int DivergesAt, TapePoint End, string Reason, IReadOnlyList<string> Differences);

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
        private readonly Lock myLock = new();
        private int myCalls;
        private int myIds;
        private uint myRunning = 2166136261;

        // the calls and values passed over, not compared (SkipRecorded, known items, the test's known divergence)
        private int myPassedOver;

        // the calls and values a known item replayed past its divergence by member alone (Item), its outcome hashed
        private int myReplayedPast;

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
                ThrowIfStopped("a budgeted loop's item");
                TapeReader.Mark aMark = Reader.Here;
                if (IsPastDivergence && AtItemEnd(aMark))
                {
                    Stop(aMark, false, "a budgeted loop's item past the end of the recording's item");
                }
                string? aStep = Reader.String();
                if (aStep != "take" && Expected(myCalls + 1))
                {
                    BeginPast(myCalls + 1, $"a budgeted loop's item where the recording has {aStep}");
                }
                if (aStep != "take" && IsPastDivergence)
                {
                    Stop(aMark, false, $"a budgeted loop's item where the recording has {aStep}");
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

        private TapeReader Reader
        {
            get
            {
                if (myReader is null)
                {
                    if (!Load(File).TryGetValue(Key, out byte[]? aBytes))
                    {
                        throw new InvalidOperationException($"No recording of native OCCT for {File}.{Key}: the recordings can't be "
                                                            + "made again since native OCCT went (unit 10B; kernel/docs/oracle-testing.md)");
                    }
                    myReader = new TapeReader(aBytes, NextId);
                }
                return myReader;
            }
        }

        // The divergence expected next, a known item's (KnownItem), the known item running, the step it diverged at (0
        // before), whether its replay by member alone past that has stopped, and its outcome (Item)
        private int myDivergesAt;
        private string? myDivergence;
        private bool myDiscovering;
        private KnownItemOf? myItem;
        private int myDivergedAt;
        private bool myStopped;
        private readonly List<string> myOutcome = [];
        private int myResultsNoted;
        private bool myThrew;

        // Whether a step that isn't the one recorded, at call theCall, is the divergence expected
        private bool Expected(int theCall) => myItem is not null && myDivergedAt == 0 && (theCall == myDivergesAt || myDiscovering);

        /// <summary>Whether a known item is running (<see cref="Tape.Outcome"/>).</summary>
        public bool IsInKnownItem => myItem is not null;

        /// <summary>Whether the known item running has diverged (<see cref="Tape.Item"/>).</summary>
        public bool IsPastDivergence => myItem is not null && myDivergedAt > 0;

        /// <summary>
        /// Adds a line to the running known item's outcome: a result of the port's (<paramref name="isResult"/>), or what
        /// its body threw.
        /// </summary>
        public void Note(string theWhat, string theText, bool isResult)
        {
            lock (myLock)
            {
                myOutcome.Add($"{myItem?.Item}: the port's outcome, {theWhat}: {theText}");
                myResultsNoted += isResult ? 1 : 0;
                myThrew |= !isResult;
            }
        }

        // Whether the step at theStep is past the end of the running known item's recording
        private bool AtItemEnd(TapeReader.Mark theStep) => Reader.AtEnd || theStep.Position >= myItem!.End.Position;

        // The known item's divergence, at step theStep: noted with the whole running check of the port's arguments, which
        // covers every argument given to native up to it (each step records one byte of it only)
        private void BeginPast(int theStep, string theWhat)
        {
            myDivergedAt = theStep;
            myOutcome.Add(string.Create(System.Globalization.CultureInfo.InvariantCulture,
                                        $"{myItem!.Item}: diverges at step {theStep}, {theWhat}; the arguments' running check {myRunning:X8}"));
        }

        // Where the replay past the divergence stops: the reader goes back to the step's start, uncounted, for the known
        // item's end to pass over; noted with the running check there, which covers every argument given to native past
        // the divergence
        [System.Diagnostics.CodeAnalysis.DoesNotReturn]
        private void Stop(TapeReader.Mark theStep, bool isCounted, string theWhat)
        {
            Reader.Back(theStep);
            if (isCounted)
            {
                myCalls--;
            }
            myStopped = true;
            myOutcome.Add(string.Create(System.Globalization.CultureInfo.InvariantCulture,
                                        $"{myItem!.Item}: replayed past its divergence to step {myCalls}, then stops at {theWhat}; the arguments' running check {myRunning:X8}"));
            throw new KnownDivergenceException($"{File}.{Key}: the known item {myItem.Item} stops at {theWhat}, past its divergence at step {myDivergedAt} ({myDivergence})");
        }

        // the test's known items, by name, and those met
        private readonly Dictionary<string, KnownItemOf> myKnownItems = new(StringComparer.Ordinal);
        private readonly HashSet<string> myKnownItemsMet = new(StringComparer.Ordinal);

        public void KnownItem(KnownItemOf theItem)
        {
            if (string.IsNullOrWhiteSpace(theItem.Reason) || theItem.DivergesAt <= myCalls || theItem.End.Calls < theItem.DivergesAt - 1
                || theItem.Differences.Distinct(StringComparer.Ordinal).Count() != theItem.Differences.Count || !myKnownItems.TryAdd(theItem.Item, theItem))
            {
                throw new InvalidOperationException($"{File}.{Key}: the known item {theItem.Item} has no reason, a call already made, "
                                                    + "an end before its divergence, or is listed twice");
            }
        }

        // Whether theItem is a known one, which the session then expects to diverge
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
                    theKnown = new KnownItemOf(theItem, 0, anEnd, Discovered, []);
                    myDiscovering = true;
                    myDivergence = null;
                }
                else if (myCalls >= theKnown.DivergesAt)
                {
                    throw new InvalidOperationException($"{File}.{Key}: the known item {theItem} starts after call {myCalls}, "
                                                        + $"past its divergence at {theKnown.DivergesAt}");
                }
                else
                {
                    myDivergesAt = theKnown.DivergesAt;
                    myDivergence = theKnown.Reason;
                }
                myItem = theKnown;
                myDivergedAt = 0;
                myStopped = false;
                myOutcome.Clear();
                myResultsNoted = 0;
                myThrew = false;
                return true;
            }
        }

        // After a known item's body: it must have diverged where listed (or ended there short of the recording's item);
        // the recording's item is then passed over to its end, where the replay takes up again. Returns the item, with
        // the step it diverged at, its outcome, and whether that pins the port's results: some noted, or its body's own
        // comparisons all made past its divergence
        public (KnownItemOf Item, List<string> Outcome, bool IsPinned)? EndKnownItem(KnownItemOf theKnown)
        {
            lock (myLock)
            {
                TapePoint anEnd = theKnown.End;
                if (myDiscovering)
                {
                    myDiscovering = false;
                    if (myDivergedAt == 0 && Reader.Here.Position == anEnd.Position)
                    {
                        myItem = null;
                        myOutcome.Clear();
                        return null; // as recorded
                    }
                    theKnown = theKnown with { DivergesAt = myDivergedAt > 0 ? myDivergedAt : myCalls + 1 };
                }
                if (myDivergedAt == 0)
                {
                    bool isShort = myCalls + 1 == theKnown.DivergesAt && Reader.Here.Position < anEnd.Position;
                    if (!isShort)
                    {
                        throw new InvalidOperationException(
                            $"{File}.{Key}: the known item {theKnown.Item} was to diverge at native call {theKnown.DivergesAt} ({theKnown.Reason}), "
                            + $"and ended at call {myCalls} {(myCalls == anEnd.Calls && myRunning == anEnd.Running ? "as recorded: the difference has gone, so the known item should too" : "otherwise")}");
                    }
                    myOutcome.Add(string.Create(System.Globalization.CultureInfo.InvariantCulture,
                                                $"{theKnown.Item}: ends short of the recording's item, after step {myCalls}; the arguments' running check {myRunning:X8}"));
                }
                else if (!myStopped)
                {
                    myOutcome.Add(string.Create(System.Globalization.CultureInfo.InvariantCulture,
                                                $"{theKnown.Item}: replayed past its divergence to step {myCalls}, where its body ends; the arguments' running check {myRunning:X8}"));
                }
                TapeReader aReader = Reader;
                while (aReader.Here.Position < anEnd.Position)
                {
                    SkipStep(aReader);
                }
                if (aReader.Here.Position != anEnd.Position || myCalls != anEnd.Calls)
                {
                    throw new InvalidOperationException($"{File}.{Key}: the known item {theKnown.Item} ends at call {anEnd.Calls}, byte "
                                                        + $"{anEnd.Position}; passing over its steps came to call {myCalls}, byte {aReader.Here.Position}");
                }
                bool isPinned = myResultsNoted > 0 || (myDivergedAt > 0 && !myStopped && !myThrew);
                myRunning = anEnd.Running;
                myIds = anEnd.Ids;
                myItem = null;
                myDivergedAt = 0;
                myStopped = false;
                myDivergesAt = 0;
                myDivergence = null;
                myKnownItemsMet.Add(theKnown.Item);
                List<string> anOutcome = [.. myOutcome];
                myOutcome.Clear();
                return (theKnown, anOutcome, isPinned);
            }
        }

        // KERF_TAPE_DISCOVER: an item found to diverge, with its differences, to list it (Tape.Item)
        public void WriteDiscovered(KnownItemOf theItem, List<string> theDifferences)
        {
            if (s_coverage is null)
            {
                return;
            }
            TapePoint anEnd = theItem.End;
            var aText = new StringBuilder(string.Create(System.Globalization.CultureInfo.InvariantCulture,
                $"DISCOVERED\t{File}.{Key}\t{theItem.Item}\t{theItem.DivergesAt}\tnew TapePoint({anEnd.Calls}, {anEnd.Position}, {anEnd.Running}, {anEnd.Ids}, {anEnd.Draws})"));
            foreach (string aDifference in theDifferences)
            {
                aText.Append("\n\tDIFF\t").Append(KnownDifferences.Hash(aDifference)).Append('\t').Append(aDifference.Replace("\r\n", "\n", StringComparison.Ordinal).Replace("\n", "\\n", StringComparison.Ordinal));
            }
            AppendLine(s_coverage, aText.ToString());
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

        private void ThrowIfStopped(string theWhat)
        {
            if (myStopped)
            {
                throw new KnownDivergenceException($"{File}.{Key}: {theWhat} after the known item {myItem?.Item} stopped past its divergence at step {myDivergedAt}");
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
                int aCompared = aRead - aPassed - myReplayedPast;
                AppendLine(s_coverage, string.Create(System.Globalization.CultureInfo.InvariantCulture,
                                                     $"{File}.{Key}\tcompared {aCompared} of {aTotal} recorded calls and values ({100.0 * aCompared / Math.Max(1, aTotal):F1}%), "
                                                     + $"{myReplayedPast} replayed past a known divergence by member alone, {aPassed} passed over, "
                                                     + $"{myKnownItemsMet.Count} known items"));
            }
            if (theCheck)
            {
                string[] aMissed = [.. myKnownItems.Keys.Where(k => !myKnownItemsMet.Contains(k)).Order(StringComparer.Ordinal)];
                if (aMissed.Length > 0)
                {
                    throw new InvalidOperationException($"{File}.{Key}: known items not reached: {string.Join("; ", aMissed)}");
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
                ThrowIfStopped($"native call {theSignature}");
                myCalls++;
                // a running hash of every call's arguments, of which each step keeps a byte: a difference in arguments
                // shows at once, or a few calls later
                myRunning = (myRunning ^ ArgHash(theSelf, theArgs)) * 16777619;
                byte aCheck = (byte)(myRunning ^ (myRunning >> 8) ^ (myRunning >> 16) ^ (myRunning >> 24));
                return Replay(theSignature, theArgs, aCheck);
            }
        }

        // A step: the member, a header byte (bit 0: it threw; bit 1: it wrote files; the rest: how many results), the
        // arguments' check byte, then the results (tagged values) or the exception, then the files written.

        private object?[] Replay(string theSignature, object?[] theArgs, byte theCheck)
        {
            TapeReader aReader = Reader;
            if (IsPastDivergence && AtItemEnd(aReader.Here))
            {
                Stop(aReader.Here, true, $"native call {theSignature}, past the end of the recording's item");
            }
            if (aReader.AtEnd)
            {
                if (Expected(myCalls))
                {
                    BeginPast(myCalls, $"native call {theSignature}, past the recording's end");
                    Stop(aReader.Here, true, $"native call {theSignature}, past the recording's end");
                }
                throw new InvalidOperationException($"{File}.{Key}: native call {myCalls} ({theSignature}) wasn't recorded: the test makes more calls than it did");
            }
            TapeReader.Mark aStep = aReader.Here;
            string aRecorded = aReader.String()!;
            byte aHeader = aRecorded == "take" ? (byte)0 : aReader.Byte();
            byte aCheck = aRecorded == "take" ? (byte)0 : aReader.Byte();
            bool isOther = aRecorded != theSignature || (aCheck != theCheck && OtherArgumentsReason is null);
            if (isOther && Expected(myCalls))
            {
                BeginPast(myCalls, aRecorded == theSignature ? $"native call {theSignature} with other arguments" : $"native call {theSignature} where the recording has {aRecorded}");
                if (AtItemEnd(aStep))
                {
                    Stop(aStep, true, $"native call {theSignature}, past the end of the recording's item");
                }
            }
            if (IsPastDivergence)
            {
                // past a known item's divergence: native's recorded results for the call recorded under this member
                if (aRecorded != theSignature)
                {
                    Stop(aStep, true, $"native call {theSignature} where the recording has {aRecorded}");
                }
                myReplayedPast++;
            }
            else if (isOther)
            {
                throw new InvalidOperationException(
                    $"{File}.{Key}: native call {myCalls} is {theSignature}{(aRecorded == theSignature ? " with other arguments (here or a few calls before)" : "")}; "
                    + $"the recording has {aRecorded} here. The port's results feed native's arguments, or the test changed: compare "
                    + "differently (phase10-plan.md 3.2), as native OCCT can't be recorded again");
            }
            if ((aHeader & 1) != 0)
            {
                throw aReader.Exception();
            }
            var aResults = new object?[aHeader >> 2];
            for (int i = 0; i < aResults.Length; i++)
            {
                aResults[i] = aReader.Value();
            }
            if ((aHeader & 2) != 0)
            {
                int aFiles = aReader.Int();
                for (int i = 0; i < aFiles; i++)
                {
                    int anArg = aReader.Int();
                    byte[] aBytes = (byte[])aReader.Value()!;
                    System.IO.File.WriteAllBytes((string)theArgs[anArg]!, aBytes);
                }
            }
            return aResults;
        }

        /// <summary>A recorded value.</summary>
        public T Value<T>(string theWhat, Func<TapeReader, T> theRead)
        {
            lock (myLock)
            {
                ThrowIfStopped($"the value {theWhat}");
                myCalls++;
                TapeReader.Mark aStep = Reader.Here;
                if (IsPastDivergence && AtItemEnd(aStep))
                {
                    Stop(aStep, true, $"the value {theWhat}, past the end of the recording's item");
                }
                string? aRecorded = Reader.AtEnd ? null : Reader.String();
                if (aRecorded != "value " + theWhat && Expected(myCalls))
                {
                    BeginPast(myCalls, $"the value {theWhat} where the recording has {aRecorded}");
                }
                if (aRecorded != "value " + theWhat && IsPastDivergence)
                {
                    Stop(aStep, true, $"the value {theWhat} where the recording has {aRecorded}");
                }
                if (aRecorded != "value " + theWhat)
                {
                    throw new InvalidOperationException($"{File}.{Key}: step {myCalls} is the value {theWhat}; the recording has {aRecorded} here");
                }
                if (IsPastDivergence)
                {
                    myReplayedPast++;
                }
                string? anEnd = Reader.String();
                if (anEnd != "value end " + theWhat)
                {
                    throw new InvalidOperationException($"{File}.{Key}: the value {theWhat} isn't where the recording has it ({anEnd})");
                }
                return theRead(Reader);
            }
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

/// <summary>Where a known item's replay stops at its divergence (<see cref="Tape.KnownItem"/>).</summary>
public sealed class KnownDivergenceException(string theMessage) : Exception(theMessage);

/// <summary>Starts and ends each test's tape (<see cref="Tape"/>).</summary>
[AttributeUsage(AttributeTargets.Assembly | AttributeTargets.Class | AttributeTargets.Method)]
public sealed class NativeTapeAttribute : BeforeAfterTestAttribute
{
    public override void Before(MethodInfo methodUnderTest) => Tape.Begin(methodUnderTest);

    public override void After(MethodInfo methodUnderTest) => Tape.End(true);
}
