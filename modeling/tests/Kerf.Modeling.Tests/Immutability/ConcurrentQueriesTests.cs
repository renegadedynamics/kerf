using System.Collections.Concurrent;
using System.Diagnostics;
using System.Reflection;
using System.Runtime.CompilerServices;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Immutability;

using Kerf.Modeling;

/// <summary>
/// The questions asked of one object from many threads at once get the answers asked one at a time (Swarf's report of 4
/// December 2026). A record works out what it needs to answer <c>Select.Last</c> and <c>Select.New</c> when first asked,
/// so the first questions, asked together, are the ones that race: each round here asks them of a record that hasn't
/// answered yet, on several threads at once. The threads are released together once for a thousand rounds, and before each
/// one they wait a moment for each other: a busy machine takes far longer to release them than to ask. After
/// <see cref="Enough"/> the race stops, though not before <see cref="LeastRounds"/>: a slow machine checks less, and doesn't
/// fail for being slow. <c>KERF_STRESS_THREADS</c> sets the threads (by default the processors, from 2 to 4) and
/// <c>KERF_RACE_ROUNDS</c> the rounds, rounded up to whole thousands, all of which are then done, however long they take
/// together (each thousand still within <see cref="Standstill"/>). With the fault put back, the least rounds caught it in
/// 20 runs of 20, in both tests that race, on a machine with every processor taken.
/// The reflection guard below is the certain gate.
/// </summary>
public class ConcurrentQueriesTests(ITestOutputHelper output)
{
    private const int MostRounds = 40_000, LeastRounds = 20_000, Lap = 1000;

    private static readonly TimeSpan Enough = TimeSpan.FromSeconds(10);

    // With not one lap finished in this long, the race is called off: a thread is stuck, or late (as where the machine
    // slept). In the slowest race seen, among other tests on a machine with every processor taken, a lap took under six
    // seconds
    private static readonly TimeSpan Standstill = TimeSpan.FromMinutes(5);

    private static int Threads =>
        int.TryParse(Environment.GetEnvironmentVariable("KERF_STRESS_THREADS"), out int n) && n > 1 ? n : Math.Clamp(Environment.ProcessorCount, 2, 4);

    private static int? RoundsAsked =>
        int.TryParse(Environment.GetEnvironmentVariable("KERF_RACE_ROUNDS"), out int n) && n > 0 ? n : null;

    // A box with a cylinder through it: of the fused faces, some are the box's, some the cylinder's, some rebuilt
    private static readonly Part Fused = new Box(10, 10, 10) + Placement.Translation(5, 0, 0) * new Cylinder(2, 20);

    /// <summary>
    /// Runs <paramref name="ask"/> on every thread at once, each round on a fresh one from <paramref name="make"/>, and checks
    /// that each thread got <paramref name="serial"/> every time.
    /// </summary>
    private void Race<TSubject>(Func<TSubject> make, Func<TSubject, string> ask, string serial, TimeSpan? standstill = null)
    {
        TimeSpan longest = standstill ?? Standstill;
        int most = RoundsAsked ?? MostRounds, least = RoundsAsked ?? LeastRounds;
        var clock = Stopwatch.StartNew();
        var (wrong, rounds, stuck) = Raced(make, ask, serial, Threads, most, done => done >= least && clock.Elapsed > Enough, longest);
        output.WriteLine($"{rounds} rounds on {Threads} threads in {clock.Elapsed.TotalSeconds:F1} s; at least {least}, at most {most}");
        Assert.True(stuck == 0, $"{stuck} of {Threads} racing threads stuck: no {Lap} rounds finished in {longest}, after {rounds} rounds.");
        Assert.True(wrong.Count == 0, $"{wrong.Count} of {Threads * rounds} answers wrong; the first: {wrong.FirstOrDefault()}");
        // Late threads that came back once the race was called off aren't stuck, but the race wasn't run
        Assert.True(rounds >= least, $"The race was called off after {rounds} rounds of at least {least}: no {Lap} rounds finished in {longest}.");
    }

    /// <summary>
    /// The race: what threads got that differs from <paramref name="serial"/>, or the exceptions they threw; the rounds
    /// done, in whole laps; and how many threads never came back. Every other thread has ended when this returns, or throws.
    /// </summary>
    private static (List<string> Wrong, int Rounds, int Stuck) Raced<TSubject>(Func<TSubject> make, Func<TSubject, string> ask, string serial,
                                                                              int threads, int most, Func<int, bool> enough, TimeSpan standstill)
    {
        var wrong = new ConcurrentQueue<string>();
        var subjects = new TSubject[Lap];
        int[] arrived = new int[Lap];
        int laps = -1;
        bool stop = false;
        // Between laps, on one thread while the others wait: a lap is over, and either the race is or the next has its
        // subjects. So all the threads leave after the same lap
        void Next(Barrier _)
        {
            Volatile.Write(ref laps, laps + 1);
            stop = laps * Lap >= most || enough(laps * Lap);
            Array.Clear(arrived);
            for (int i = 0; i < Lap && !stop; i++)
                subjects[i] = make();
        }
        // Neither is disposed: a thread that is stuck may still come back to them, finds the race called off, and ends
        var start = new Barrier(threads, Next);
        var off = new CancellationTokenSource();
        var workers = Enumerable.Range(0, threads).Select(_ => new Thread(() =>
        {
            try
            {
                while (true)
                {
                    start.SignalAndWait(off.Token);
                    if (stop)
                        return;
                    for (int i = 0; i < Lap; i++)
                    {
                        // Asked together where the others are running; not waited for long, as one may be waiting for a processor
                        Interlocked.Increment(ref arrived[i]);
                        for (int spins = 0; spins < 2000 && Volatile.Read(ref arrived[i]) < threads; spins++)
                            Thread.SpinWait(1);
                        try
                        {
                            string answer = ask(subjects[i]);
                            if (answer != serial)
                                wrong.Enqueue($"round {laps * Lap + i}: {answer}");
                        }
                        catch (Exception e)
                        {
                            wrong.Enqueue($"round {laps * Lap + i}: {e.GetType().Name}: {e.Message}\n{e.StackTrace}");
                        }
                    }
                }
            }
            catch (OperationCanceledException) when (off.IsCancellationRequested)
            {
            }
            catch (Exception e)
            {
                // Making the subjects failed: said, and the others let go
                wrong.Enqueue($"after {laps * Lap} rounds: {e}");
                off.Cancel();
            }
        }) { IsBackground = true }).ToList();   // so that one stuck for good doesn't keep the test host alive
        var started = new List<Thread>();
        try
        {
            foreach (var worker in workers)
            {
                worker.Start();
                started.Add(worker);
            }
            int seen = -1;
            var since = Stopwatch.StartNew();
            while (!started.TrueForAll(t => t.Join(TimeSpan.FromMilliseconds(100))))
            {
                if (Volatile.Read(ref laps) is var now && now != seen)
                {
                    seen = now;
                    since.Restart();
                }
                else if (since.Elapsed > standstill)
                {
                    break;
                }
            }
        }
        finally
        {
            // Those waiting for a stuck one leave at once; the stuck one can't be ended from here
            off.Cancel();
            var last = Stopwatch.StartNew();
            foreach (var worker in started)
                worker.Join(TimeSpan.FromSeconds(Math.Max(0, 10 - last.Elapsed.TotalSeconds)));
        }
        return ([.. wrong], Math.Max(0, Volatile.Read(ref laps)) * Lap, started.Count(t => t.IsAlive));
    }

    private static string Verdicts(ModelHistory record, IReadOnlyList<Face> faces) =>
        string.Concat(faces.Select(f => (record.IsLast(f) ? "L" : "-") + (record.IsNew(f) ? "N" : "-")));

    [Fact]
    public void A_record_asked_from_many_threads_at_once_answers_as_asked_alone()
    {
        var record = Fused.History!;
        var faces = Fused.Faces();
        string serial = Verdicts(record.WithInputs(record.ExistingInputs, record.AddedInputs), faces);
        // Last and new both told apart, so a wrong answer can't pass as the right one
        Assert.Contains('L', serial);
        Assert.Contains('-', serial);
        Race(() => record.WithInputs(record.ExistingInputs, record.AddedInputs), r => Verdicts(r, faces), serial);
    }

    private static string Selected(Part part) =>
        $"{part.Faces(Select.Last).Value.Count} {part.Faces(Select.New).Value.Count} {part.Edges(Select.Last).Value.Count} "
        + $"{part.Edges(Select.New).Value.Count} {part.Vertices(Select.Last).Value.Count}";

    [Fact]
    public void An_object_selected_from_many_threads_at_once_selects_as_alone()
    {
        // A copy with its record new, as an operation's result is, each round
        var record = Fused.History!;
        Part Fresh() => (Part)Fused.WithRecord(record.WithInputs(record.ExistingInputs, record.AddedInputs));
        string serial = Selected(Fresh());
        Race(Fresh, Selected, serial);
    }

    [Fact]
    public void A_racing_thread_stuck_for_good_is_said_and_the_others_end()
    {
        // The second record asked holds one thread until the test lets it go, after the race has given up on it
        using var letGo = new ManualResetEventSlim();
        Thread? held = null;
        int made = 0;
        string Ask(int subject)
        {
            if (subject == 2 && Interlocked.CompareExchange(ref held, Thread.CurrentThread, null) is null)
                letGo.Wait();
            return "";
        }
        var (wrong, rounds, stuck) = Raced(() => ++made, Ask, "", 3, 10 * Lap, _ => false, TimeSpan.FromSeconds(5));
        Assert.Equal((0, 0), (wrong.Count, rounds));
        Assert.Equal(1, stuck);
        Assert.NotNull(held);
        // Coming back late, it finds the race called off, and ends by itself: nothing it needs was disposed
        letGo.Set();
        Assert.True(held.Join(TimeSpan.FromMinutes(1)));
    }

    [Fact]
    public void A_race_called_off_fails_though_its_threads_come_back()
    {
        // One thread is late until the others have left, which they do only once the race is called off; then it comes back
        var asking = new ConcurrentDictionary<Thread, bool>();
        Thread? late = null;
        int made = 0;
        string Ask(int subject)
        {
            asking[Thread.CurrentThread] = true;
            if (subject == 2 && Interlocked.CompareExchange(ref late, Thread.CurrentThread, null) is null)
            {
                while (asking.Count < Threads || asking.Keys.Any(t => t != Thread.CurrentThread && t.IsAlive))
                    Thread.Sleep(10);
            }
            return "";
        }
        var failure = Assert.ThrowsAny<Xunit.Sdk.XunitException>(() => Race(() => ++made, Ask, "", TimeSpan.FromSeconds(2)));
        Assert.StartsWith("The race was called off after 0 rounds", failure.Message);
        Assert.All(asking.Keys, t => Assert.False(t.IsAlive));
    }

    [Fact]
    public void A_race_that_fails_ends_its_threads()
    {
        var asking = new ConcurrentDictionary<Thread, bool>();
        string Ask(int subject)
        {
            asking[Thread.CurrentThread] = true;
            return subject == 2 * Lap + 50 ? throw new InvalidOperationException("asked") : "";
        }
        int made = 0;
        // An answer that throws is each thread's own, and the race goes on to its end
        var (wrong, rounds, stuck) = Raced(() => ++made, Ask, "", 3, 5 * Lap, _ => false, Standstill);
        Assert.Equal((3, 5 * Lap, 0), (wrong.Count, rounds, stuck));
        Assert.All(wrong, w => Assert.StartsWith($"round {2 * Lap + 49}: InvalidOperationException: asked", w));
        // Subjects that can't be made end the race
        made = 0;
        (wrong, rounds, stuck) = Raced(() => ++made > Lap + 50 ? throw new InvalidOperationException("made") : made, Ask, "", 3, 5 * Lap, _ => false, Standstill);
        Assert.Equal((Lap, 0), (rounds, stuck));
        Assert.NotEmpty(wrong);
        Assert.All(wrong, w => Assert.Contains("InvalidOperationException: made", w));
        Assert.All(asking.Keys, t => Assert.False(t.IsAlive));
    }

    /// <summary>
    /// The fields of Kerf.Modeling's types, instance and static, that aren't readonly and hold a value of more than one
    /// field (a nullable value, a tuple, a struct): such a value is written a field at a time, so a reader on another thread
    /// can see it half written, as <c>ModelHistory</c>'s traces were. A cache filled when first read is one object, published
    /// by one reference write. Each accepted here is written only before its object is shared, or belongs to work one
    /// thread does, as its reason says.
    /// </summary>
    /// <remarks>
    /// What this doesn't see: a field whose type is a generic parameter (its value's shape isn't known until used), a
    /// struct of one field wrapping a multi-field value, an array's elements, and a collection filled lazily (a
    /// <c>Dictionary</c> or <c>List</c> added to when first read). Those were looked for by reading the code (decision 2858).
    /// </remarks>
    private static readonly Dictionary<string, string> WrittenBeforeShared = Accept(
        ("Set as the object is made, or on a copy (MemberwiseClone) before the copy is returned.",
            ["Kerf.Modeling.ModelShape._shape", "Kerf.Modeling.ModelShape._historyAt", "Kerf.Modeling.ModelShape.<Color>k__BackingField",
             "Kerf.Modeling.ModelShape._sinceBuilt"]),
        ("Set on a new exception as it is made, before it is thrown or returned.",
            ["Kerf.Modeling.ModelingException.<Invalid>k__BackingField", "Kerf.Modeling.ModelingException.<Cause>k__BackingField"]),
        ("A side of one full round's circle as it is worked out, on the thread making the round.",
            ["Kerf.Modeling.FullRoundCircle+Side.<frame>P"]),
        ("A side or corner of one taper's outline as it is worked out, on the thread making the taper.",
            [.. new[] { "Edge", "Start", "Along", "Circle", "Centre", "X", "Y", "Near", "Far", "Face", "RoundOf", "RoundFrame" }
                    .Select(f => "Kerf.Modeling.TaperOutline+Side." + f),
             .. new[] { "Edge", "NearVertex", "FarVertex" }.Select(f => "Kerf.Modeling.TaperOutline+Corner." + f)]),
        ("A loft's frames on its centerline as they are worked out, on the thread making the loft (decision 3233).",
            ["Kerf.Modeling.ControlledLoft+CenterBand.<Start>k__BackingField", "Kerf.Modeling.ControlledLoft+Section.<CenterlineFrame>k__BackingField"]),
        ("A loft end's runs as they are decided, and where the last point was placed along them, in the cache of the build making the loft, on its thread (decision 3279).",
            ["Kerf.Modeling.ControlledLoft+Stretch.<Face>k__BackingField", "Kerf.Modeling.ControlledLoft+EndRuns.<Single>k__BackingField",
             "Kerf.Modeling.ControlledLoft+EndRuns._cursor"]),
        ("A loft end's proof as it is worked out, made and read by the build making the loft, on its thread (decision 3207).",
            ["Kerf.Modeling.ControlledLoft+EndProof.Unresolved"]),
        ("What a step states about what it makes, written and read only under its collector's lock, and copied before a node keeps it (decision 3430).",
            ["Kerf.Modeling.AssuranceStatements.<Floor>k__BackingField", "Kerf.Modeling.AssuranceStatements._figures"]),
        ("An edge of one patch's loop as it is worked out, on the thread making the patch.",
            [.. new[] { "<Edge>k__BackingField", "<Support>k__BackingField", "<SupportEdge>k__BackingField", "<Match>k__BackingField", "_range" }
                    .Select(f => "Kerf.Modeling.PatchBuilder+Run." + f)]),
        ("The working of one check of a patch's surface, for folds and crossings, held only by that call (decisions 84306, 84308).",
            ["Kerf.Modeling.PatchBuilder+Sheets.<Nearest>k__BackingField", .. new[] { "_lowU", "_highU", "_lowV", "_highV" }
                    .Select(f => "Kerf.Modeling.PatchBuilder+Pieces+Fans." + f)]),
        ("A sheet of one thickening as it is joined and checked, held only by that call, on its thread (decision 88806).",
            [.. new[] { "Cleaned", "Uncrossed" }.Select(f => $"Kerf.Modeling.ThickenSheets+Sheet.<{f}>k__BackingField")]));

    private static Dictionary<string, string> Accept(params (string Why, string[] Fields)[] groups) =>
        groups.SelectMany(g => g.Fields.Select(f => (Field: f, g.Why))).ToDictionary(p => p.Field, p => p.Why);

    private static bool MultiField(Type type) =>
        type.IsValueType && !type.IsPrimitive && !type.IsEnum
        && (Nullable.GetUnderlyingType(type) is not null
            || type.GetFields(BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic).Length > 1);

    [Fact]
    public void No_field_holding_a_multi_field_value_is_writable_after_its_object_is_made_but_those_accepted()
    {
        const BindingFlags Fields = BindingFlags.Instance | BindingFlags.Static | BindingFlags.Public | BindingFlags.NonPublic
            | BindingFlags.DeclaredOnly;
        // A property's own field counts (a private setter can be called late); a lambda's or iterator's class doesn't, as
        // it is the work of one call
        var found = (from type in typeof(Part).Assembly.GetTypes()
                     where !type.IsDefined(typeof(CompilerGeneratedAttribute), false) && !type.Name.Contains('<')
                     from field in type.GetFields(Fields)
                     where !field.IsInitOnly && !field.IsLiteral && MultiField(field.FieldType)
                     select $"{type.FullName}.{field.Name}").ToList();
        string[] unexpected = [.. found.Where(f => !WrittenBeforeShared.ContainsKey(f))];
        Assert.True(unexpected.Length == 0,
                    "A field a reader could see half written: make it readonly, or one object published by one reference write, "
                    + "or accept it here with why no thread reads it while it is written:\n" + string.Join('\n', unexpected));
        string[] stale = [.. WrittenBeforeShared.Keys.Where(k => !found.Contains(k))];
        Assert.True(stale.Length == 0, "No longer found, so no longer accepted: " + string.Join(", ", stale));
    }
}
