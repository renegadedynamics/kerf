using System.Collections.Concurrent;
using System.Reflection;
using System.Runtime.CompilerServices;

namespace Kerf.Modeling.Tests.Immutability;

using Kerf.Modeling;

/// <summary>
/// The questions asked of one object from many threads at once get the answers asked one at a time (Swarf's report of 4
/// December 2026). A record works out what it needs to answer <c>Select.Last</c> and <c>Select.New</c> when first asked,
/// so the first questions, asked together, are the ones that race: each round here asks them of a record that hasn't
/// answered yet, on several threads released together. <c>KERF_STRESS_THREADS</c> sets the threads (by default the
/// processors, from 2 to 4) and <c>KERF_RACE_ROUNDS</c> the rounds: 4,000 by default, which threw before the fix but not
/// every time; 40,000 (<c>KERF_RACE_ROUNDS=40000</c>) threw in every run. The reflection guard below is the certain gate.
/// </summary>
public class ConcurrentQueriesTests
{
    private static int Threads =>
        int.TryParse(Environment.GetEnvironmentVariable("KERF_STRESS_THREADS"), out int n) && n > 1 ? n : Math.Clamp(Environment.ProcessorCount, 2, 4);

    private static int Rounds =>
        int.TryParse(Environment.GetEnvironmentVariable("KERF_RACE_ROUNDS"), out int n) && n > 0 ? n : 4000;

    // A box with a cylinder through it: of the fused faces, some are the box's, some the cylinder's, some rebuilt
    private static readonly Part Fused = new Box(10, 10, 10) + Placement.Translation(5, 0, 0) * new Cylinder(2, 20);

    /// <summary>
    /// Runs <paramref name="ask"/> on every thread at once, each round on a fresh <paramref name="make"/>, and returns
    /// what each thread got that differs from <paramref name="serial"/>, or the exception it threw.
    /// </summary>
    private static List<string> Raced<TSubject>(Func<TSubject> make, Func<TSubject, string> ask, string serial)
    {
        int threads = Threads, rounds = Rounds;
        var subjects = new TSubject[rounds];
        for (int r = 0; r < rounds; r++)
            subjects[r] = make();
        var wrong = new ConcurrentQueue<string>();
        using var start = new Barrier(threads);
        var workers = Enumerable.Range(0, threads).Select(_ => new Thread(() =>
        {
            for (int r = 0; r < rounds; r++)
            {
                start.SignalAndWait();
                try
                {
                    string answer = ask(subjects[r]);
                    if (answer != serial)
                        wrong.Enqueue($"round {r}: {answer}");
                }
                catch (Exception e)
                {
                    wrong.Enqueue($"round {r}: {e.GetType().Name}: {e.Message}\n{e.StackTrace}");
                }
            }
        })).ToList();
        workers.ForEach(t => t.Start());
        // A worker that never ends is a hang, said, not waited on for ever
        foreach (var worker in workers)
            Assert.True(worker.Join(TimeSpan.FromMinutes(5)), "A racing thread didn't finish within five minutes.");
        return [.. wrong];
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
        var wrong = Raced(() => record.WithInputs(record.ExistingInputs, record.AddedInputs), r => Verdicts(r, faces), serial);
        Assert.True(wrong.Count == 0, $"{wrong.Count} of {Threads * Rounds} answers wrong; the first: {wrong.FirstOrDefault()}");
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
        var wrong = Raced(Fresh, Selected, serial);
        Assert.True(wrong.Count == 0, $"{wrong.Count} of {Threads * Rounds} selections wrong; the first: {wrong.FirstOrDefault()}");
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
