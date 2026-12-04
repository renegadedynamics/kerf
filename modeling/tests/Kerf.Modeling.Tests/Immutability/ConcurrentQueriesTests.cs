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
/// processors, from 2 to 4) and <c>KERF_RACE_ROUNDS</c> the rounds.
/// </summary>
public class ConcurrentQueriesTests
{
    private static int Threads =>
        int.TryParse(Environment.GetEnvironmentVariable("KERF_STRESS_THREADS"), out int n) && n > 1 ? n : Math.Clamp(Environment.ProcessorCount, 2, 4);

    private static int Rounds =>
        int.TryParse(Environment.GetEnvironmentVariable("KERF_RACE_ROUNDS"), out int n) && n > 0 ? n : 40000;

    // A box with a cylinder through it: of the fused faces, some are the box's, some the cylinder's, some rebuilt
    private static readonly Part Fused = new Box(10, 10, 10) + new Pos(5, 0, 0) * new Cylinder(2, 20);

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
        workers.ForEach(t => t.Join());
        return [.. wrong];
    }

    private static string Verdicts(ModelHistory record, IReadOnlyList<Face> faces) =>
        string.Concat(faces.Select(f => (record.IsLast(f) ? "L" : "-") + (record.IsNew(f) ? "N" : "-")));

    [Fact]
    public void A_record_asked_from_many_threads_at_once_answers_as_asked_alone()
    {
        var record = Fused.History!;
        var faces = Fused.Faces();
        string serial = Verdicts(record.WithInputs(record.Before, record.Brought), faces);
        // Last and new both told apart, so a wrong answer can't pass as the right one
        Assert.Contains('L', serial);
        Assert.Contains('-', serial);
        var wrong = Raced(() => record.WithInputs(record.Before, record.Brought), r => Verdicts(r, faces), serial);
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
        Part Fresh() => (Part)Fused.WithRecord(record.WithInputs(record.Before, record.Brought));
        string serial = Selected(Fresh());
        var wrong = Raced(Fresh, Selected, serial);
        Assert.True(wrong.Count == 0, $"{wrong.Count} of {Threads * Rounds} selections wrong; the first: {wrong.FirstOrDefault()}");
    }

    /// <summary>
    /// The fields of Kerf.Modeling's types that could be written after their object is made and that a reader could see
    /// half written: a value of more than one field (a nullable value, a pair) is written a field at a time, so a cache of
    /// one on an object read from several threads races, as <c>ModelHistory</c>'s traces did. A cache filled when first
    /// read is one object, published by one reference write. Each accepted here, a field or a whole type, is written only
    /// before its object is shared, or belongs to work one thread does, as its reason says.
    /// </summary>
    private static readonly Dictionary<string, string> WrittenBeforeShared = new()
    {
        ["Kerf.Modeling.ModelShape._shape"] = "Set as the object is made, or on a copy (MemberwiseClone) before the copy is returned.",
        ["Kerf.Modeling.ModelShape._historyAt"] = "Set as the object is made, or on a copy (MemberwiseClone) before the copy is returned.",
        ["Kerf.Modeling.ModelShape.<Color>k__BackingField"] = "Set as the object is made, or on a copy (MemberwiseClone) before the copy is returned.",
        ["Kerf.Modeling.ModelingException.<Invalid>k__BackingField"] = "Set on a new exception as it is made, before it is thrown or returned.",
        ["Kerf.Modeling.ModelingException.<Cause>k__BackingField"] = "Set on a new exception as it is made, before it is thrown or returned.",
        ["Kerf.Modeling.FullRoundCircle+Side"] = "A side of one full round's circle as it is worked out, on the thread making the round.",
        ["Kerf.Modeling.Lineage+Entries._starts"] = "Set by the initialiser of the entries being made, before they are shared.",
        ["Kerf.Modeling.TaperOutline+Side"] = "A side of one taper's outline as it is worked out, on the thread making the taper.",
        ["Kerf.Modeling.TaperOutline+Corner"] = "A corner of one taper's outline as it is worked out, on the thread making the taper.",
    };

    private static bool WrittenInParts(Type type) =>
        type.IsValueType && !type.IsPrimitive && !type.IsEnum
        && (Nullable.GetUnderlyingType(type) is not null
            || type.GetFields(BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic).Length > 1);

    [Fact]
    public void No_field_is_written_in_parts_after_its_object_is_made_but_those_accepted()
    {
        const BindingFlags Fields = BindingFlags.Instance | BindingFlags.Public | BindingFlags.NonPublic | BindingFlags.DeclaredOnly;
        // A property's own field counts (a private setter can be called late); a lambda's or iterator's class doesn't, as
        // it is the work of one call
        var found = (from type in typeof(Part).Assembly.GetTypes()
                     where !type.IsDefined(typeof(CompilerGeneratedAttribute), false) && !type.Name.Contains('<')
                     from field in type.GetFields(Fields)
                     where !field.IsInitOnly && WrittenInParts(field.FieldType)
                     select (Type: type.FullName!, Field: $"{type.FullName}.{field.Name}")).ToList();
        bool Accepted((string Type, string Field) f) => WrittenBeforeShared.ContainsKey(f.Field) || WrittenBeforeShared.ContainsKey(f.Type);
        string[] unexpected = [.. found.Where(f => !Accepted(f)).Select(f => f.Field)];
        Assert.True(unexpected.Length == 0,
                    "A field a reader could see half written: make it readonly, or one object published by one reference write, "
                    + "or accept it here with why no thread reads it while it is written:\n" + string.Join('\n', unexpected));
        string[] stale = [.. WrittenBeforeShared.Keys.Where(k => !found.Any(f => f.Field == k || f.Type == k))];
        Assert.True(stale.Length == 0, "No longer found, so no longer accepted: " + string.Join(", ", stale));
    }
}
