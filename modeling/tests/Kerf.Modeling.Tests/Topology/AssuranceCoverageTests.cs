using System.Globalization;
using System.Reflection;
using Xunit.Abstractions;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;
using Outcome = WarningsReachObjectsTests.Outcome;

/// <summary>
/// Decision 99302, the coverage ledger (the certificates design's C8.4): every public member of the layer that makes an
/// object (the operations, the extensions, the objects' methods and operators: <see cref="WarningsReachObjectsTests"/>'
/// sweep, which calls each with stand-in arguments) and every public constructor of an object, its result carries an
/// assurance a step stated: not <see cref="ShapeAssurance.Unstated"/> (nothing stated, the default), and not a step that
/// "states no figures" (Unverified by silence). The members whose results do read so are listed in
/// <c>Reference/Assurance/assurance-missing.tsv</c>, by kind, which only shrinks: a member found so and not listed fails, and
/// a row whose member was judged and no longer reads so must go.
/// </summary>
public class AssuranceCoverageTests(ITestOutputHelper output)
{
    /// <summary>
    /// The ledger's rows when it was last lowered: a change that adds a row must raise this, in view of its review. Lower
    /// it as rows go.
    /// </summary>
    internal const int PinnedRows = 112;

    private const string Unstated = "unstated";
    private const string NoFigures = "states-no-figures";
    // A member the sweep couldn't call with its stand-ins, or whose every call failed: not judged (the review's F5)
    private const string Unjudged = "unjudged";

    private static string LedgerPath => Path.Combine(AppContext.BaseDirectory, "Reference", "Assurance", "assurance-missing.tsv");

    // The ledger: member, kind (a member may be listed under both, where some of its calls read one and some the other)
    private static List<(string Member, string Kind)> Ledger() =>
    [
        .. File.ReadAllLines(LedgerPath).Where(l => l.Length > 0 && !l.StartsWith('#')).Skip(1)
            .Select(l => l.Split('\t')).Select(f => f.Length == 2 ? (f[0], f[1]) : throw new FormatException("a row of two columns: " + string.Join(" | ", f))),
    ];

    private static string Name(MethodBase member) =>
        $"{member.DeclaringType!.Name}.{(member is ConstructorInfo ? "new" : member.Name)}({string.Join(", ", member.GetParameters().Select(p => p.ParameterType.Name))})";

    // How the made object's assurance reads: null where a step stated it
    private static string? Kind(ModelShape made)
    {
        ShapeAssurance assurance = made.Assurance;
        if (ReferenceEquals(assurance, ShapeAssurance.Unstated))
            return Unstated;
        if (assurance.StepClass == AssuranceClass.Unverified && assurance.Reason.Contains("states no figures", StringComparison.Ordinal))
            return NoFigures;
        return null;
    }

    private static ModelShape[] Inputs() =>
    [
        new Box(10, 10, 10),
        new Rectangle(10, 6),
        new Line(new Point3D(0, 0, 0), new Point3D(10, 0, 0)),
    ];

    // The public constructors of the objects, each called with the sweep's stand-ins (a box's for shapes)
    private static IEnumerable<ConstructorInfo> Constructors() =>
        typeof(ModelShape).Assembly.GetExportedTypes()
            .Where(t => typeof(ModelShape).IsAssignableFrom(t) && !t.IsAbstract && !t.ContainsGenericParameters)
            .SelectMany(t => t.GetConstructors(BindingFlags.Public | BindingFlags.Instance));

    private static (ModelShape? Made, string Why) Construct(ConstructorInfo constructor)
    {
        var parameters = constructor.GetParameters();
        var args = new object?[parameters.Length];
        ModelShape given = new Box(10, 10, 10);
        for (int i = 0; i < parameters.Length; i++)
            if (!WarningsReachObjectsTests.TryStandIn(constructor, parameters[i], given, false, out args[i]))
                return (null, "no stand-in for " + parameters[i].ParameterType.Name);
        try
        {
            var made = (ModelShape)constructor.Invoke(args);
            return made.IsEmpty ? (null, "empty") : (made, "");
        }
        catch (TargetInvocationException e)
        {
            return (null, e.InnerException?.GetType().Name + ": " + e.InnerException?.Message.Split((char)10)[0]);
        }
        catch (ArgumentException e)
        {
            return (null, "can't be given: " + e.Message.Split((char)10)[0]);
        }
    }

    [Fact]
    public void Every_object_made_carries_an_assurance_a_step_stated_or_is_in_the_shrinking_ledger()
    {
        // What each member's results read: the kinds found, and whether it was judged at all
        var found = new SortedSet<(string Member, string Kind)>();
        var judged = new SortedSet<string>(StringComparer.Ordinal);
        var members = new SortedSet<string>(StringComparer.Ordinal);
        int calls = 0;
        foreach (var member in WarningsReachObjectsTests.Members().Where(m => WarningsReachObjectsTests.MakesObject(m.ReturnType)))
        {
            string name = Name(member);
            members.Add(name);
            foreach (var given in Inputs())
                for (int place = member.IsStatic ? 0 : -1; place < member.GetParameters().Length; place++)
                {
                    var (made, outcome, _) = WarningsReachObjectsTests.Make(member, given, place);
                    if (made is null || outcome == Outcome.NotCalled)
                        continue;
                    calls++;
                    judged.Add(name);
                    if (Kind(made) is { } kind)
                        found.Add((name, kind));
                }
        }

        foreach (var constructor in Constructors())
        {
            string name = Name(constructor);
            members.Add(name);
            var (made, why) = Construct(constructor);
            if (Environment.GetEnvironmentVariable("KERF_COVERAGE_LIST") is { Length: > 0 })
                output.WriteLine($"{name}\t{(made is null ? "not judged: " + why : Kind(made) ?? "stated")}");
            if (made is null)
                continue;
            calls++;
            judged.Add(name);
            if (Kind(made) is { } kind)
                found.Add((name, kind));
        }

        // The members never judged are listed too: a new member the sweep can't judge fails until it is judged or listed
        foreach (string member in members.Where(m => !judged.Contains(m)))
            found.Add((member, Unjudged));

        var ledger = Ledger();
        output.WriteLine(string.Create(CultureInfo.InvariantCulture,
            $"{members.Count} members, {judged.Count} judged in {calls} calls; {found.Count(f => f.Kind == Unstated)} read unstated, {found.Count(f => f.Kind == NoFigures)} state no figures, {found.Count(f => f.Kind == Unjudged)} unjudged; ledger {ledger.Count} rows"));
        if (Environment.GetEnvironmentVariable("KERF_COVERAGE_LIST") is { Length: > 0 })
            foreach (var (member, kind) in found)
                output.WriteLine($"{member}\t{kind}");

        // KERF_COVERAGE_WRITE names a file to write the rows found to, to rebuild the ledger from
        if (Environment.GetEnvironmentVariable("KERF_COVERAGE_WRITE") is { Length: > 0 } write)
            File.WriteAllLines(write, ["member\tkind", .. found.Select(f => $"{f.Member}\t{f.Kind}")]);

        // Not in the ledger: a member added, or one that stopped stating
        var missing = found.Where(f => !ledger.Contains(f)).ToList();
        Assert.True(missing.Count == 0, "Objects made with no assurance a step stated, not in assurance-missing.tsv:" + (char)10
                                        + string.Join((char)10, missing.Select(m => $"{m.Member}\t{m.Kind}")));
        // Rows of members judged that no longer read so: the ledger only shrinks, take them out
        var gone = ledger.Where(r => !found.Contains(r) && (judged.Contains(r.Member) || !members.Contains(r.Member))).ToList();
        Assert.True(gone.Count == 0, "Rows of assurance-missing.tsv whose members now state their assurance (take them out):" + (char)10
                                     + string.Join((char)10, gone.Select(m => $"{m.Member}\t{m.Kind}")));
        Assert.True(ledger.Count <= PinnedRows, $"assurance-missing.tsv has {ledger.Count} rows, more than the {PinnedRows} pinned: it only shrinks");
        Assert.Equal(ledger.Count, ledger.Distinct().Count());
        Assert.Equal(ledger, [.. ledger.OrderBy(r => r.Member, StringComparer.Ordinal).ThenBy(r => r.Kind, StringComparer.Ordinal)]);
        // Not vacuous: most of the layer is judged, the operations that state figures among them
        Assert.True(judged.Count >= 150, $"only {judged.Count} members judged");
        foreach (string must in new[] { ".op_Addition(", ".op_Subtraction(", ".Loft(", ".Extrude(", ".Revolve(", "Box.new(", ".Fillet(" })
            Assert.True(judged.Any(j => j.Contains(must, StringComparison.Ordinal)), "never judged: " + must);
    }
}
