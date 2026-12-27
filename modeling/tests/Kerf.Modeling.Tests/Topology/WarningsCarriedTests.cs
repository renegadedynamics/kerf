using System.Collections.Immutable;
using System.Globalization;
using System.Reflection;
using System.Text;
using System.Text.RegularExpressions;
using Kerf.Construction;
using Kerf.Meshing;
using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>
/// Unit ERR's proof that no warning is lost now that the objects carry them (decisions 3031 and 3032): each scenario's
/// warnings, by code, first line and how many shapes each names, were written on the base (0.11's integration before ERR,
/// <c>warnings-carried.base.txt</c>) as a capture scope round the call and the call's result gave them; here they are read
/// from the result, the object that carries them, the mesh, or the failure a value that can't carry them throws. Every
/// line of the base is here; a line here that isn't there is one <c>warnings-carried.intended.txt</c> lists, a warning
/// the base lost (Split's Boolean's, gap G7).
/// </summary>
public partial class WarningsCarriedTests
{
    private static T Fixture<T>(Type type, string name, params object[] args) =>
        (T)type.GetMethod(name, BindingFlags.NonPublic | BindingFlags.Static)!.Invoke(null, args)!;

    internal static Stream Stl(int[] corners)
    {
        double[] points = [0, 0, 0, 10, 0, 0, 10, 20, 0, 0, 20, 0, 0, 0, 30, 10, 0, 30, 10, 20, 30, 0, 20, 30];
        var text = new StringBuilder("solid box\n");
        for (int t = 0; t < corners.Length; t += 3)
        {
            text.Append("facet normal 0 0 0\nouter loop\n");
            for (int k = 0; k < 3; k++)
                text.Append(CultureInfo.InvariantCulture, $"vertex {points[3 * corners[t + k]]:R} {points[3 * corners[t + k] + 1]:R} {points[3 * corners[t + k] + 2]:R}\n");
            text.Append("endloop\nendfacet\n");
        }
        text.Append("endsolid box\n");
        return new MemoryStream(Encoding.ASCII.GetBytes(text.ToString()));
    }

    private static ModelShape FlippedStl()
    {
        int[] corners = [0, 2, 1, 0, 3, 2, 4, 5, 6, 4, 6, 7, 0, 1, 5, 0, 5, 4, 1, 2, 6, 1, 6, 5, 2, 3, 7, 2, 7, 6, 3, 0, 4, 3, 4, 7];
        (corners[7], corners[8]) = (corners[8], corners[7]);
        return Importers.ImportStl(Stl(corners)).Value;
    }

    // OCCT #1629's thread with its groove's faces stating OCCT's 1e-7, whose cut is wrong at first and made again (stating
    // their fit's error, kernel decision 3428, it's right at once and warns of nothing)
    private static (Shape Part, Shape Tool) Thread() => BooleanIssueShapes.Thread(8.0, 0.7, 1.65, 2.0, 20.0, 15.0, asOcctStatesIt: true);

    private static readonly ModelLoftOptions Throughout = new() { Pairing = LoftPairing.ArcLengthThroughout };

    private static Wire D(double z, double endWeight) => Fixture<Wire>(typeof(ControlledLoftTests), "D", z, endWeight);

    private static Wire E(double z, double degrees, double a, double b) => Fixture<Wire>(typeof(ControlledLoftTests), "E", z, degrees, a, b, 0.0);

    // ControlledLoftTests' five ellipses, turned `turn` times as far (half a turn at 1.5 still falls back, decision 3422)
    private static List<Wire> FiveEllipses(double turn) => Fixture<List<Wire>>(typeof(ControlledLoftTests), "FiveEllipses", turn);

    private static Part FilletedCylinder() => Fixture<Part>(typeof(Exchange.MeshDeflectionWarningTests), "FilletedCylinder");

    /// <summary>The scenarios: each runs one public call, giving what it gave.</summary>
    public static IEnumerable<(string Name, Func<object?> Run)> Scenarios()
    {
        yield return ("offset two squares inwards", () => Ops.Offset(new Rectangle(10, 10) + Placement.Translation(20, 0, 0) * new Rectangle(2, 2), -1.5));
        yield return ("offset a square and a disc inwards", () => Ops.Offset(new Rectangle(20, 20) + Placement.Translation(30, 0) * new Circle(1), -2));
        yield return ("tessellate a filleted cylinder finely", () => FilletedCylinder().Tessellate(0.005, Angle.FromRadians(0.5)));
        yield return ("triangulate a filleted cylinder finely", () => FilletedCylinder().Triangulate(0.005, Angle.FromRadians(0.5), isRelative: true));
        yield return ("tessellate a loose cylinder finely", () => Exchange.MeshDeflectionWarningTests.LooseCylinder().Tessellate(0.0005, Angle.FromRadians(0.5)));
        yield return ("triangulate a loose cylinder finely", () => Exchange.MeshDeflectionWarningTests.LooseCylinder().Triangulate(0.01, Angle.FromRadians(0.5)));
        yield return ("triangulate the thin loft", () => Fixture<Part>(typeof(Exchange.MeshVolumeWarningTests), "ThinLoft").Triangulate());
        yield return ("tessellate the thin loft coarsely", () => Fixture<Part>(typeof(Exchange.MeshVolumeWarningTests), "ThinLoft").Tessellate(0.15, Angle.FromRadians(0.5)));
        yield return ("cut the thread (parts)", () => { var (p, t) = Thread(); return new Part(p).Subtract(new Part(t)); });
        yield return ("cut the thread (operator)", () => { var (p, t) = Thread(); return new Part(p) - new Part(t); });
        yield return ("intersect the thread (parts)", () => { var (p, t) = Thread(); return new Part(p).Intersect(new Part(t)); });
        yield return ("common of the lofts (parts)", () => { var (b, l) = BooleanIssueShapes.Lofts(); return new Part(b).Intersect(new Part(l)); });
        yield return ("offset a cone inwards (part)", () => Ops.Offset(new Part(Primitives.Cone(5, 0, 12).Value.Shape), -1));
        yield return ("mesh tolerances of the apex face", () => MeshOptions.For(Fixture<Shape>(typeof(MeasuredBoundsTests), "ApexOnItsEdge")));
        yield return ("bounds of the apex face (sketch)", () => new Sketch(Fixture<Shape>(typeof(MeasuredBoundsTests), "ApexOnItsEdge")).Bounds());
        yield return ("bounds past a zero weight (sketch)", () => new Sketch(Fixture<Shape>(typeof(BoxFallbackWarningTests), "PastAZeroWeight")).Bounds(false));
        yield return ("offset the S curve", () => Ops.Offset(new Curve(Text.Make("S", 10, new ModelTextOptions { Font = "Liberation Sans" }).Value.Faces()[0].OuterWire().Value), 0.705));
        yield return ("text in a missing font (constructor)", () => new Text("test", 2, new ModelTextOptions { Font = "__missing_build123d_font__" }));
        yield return ("text in a missing font (Make)", () => Text.Make("test", 2, new ModelTextOptions { Font = "__missing_build123d_font__" }));
        yield return ("triangulate a cusp beside a cube", () => new Part(Fixture<Shape>(typeof(EmptyFaceMeshTests), "CuspAndCube")).Triangulate());
        yield return ("volume of a flipped STL", () => FlippedStl().Volume);
        yield return ("cut a block by a flipped STL", () => new Box(40, 40, 40, align: Align.Minimum).Located(Placement.At(new Point3D(-5, -5, -5))).Subtract(FlippedStl()));
        yield return ("sweep a disc along a bend", () => Ops.Sweep(Fixture<Face>(typeof(SweepFramesTests), "Disc"), Fixture<Edge>(typeof(SweepFramesTests), "Path")));
        yield return ("hole through a pinned plate", () =>
        {
            var pinned = new Box(40, 30, 10) + Placement.Translation(0, 0, 8.5) * new Cylinder(1, 5);
            return Ops.CutHole(pinned, [Placement.FromFrame(Frame3D.At(new Point3D(0, 0, 11), zDirection: new Vector3D(0, 0, 1)))], 2);
        });
        // Decision 3051 (FOLDPROOF) on ERR's model: by arc length throughout, the first try a trial whose warnings are the
        // loft's only where it is kept; five ellipses turning half a turn fall back, a D before an ellipse doesn't. Since
        // decision 3422 five ellipses turning a third of a turn, and the review's D among ellipses, are kept too
        yield return ("loft five ellipses half a turn evenly (falls back)", () => Ops.Loft(FiveEllipses(1.5).Select(w => (Shape)w), Throughout));
        yield return ("loft five ellipses evenly (kept)", () => Ops.Loft(FiveEllipses(1).Select(w => (Shape)w), Throughout));
        yield return ("loft Ds among ellipses evenly (kept)", () => Ops.Loft(new[] { D(0, 2), E(10, 30, 10, 5), D(20, 3), E(30, 90, 12, 4), E(40, 120, 8, 3) }.Select(w => (Shape)w), Throughout));
        yield return ("loft a D to an ellipse evenly (kept)", () => Ops.Loft(new[] { D(0, 2), E(20, 30, 10, 5) }.Select(w => (Shape)w), Throughout));
        yield return ("split the thread by a plane", () => { var (p, _) = Thread(); return Ops.Split(new Part(p), Frame3D.At(new Point3D(0, 0, 10), zDirection: new Vector3D(0, 0, 1)), Keep.Both); });
    }

    private static string Line(string scenario, Diagnostic d) =>
        // (a warning met more than once in its step, given once since review 1, with how many times: the owner's ruling on
        // finding 8)
        string.Join((char)9, scenario, d.Code.Value, d.Message.Split((char)10)[0], d.Shapes.Length) + (d.Count > 1 ? $"{(char)9}x{d.Count}" : "");

    // What a call gave: the warnings a caller is handed (the object's, which are its step's and every earlier step's; a
    // result's where it has no object; a mesh's; a failure's), and, where it gave a result with an object, the two apart
    private sealed record Given(ImmutableArray<Diagnostic> Warnings, ImmutableArray<Diagnostic>? Result, ModelShape? Made);

    private static Given Carried(Func<object?> run)
    {
        object? made;
        try
        {
            made = run();
        }
        catch (ModelingException e)
        {
            return new(e.Diagnostics, null, null);
        }
        if (made is not null && made.GetType() is { IsGenericType: true } type && type.GetGenericTypeDefinition() == typeof(Result<>))
        {
            var diagnostics = (ImmutableArray<Diagnostic>)type.GetProperty("Diagnostics")!.GetValue(made)!;
            bool success = (bool)type.GetProperty("IsSuccess")!.GetValue(made)!;
            return success && type.GetProperty("Value")!.GetValue(made) switch { ModelShape s => s, LoftedPart l => l.Part, _ => null } is { } shape
                ? new(shape.Warnings, diagnostics, shape)
                : new(diagnostics, diagnostics, null);
        }
        return made switch
        {
            Result r => new(r.Diagnostics, r.Diagnostics, null),
            ModelShape s => new(s.Warnings, null, s),
            ViewerMesh m => new(m.Warnings, null, null),
            _ => new([], null, null),
        };
    }

    // The lines of a golden file, whichever line endings the checkout gave it
    private static string[] Resource(string name)
    {
        using var stream = typeof(WarningsCarriedTests).Assembly.GetManifestResourceStream("Topology." + name)!;
        using var reader = new StreamReader(stream);
        return reader.ReadToEnd().Replace(((char)13).ToString(), "", StringComparison.Ordinal).Split((char)10, StringSplitOptions.RemoveEmptyEntries);
    }

    // A multiset of lines: each line with how many times it is there
    private static Dictionary<string, int> Counted(IEnumerable<string> lines)
    {
        var counted = new Dictionary<string, int>(StringComparer.Ordinal);
        foreach (var line in lines)
            counted[line] = counted.GetValueOrDefault(line) + 1;
        return counted;
    }

    // What one multiset has more of than the other, each line as often as it has more
    private static List<string> Beyond(Dictionary<string, int> more, Dictionary<string, int> than) =>
        [.. more.SelectMany(p => Enumerable.Repeat(p.Key, Math.Max(0, p.Value - than.GetValueOrDefault(p.Key))))];

    // Whether two lines are one but for their messages' figures (those with a point, or of four
    // digits and more), each within a thousandth of the
    // larger or one unit of its last digit. Counts, indices, codes and the words must be the same
    private static bool SameButForFigures(string one, string other)
    {
        var (a, b) = (Figures().Matches(one), Figures().Matches(other));
        if (a.Count != b.Count || Figures().Replace(one, "#") != Figures().Replace(other, "#"))
            return false;
        for (int i = 0; i < a.Count; i++)
        {
            var (x, y) = (double.Parse(a[i].Value, CultureInfo.InvariantCulture), double.Parse(b[i].Value, CultureInfo.InvariantCulture));
            if (!(Math.Abs(x - y) <= Math.Max(1e-3 * Math.Max(Math.Abs(x), Math.Abs(y)), 1.001 * Math.Min(LastDigit(a[i].Value), LastDigit(b[i].Value)))))
                return false;
        }
        return true;
    }

    // One unit of a printed figure's last digit
    private static double LastDigit(string figure)
    {
        var parts = figure.Split('E');
        var digits = parts[0].Contains('.') ? parts[0].Length - parts[0].IndexOf('.') - 1 : 0;
        return Math.Pow(10, (parts.Length > 1 ? int.Parse(parts[1], CultureInfo.InvariantCulture) : 0) - digits);
    }

    [GeneratedRegex(@"-?\d+\.\d+(E[+-]?\d+)?|\b\d{4,}\b")]
    private static partial Regex Figures();

    [Fact]
    public void Lines_are_one_only_where_their_figures_nearly_agree()
    {
        const string line = "loft\tcode\tstrays between sections 4 and 5 by 0.161 of its size, at (1.78776, -0.648239, 35.3444), past 0.05\t0";
        Assert.True(SameButForFigures(line, line.Replace("35.3444", "35.3437")));
        Assert.True(SameButForFigures(line, line.Replace("0.161", "0.162")));
        Assert.True(SameButForFigures("holds 1370 against 1571", "holds 1371 against 1571"));
        Assert.False(SameButForFigures("holds 1370 against 1571", "holds 1375 against 1571"));
        Assert.False(SameButForFigures(line, line.Replace("0.161", "0.163")));
        Assert.False(SameButForFigures(line, line.Replace("35.3444", "35.4")));
        Assert.False(SameButForFigures(line, line.Replace("-0.648239", "0.648239")));
        Assert.False(SameButForFigures(line, line.Replace("sections 4", "sections 3")));
        Assert.False(SameButForFigures(line, line.Replace("strays", "runs")));
        Assert.False(SameButForFigures(line, line + "\tx2"));
    }

    [Fact]
    public void No_scenarios_warning_is_lost()
    {
        // Each warning as often as it is handed to the caller, against the base's, as often: one lost, or one twice, shows
        var after = new List<string>();
        var apart = new List<string>();
        foreach (var (name, run) in Scenarios())
        {
            var given = Carried(run);
            var lines = given.Warnings.Select(d => Line(name, d)).ToList();
            after.AddRange(lines.Count == 0 ? [$"{name}{(char)9}(none)"] : lines);
            // The result holds its step's own warnings, the object those and every earlier step's (the owner's Q1)
            if (given is { Result: { } result, Made: { } made })
            {
                if (!result.SequenceEqual(made.WarningHistory.Own))
                    apart.Add($"{name}: the result's warnings aren't its object's own");
                if (Beyond(Counted(result.Select(d => Line(name, d))), Counted(made.Warnings.Select(d => Line(name, d)))) is { Count: > 0 } missing)
                    apart.Add($"{name}: the object lacks its result's {string.Join(", ", missing)}");
            }
            // (one warning, the same object: the kernel's attempts at a Boolean each say theirs, alike in words, as they did
            // before 0.11, and those are counted in the lists above)
            foreach (var twice in given.Warnings.GroupBy(w => w, ReferenceEqualityComparer.Instance).Where(g => g.Count() > 1))
                apart.Add($"{name}: {((Diagnostic)twice.Key!).Code} handed over {twice.Count()} times");
        }
        var before = Counted(Resource("warnings-carried.base.txt"));
        var intended = Resource("warnings-carried.intended.txt").Where(l => !l.StartsWith('#')).ToList();
        if (Environment.GetEnvironmentVariable("KERF_PROBE_WRITE") is { Length: > 0 } write)
            File.WriteAllText(write, string.Join((char)10, after.Order(StringComparer.Ordinal)) + (char)10);
        // The base less what the intended list says is gone, with what it says is new: the multiset expected now
        var expected = new Dictionary<string, int>(before, StringComparer.Ordinal);
        foreach (var line in intended)
        {
            var key = line[2..];
            expected[key] = expected.GetValueOrDefault(key) + (line.StartsWith("+ ", StringComparison.Ordinal) ? 1 : -1);
        }
        var now = Counted(after);
        var lost = Beyond(expected, now);
        var added = Beyond(now, expected);
        // Off Windows a figure's last printed digits may be others (ci.md: the platform's sines): a line lost and one added
        // that say the same but for their figures, each within a thousandth or a last digit, are one line. On Windows every digit counts
        if (!OperatingSystem.IsWindows())
            foreach (var line in lost.ToList())
                if (added.FindIndex(a => SameButForFigures(line, a)) is >= 0 and var match)
                {
                    lost.Remove(line);
                    added.RemoveAt(match);
                }
        // Nor is it fixed off Windows how many of the thread's attempts leave gaps: its groove's faces state a tolerance they
        // miss (Thread), so its cut is made several ways, each saying its own. One more of a warning it already gives is no
        // fault there; one fewer is still lost, and a warning of another code still isn't intended
        if (!OperatingSystem.IsWindows())
            foreach (var scenario in new[] { "cut the thread (parts)", "cut the thread (operator)" })
            {
                string again = scenario + (char)9 + "boolean.made-again-closed" + (char)9;
                if (expected.Any(e => e.Value > 0 && e.Key.StartsWith(again, StringComparison.Ordinal))
                    && added.FindIndex(line => line.StartsWith(again, StringComparison.Ordinal)) is >= 0 and var once)
                    added.RemoveAt(once);
            }
        Assert.True(lost.Count == 0, "Lost:" + (char)10 + string.Join((char)10, lost));
        Assert.True(added.Count == 0, "Not intended:" + (char)10 + string.Join((char)10, added));
        Assert.True(apart.Count == 0, string.Join((char)10, apart));
    }

    /// <summary>
    /// Chains of steps: what the first step warned of is on the last object, each warning once, however many steps after
    /// it (the owner's Q1), including the base's chains whose earlier warnings a later step dropped (review 1 of ERR).
    /// </summary>
    public static IEnumerable<(string Name, Func<ModelShape> First, Func<ModelShape, object?> Then)> Chains()
    {
        yield return ("text, extruded, split", () => new Text("test", 2, new ModelTextOptions { Font = "__missing_build123d_font__" }),
                      t => Ops.Split(Ops.Extrude(t, 1).Value, Frame3D.At(new Point3D(0, 0, 0.5), zDirection: new Vector3D(0, 0, 1)), Keep.Both));
        yield return ("text, extruded, its box", () => new Text("test", 2, new ModelTextOptions { Font = "__missing_build123d_font__" }),
                      t => Ops.BoundingBox(Ops.Extrude(t, 1).Value));
        yield return ("flipped STL's solid, moved, joined", () => Ops.MeshToSolid(FlippedStl()).Value,
                      m => ((Part)m).Moved(Placement.Translation(1, 0, 0)) + new Box(5, 5, 5));
        yield return ("offset squares, extruded, mirrored", () => Ops.Offset(new Rectangle(10, 10) + Placement.Translation(20, 0, 0) * new Rectangle(2, 2), -1.5).Value,
                      o => Ops.Mirror(Ops.Extrude(o, 2).Value, Frame3D.XZ));
        // A swept disc warned that it fell back on the Frenet frame; the sweep now uses the frame asked or fails (kernel
        // decision 3383), so a loft that falls back is the first step that warns
        yield return ("fallen-back loft, mirrored, moved", () => Ops.Loft(FiveEllipses(1.5).Select(w => (Shape)w), Throughout).Value.Part,
                      s => Ops.Mirror([s], Frame3D.XZ).Moved(Placement.Translation(0, 0, 1)));
        // Review 2's B1: Project read its objects before its step, so its projection lost their warnings
        yield return ("offset squares, raised, projected", () => Ops.Offset(new Rectangle(10, 10) + Placement.Translation(20, 0, 0) * new Rectangle(2, 2), -1.5).Value,
                      o => Ops.Project(new List<ModelShape> { o.Moved(Placement.Translation(0, 0, 5)) }, Frame3D.XY));
    }

    [Fact]
    public void A_chains_last_object_carries_every_earlier_warning_once()
    {
        var wrong = new List<string>();
        foreach (var (name, first, then) in Chains())
        {
            var start = first();
            var earlier = start.Warnings;
            if (earlier.IsEmpty)
            {
                wrong.Add($"{name}: its first step warned of nothing, so it proves nothing");
                continue;
            }
            var given = Carried(() => then(start));
            foreach (var warning in earlier)
                if (given.Warnings.Count(w => w == warning) != 1)
                    wrong.Add($"{name}: {warning.Code} is on its last object {given.Warnings.Count(w => w == warning)} times");
        }
        Assert.True(wrong.Count == 0, string.Join((char)10, wrong));
    }
}
