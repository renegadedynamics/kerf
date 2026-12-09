using System.Collections.Immutable;
using System.Globalization;
using System.Reflection;
using System.Text;
using Kerf.Construction;
using Kerf.Meshing;
using Ops = Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests.Topology;

using Kerf.Modeling;

/// <summary>
/// Unit ERR's proof that no warning is lost now that the objects carry them (decisions 60001 and 60002): each scenario's
/// warnings, by code, first line and how many shapes each names, were written on the base (0.11's integration before ERR,
/// <c>warnings-carried.base.txt</c>) as a capture scope round the call and the call's result gave them; here they are read
/// from the result, the object that carries them, the mesh, or the failure a value that can't carry them throws. Every
/// line of the base is here; a line here that isn't there is one <c>warnings-carried.intended.txt</c> lists, a warning
/// the base lost (Split's Boolean's, gap G7).
/// </summary>
public class WarningsCarriedTests
{
    private static T Fixture<T>(Type type, string name, params object[] args) =>
        (T)type.GetMethod(name, BindingFlags.NonPublic | BindingFlags.Static)!.Invoke(null, args)!;

    private static Stream Stl(int[] corners)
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

    private static (Shape Part, Shape Tool) Thread() => BooleanIssueShapes.Thread(8.0, 0.7, 1.65, 2.0, 20.0, 15.0);

    private static Part FilletedCylinder() => Fixture<Part>(typeof(Exchange.MeshDeflectionWarningTests), "FilletedCylinder");

    /// <summary>The scenarios: each runs one public call, giving what it gave.</summary>
    public static IEnumerable<(string Name, Func<object?> Run)> Scenarios()
    {
        yield return ("offset two squares inwards", () => Ops.Offset(new Rectangle(10, 10) + Placement.Translation(20, 0, 0) * new Rectangle(2, 2), -1.5));
        yield return ("offset a square and a disc inwards", () => Ops.Offset(new Rectangle(20, 20) + Placement.Translation(30, 0) * new Circle(1), -2));
        yield return ("tessellate a filleted cylinder finely", () => FilletedCylinder().Tessellate(0.005, Angle.FromRadians(0.5)));
        yield return ("triangulate a filleted cylinder finely", () => FilletedCylinder().Triangulate(0.005, Angle.FromRadians(0.5), isRelative: true));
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
        yield return ("offset the S curve", () => Ops.Offset(new Curve(Text.Make("S", 10, "Liberation Sans").Value.Faces()[0].OuterWire().Value), 0.705));
        yield return ("text in a missing font (constructor)", () => new Text("test", 2, font: "__missing_build123d_font__"));
        yield return ("text in a missing font (Make)", () => Text.Make("test", 2, font: "__missing_build123d_font__"));
        yield return ("triangulate a cusp beside a cube", () => new Part(Fixture<Shape>(typeof(EmptyFaceMeshTests), "CuspAndCube")).Triangulate());
        yield return ("volume of a flipped STL", () => FlippedStl().Volume);
        yield return ("cut a block by a flipped STL", () => new Box(40, 40, 40, align: Align.Minimum).Located(Placement.At(new Point3D(-5, -5, -5))).Subtract(FlippedStl()));
        yield return ("sweep a disc along a bend", () => Ops.Sweep((Shape)Fixture<Face>(typeof(SweepFramesTests), "Disc"), (Shape)Fixture<Edge>(typeof(SweepFramesTests), "Path")));
        yield return ("hole through a pinned plate", () =>
        {
            var pinned = new Box(40, 30, 10) + Placement.Translation(0, 0, 8.5) * new Cylinder(1, 5);
            return Ops.CutHole(pinned, [Placement.FromFrame(Frame3D.At(new Point3D(0, 0, 11), zDirection: new Vector3D(0, 0, 1)))], 2);
        });
        yield return ("split the thread by a plane", () => { var (p, _) = Thread(); return Ops.Split(new Part(p), Frame3D.At(new Point3D(0, 0, 10), zDirection: new Vector3D(0, 0, 1)), Keep.Both); });
    }

    private static string Line(string scenario, Diagnostic d) =>
        string.Join((char)9, scenario, d.Code.Value, d.Message.Split((char)10)[0], d.Shapes.Length);

    // What the call gave: a failure's diagnostics, a result's and its object's, an object's, a mesh's
    private static IEnumerable<Diagnostic> Carried(Func<object?> run)
    {
        object? made;
        try
        {
            made = run();
        }
        catch (ModelingException e)
        {
            return e.Diagnostics;
        }
        if (made is not null && made.GetType() is { IsGenericType: true } type && type.GetGenericTypeDefinition() == typeof(Result<>))
        {
            var diagnostics = (ImmutableArray<Diagnostic>)type.GetProperty("Diagnostics")!.GetValue(made)!;
            bool success = (bool)type.GetProperty("IsSuccess")!.GetValue(made)!;
            return [.. diagnostics, .. (success && type.GetProperty("Value")!.GetValue(made) is ModelShape shape ? shape.Warnings : [])];
        }
        return made switch
        {
            Result r => r.Diagnostics,
            ModelShape s => s.Warnings,
            ViewerMesh m => m.Warnings,
            _ => [],
        };
    }

    private static string[] Resource(string name)
    {
        using var stream = typeof(WarningsCarriedTests).Assembly.GetManifestResourceStream("Topology." + name)!;
        using var reader = new StreamReader(stream);
        return reader.ReadToEnd().Split((char)10, StringSplitOptions.RemoveEmptyEntries);
    }

    [Fact]
    public void No_scenarios_warning_is_lost()
    {
        var after = new SortedSet<string>(StringComparer.Ordinal);
        foreach (var (name, run) in Scenarios())
        {
            var lines = Carried(run).Select(d => Line(name, d)).ToList();
            after.UnionWith(lines.Count == 0 ? [$"{name}\t(none)"] : lines);
        }
        var before = new SortedSet<string>(Resource("warnings-carried.base.txt"), StringComparer.Ordinal);
        var intended = new SortedSet<string>(Resource("warnings-carried.intended.txt").Where(l => !l.StartsWith('#')), StringComparer.Ordinal);
        if (Environment.GetEnvironmentVariable("KERF_PROBE_WRITE") is { Length: > 0 } write)
            File.WriteAllText(write, string.Join((char)10, after) + (char)10);
        // A scenario that warned of nothing before and warns now has its "(none)" line among the intended
        var lost = before.Where(l => !after.Contains(l) && !intended.Contains("- " + l)).ToList();
        var added = after.Where(l => !before.Contains(l) && !intended.Contains("+ " + l)).ToList();
        Assert.True(lost.Count == 0, "Lost:" + (char)10 + string.Join((char)10, lost));
        Assert.True(added.Count == 0, "Not intended:" + (char)10 + string.Join((char)10, added));
    }
}
