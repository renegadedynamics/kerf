// Swarf's request 67 (decision 91151): a face of a swept surface (turned or extruded) whose basis curve is trimmed short of
// the face, its pcurves reaching past the trim (valid: the face is the surface evaluated there, decisions 2683 and 2977),
// written to STEP and read back. The writer wrote the basis cut to its trim, so the surface read back stopped short of the
// face's edges: Swarf's turned bowl came back with edges 3.57 mm off its surface (tolerances of 6.78), called valid, its
// loose box 2.98 mm short at each end. Each case is checked against the shape before writing: its volume, both its boxes,
// and the read-back shape's tolerances, which hold its edges to its surfaces.
using System.Text;
using Kerf.Exchange;
using Kerf.Engine.Topology.Brep;
using Xunit.Abstractions;
using static Kerf.Modeling.Operations;

namespace Kerf.Modeling.Tests;

using Kerf.Modeling;
using Edge = Kerf.Topology.Edge;
using Vertex = Kerf.Topology.Vertex;

public class StepSweptReachTests(ITestOutputHelper output)
{
    private static Point3D P(double x, double y) => new(x, y, 0);

    // Swarf's turned bowl: a Bézier side (20, 0) to (40, 60) through (35, 10) and (30, 40), closed by the rim, the axis and
    // the floor, turned about the axis
    private static Part Bowl()
    {
        Point3D[] side = [P(20, 0), P(35, 10), P(30, 40), P(40, 60)];
        Curve outline = new Curve().Add([new Bezier(side), new Polyline(side[^1], P(0, 60), P(0, 0), side[0])]).Value;
        return Revolve(Frame3D.XZ * FillOutline(outline).Value, Axis3D.ZAxis).Value;
    }

    // The same outline extruded 10: a Bézier side, a surface of linear extrusion
    private static Part Prism()
    {
        Point3D[] side = [P(20, 0), P(35, 10), P(30, 40), P(40, 60)];
        Curve outline = new Curve().Add([new Bezier(side), new Polyline(side[^1], P(0, 60), P(0, 0), side[0])]).Value;
        return Extrude(FillOutline(outline).Value, 10).Value;
    }

    private static string Brep(IShape shape)
    {
        var stream = new MemoryStream();
        Assert.True(Exporters3D.ExportBrep(shape, stream).IsSuccess);
        return Encoding.ASCII.GetString(stream.ToArray());
    }

    // The shape with its swept surfaces' basis curves trimmed to [a, b] in the BRep text (a surface of extrusion's record,
    // 6 and a direction, or of revolution's, 7, a point and a direction, followed by its basis curve: a trim of [0, 1]
    // narrowed, any other curve trimmed): the faces' pcurves still reach 0 and 1, past the trim
    private static Part Narrowed(Part part, double a, double b)
    {
        string text = Brep(part).Replace("\r\n", "\n");
        int surfaces = text.IndexOf("\nSurfaces ", StringComparison.Ordinal), end = text.IndexOf("\nTriangulations ", StringComparison.Ordinal);
        var lines = text[surfaces..end].Split('\n').ToList();
        string trim = FormattableString.Invariant($"8 {a} {b}");
        int count = 0;
        for (int i = 0; i + 1 < lines.Count; i++)
        {
            string[] words = lines[i].Split(' ', StringSplitOptions.RemoveEmptyEntries);
            if ((words.Length == 4 && words[0] == "6") || (words.Length == 7 && words[0] == "7"))
            {
                if (lines[i + 1].Trim() == "8 0 1")
                {
                    lines[i + 1] = trim;
                }
                else
                {
                    lines.Insert(i + 1, trim);
                }
                count++;
                i++;
            }
        }
        Assert.True(count > 0);
        var read = Importers.ImportBrep(new MemoryStream(Encoding.ASCII.GetBytes(text[..surfaces] + string.Join('\n', lines) + text[end..]))).Value;
        return new Part([read.Solids().Single()]);
    }

    private static Part RoundTrip(Part part)
    {
        var stream = new MemoryStream();
        Assert.True(Exporters3D.ExportStep(part, stream).IsSuccess);
        stream.Position = 0;
        var read = Importers.ImportStep(stream);
        Assert.True(read.IsSuccess, read.Error?.Message);
        Assert.Empty(read.Diagnostics);
        return new Part([read.Value.Solids().Single()]);
    }

    private static double LargestTolerance(Part part)
    {
        double largest = 0;
        foreach (Edge edge in part.Edges())
        {
            largest = Math.Max(largest, Tool.Tolerance(edge));
        }
        foreach (Vertex vertex in part.Vertices())
        {
            largest = Math.Max(largest, Tool.Tolerance(vertex));
        }
        return largest;
    }

    private void AssertSame(Part before, Part after)
    {
        var (opt0, loose0) = (before.Bounds().Value, before.Bounds(false).Value);
        var (opt1, loose1) = (after.Bounds().Value, after.Bounds(false).Value);
        output.WriteLine($"volume {before.Volume:R} -> {after.Volume:R}; largest tolerance {LargestTolerance(before):E2} -> {LargestTolerance(after):E2}");
        output.WriteLine($"optimal {opt0} -> {opt1}; loose {loose0} -> {loose1}");
        Assert.True(after.IsValid);
        // Its edges on its surfaces: the tolerances of a model written in 1e-7's precision
        Assert.True(LargestTolerance(after) <= 1e-6, $"largest tolerance {LargestTolerance(after)}");
        Assert.Equal(before.Volume, after.Volume, 1e-7 * before.Volume);
        Check.AlmostEqual(opt0.Minimum, opt1.Minimum, 6);
        Check.AlmostEqual(opt0.Maximum, opt1.Maximum, 6);
        // The loose box holds the optimal box (within its growth), and is near it here, as before writing
        Assert.True(loose1.Minimum.X <= opt1.Minimum.X + 1e-9 && loose1.Minimum.Y <= opt1.Minimum.Y + 1e-9 && loose1.Minimum.Z <= opt1.Minimum.Z + 1e-9);
        Assert.True(loose1.Maximum.X >= opt1.Maximum.X - 1e-9 && loose1.Maximum.Y >= opt1.Maximum.Y - 1e-9 && loose1.Maximum.Z >= opt1.Maximum.Z - 1e-9);
        Assert.True((loose1.Minimum - loose0.Minimum).Magnitude <= 1e-3 + (loose0.Maximum - opt0.Maximum).Magnitude + (loose0.Minimum - opt0.Minimum).Magnitude);
    }

    [Theory]
    [InlineData(0.1, 0.9)]
    [InlineData(0.3, 0.5)]
    public void A_turned_face_past_its_meridians_trim_is_written_whole(double a, double b)
    {
        var bowl = Narrowed(Bowl(), a, b);
        Assert.True(bowl.IsValid);
        // Before writing: the face holds the whole side, z 0 to 60, radius to 40
        Check.AlmostEqual(60, bowl.Bounds(false).Value.Maximum.Z, 6);
        Check.AlmostEqual(Bowl().Volume, bowl.Volume, 6);
        AssertSame(bowl, RoundTrip(bowl));
    }

    [Fact]
    public void A_turned_face_within_its_meridian_is_written_as_before()
    {
        var bowl = Bowl();
        AssertSame(bowl, RoundTrip(bowl));
    }

    [Theory]
    [InlineData(0.1, 0.9)]
    [InlineData(0.3, 0.5)]
    public void An_extruded_face_past_its_curves_trim_is_written_whole(double a, double b)
    {
        var prism = Narrowed(Prism(), a, b);
        Assert.True(prism.IsValid);
        Check.AlmostEqual(Prism().Volume, prism.Volume, 6);
        AssertSame(prism, RoundTrip(prism));
    }

    [Fact]
    public void A_file_whose_surface_stops_short_of_its_face_is_read_with_a_warning()
    {
        // Swarf's narrowed bowl side as Kerf 0.11's writer wrote it (decision 91152): its meridian cut to [0.1, 0.9], so the
        // face's edges, the circles at z = 0 and 60, lie 3.57 mm off the surface read; the read grew their tolerances to
        // 6.78 and called the face valid, saying nothing
        using Stream stream = typeof(StepSweptReachTests).Assembly.GetManifestResourceStream("Exchange.Issues.short-meridian.step")!;
        var read = Importers.ImportStep(stream);
        Assert.True(read.IsSuccess, read.Error?.Message);
        var warning = Assert.Single(read.Diagnostics, d => d.Code == ExchangeDiagnostics.ToleranceGrown);
        output.WriteLine(warning.Message);
        Assert.Equal(Severity.Warning, warning.Severity);
        Assert.True(warning.TryGetValue("count", out double count) && count >= 2);
        Assert.True(warning.TryGetValue("largest", out double largest));
        Assert.Equal(6.78203832510628, largest, 1e-6);
        Assert.True(warning.TryGetValue(DiagnosticValue.Limit, out double limit));
        Assert.Equal(1, limit);
        Assert.Contains("6.78204 mm", warning.Message, StringComparison.Ordinal);
    }
}
