using System.Globalization;

namespace Kerf.Modeling;

internal static partial class ControlledLoft
{
    /// <summary>
    /// The connectors a loft's tag sets make (decision 3280): each tag's one point on each section with edges joined to its
    /// point on the next, as a connector given would be, its section counted as <see cref="LoftConnector.Section"/> counts
    /// them (points included). A tag missing from a section fails with <see cref="ModelingDiagnostics.TagNotFound"/>, one on
    /// two points of a section with <see cref="ModelingDiagnostics.TagAmbiguous"/>, both with the value <c>section</c>; a
    /// tag on a hole's loop of one section and on the outer loop of the next with
    /// <see cref="ModelingDiagnostics.LoftTagLoopsDiffer"/>. A point section takes no tag: the loft runs to it from every
    /// point of its neighbor already.
    /// </summary>
    private static List<(LoftConnector Connector, string Tag)> TagConnectors(IReadOnlyList<IShape>? objects, ModelLoftOptions options,
        int count, Func<int, bool> isTip, int first, List<Section> sections, List<List<Section>> holes, LoftPairing pairing)
    {
        var made = new List<(LoftConnector, string)>();
        if (options.Tags.IsEmpty)
            return made;
        var closed = options.Closed;
        foreach (var tag in options.Tags)
        {
            // Each section's point, and the loop it lies on (-1 the outer, else the hole)
            var points = new Point3D?[count];
            var loops = new int[count];
            for (int s = 0; s < count; s++)
            {
                if (isTip(s))
                    continue;
                points[s] = TaggedPointOn(objects, s, tag, sections[s - first].Given);
                loops[s] = LoopOf(sections[s - first], holes[s - first], points[s]!.Value, pairing);
                OnItsLoop(tag, s, points[s]!.Value, loops[s] < 0 ? sections[s - first] : holes[s - first][loops[s]], sections[s - first], pairing);
            }
            for (int s = 0; s < (closed ? count : count - 1); s++)
            {
                var next = (s + 1) % count;
                if (isTip(s) || isTip(next))
                    continue;
                if ((loops[s] < 0) != (loops[next] < 0))
                    throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.LoftTagLoopsDiffer, string.Create(CultureInfo.InvariantCulture,
                        $"The tag \"{tag}\" is on {(loops[s] < 0 ? "the outer wire" : "a hole")} of section {s + 1} and on {(loops[next] < 0 ? "the outer wire" : "a hole")} of section {next + 1}: a tag joins two holes or two outer wires."))
                        .WithIds(tag).WithValue("section", s).WithShapes(sections[s - first].Given, sections[next - first].Given)]);
                made.Add((new LoftConnector(s, new SectionPoint.Near(points[s]!.Value), new SectionPoint.Near(points[next]!.Value)), tag));
            }
        }
        return made;
    }

    /// <summary>
    /// A tag's point on the one section of a loft to a point (decision 83301): an edge of the solid runs from it to the
    /// point. There is no next section to join it to, so no connector says it.
    /// </summary>
    private static Point3D TagPointOn(IReadOnlyList<IShape>? objects, int s, string tag, Section section, LoftPairing pairing)
    {
        var point = TaggedPointOn(objects, s, tag, section.Given);
        OnItsLoop(tag, s, point, section, section, pairing);
        return point;
    }

    // On its section, within a millionth of the section's size, or said with its tag (review 1)
    private static void OnItsLoop(string tag, int s, Point3D point, Section loop, Section section, LoftPairing pairing)
    {
        var off = loop.Project(point, pairing).Distance;
        if (off > 1e-6 * Math.Max(1, section.Size))
            throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.LoftPointOffSection, string.Create(CultureInfo.InvariantCulture,
                $"The tag \"{tag}\"'s point on section {s + 1} is {off:G3} mm off the section, so it can't be joined to the next."))
                .WithIds(tag).WithValue("section", s).WithValue("distance", off).WithShapes(section.Given)]);
    }

    /// <summary>The one point of section <paramref name="s"/> carrying <paramref name="tag"/>, or the failure saying why not.</summary>
    private static Point3D TaggedPointOn(IReadOnlyList<IShape>? objects, int s, string tag, Shape section)
    {
        if (objects is null || s >= objects.Count || objects[s] is not ModelShape holder)
            throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.TagNotFound, string.Create(CultureInfo.InvariantCulture,
                $"Section {s + 1} is a bare shape, which carries no tags, so the tag \"{tag}\" can't be found on it: give the tagged object (a Sketch, Curve or face of one) as the section."))
                .WithIds(tag).WithValue("section", s).WithShapes(section)]);
        var found = holder.TaggedPoints(tag);
        if (!found.TryGetValue(out var points))
        {
            var cause = found.Diagnostics.First(d => d.IsError);
            throw Failures.Failed([Diagnostic.Error(cause.Code, string.Create(CultureInfo.InvariantCulture, $"Section {s + 1}: {cause.Message}"))
                .WithIds(tag).WithValue("section", s).WithShapes(section)]);
        }
        if (points.Length != 1)
            throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.TagAmbiguous, string.Create(CultureInfo.InvariantCulture,
                $"The tag \"{tag}\" names {points.Length} points of section {s + 1}, where a loft joins one point of each section."))
                .WithIds(tag).WithValue("section", s).WithValue("matches", points.Length).WithShapes(section)]);
        return points[0].Point;
    }

    /// <summary>The loop of a section a point lies nearest: -1 its outer wire, else its hole's index.</summary>
    private static int LoopOf(Section outer, List<Section> holes, Point3D p, LoftPairing pairing)
    {
        var (best, which) = (outer.Project(p, pairing).Distance, -1);
        for (int h = 0; h < holes.Count; h++)
        {
            var d = holes[h].Project(p, pairing).Distance;
            if (d < best)
                (best, which) = (d, h);
        }
        return which;
    }
}
