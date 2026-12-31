// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Globalization;
using Kerf.Construction;
using Kerf.Engine.Fillets;
using Kerf.Engine.Fillets.Api;
using Kerf.Topology;

namespace Kerf.Fillets;

/// <summary>
/// What a fillet says of the corners ChFi3d filled with a patch that isn't what the rolling ball leaves there (lane MEC; decisions
/// 87301 and 87302): a warning for each where the fillet is built, at corners of more than three edges, and the reason where it's refused.
/// </summary>
internal static class PatchedCorners
{
    /// <summary>A warning for each corner of the fillet, as built, whose patch is off the ball.</summary>
    public static ImmutableArray<Diagnostic> Warnings(MakeFillet fillet, EdgeFillet[] specs) =>
        [.. fillet.InternalBuilder().PatchesOffTheBall.Where(static c => !c.Refused).Select(c => Warning(c, specs))];

    /// <summary>The reasons ChFi3d's fillet was refused for a corner, or none; those near enough to have been kept but for the others last (decision 95903).</summary>
    public static ImmutableArray<Diagnostic> Reasons(MakeFillet fillet, Shape shape, EdgeFillet[] specs) =>
        [.. fillet.InternalBuilder().PatchesOffTheBall.Where(static c => c.Refused).OrderBy(static c => c.Near).Select(c => Reason(c, shape, specs))];

    /// <summary>The corners of two rounds ChFi3d's fillet was refused for.</summary>
    public static Vertex[] Refused(MakeFillet fillet) =>
        [.. fillet.InternalBuilder().PatchesOffTheBall.Where(static c => c.Refused && c.Rounds == 2).Select(static c => c.Corner)];

    /// <summary>The corners a fillet or chamfer failed at though what runs along its edges was made, each with its reason (decision 195902); none
    /// where it failed elsewhere.</summary>
    /// <param name="builder">What failed.</param>
    /// <param name="specs">Each edge asked for, with its radius or length.</param>
    /// <param name="what">A fillet or a chamfer.</param>
    /// <param name="size">What its size is called: a radius or a length.</param>
    public static ImmutableArray<Diagnostic> Unbuilt(FilletBuilderBase builder, IReadOnlyList<(Edge Edge, double Size)> specs, string what, string size)
    {
        var found = ImmutableArray.CreateBuilder<Diagnostic>();
        for (int i = 1; i <= builder.FaultyVertexCount; i++)
        {
            Vertex at = builder.FaultyVertex(i);
            if (found.Any(d => d.Shapes[0].IsSame(at)) || builder.PatchesOffTheBall.Any(p => p.Refused && p.Corner.IsSame(at)))
            {
                continue;
            }
            (Edge Edge, double Size)[] there = [.. specs.Where(s => s.Edge.AllVertices().Any(v => v.IsSame(at)))];
            string done = what == "fillet" ? "rounded" : "chamfered";
            string which = there.Length switch
            {
                0 => $"where an edge {done} with those asked for ends",
                1 => $"where one edge that is {done} ends",
                _ => $"where {there.Length} edges that are {done} meet",
            };
            found.Add(Diagnostic.Error(FilletDiagnostics.Failed,
                $"The {what} couldn't be built at the corner at {LocalFrame.Said(at.Point, static c => Number(c))}, {which}: it was made along the edges, but no face was found that closes it there. Try a smaller {size}, or another for one of the edges.")
                .WithShapes([at, .. there.Select(static s => (Shape)s.Edge)]).WithValue(size, there.Length > 0 ? there.Max(static s => s.Size) : specs.Max(static s => s.Size)));
        }
        return found.ToImmutable();
    }

    private static Diagnostic Warning(PatchedCorner corner, EdgeFillet[] specs) =>
        Told(corner, specs, Diagnostic.Warning(FilletDiagnostics.CornerPatched,
            $"The fillet's corner at {At(corner)}, where {corner.SharpEdges} edges meet and {(corner.Rounds == 1 ? "one of them is" : $"{corner.Rounds} of them are")} rounded, "
            + $"isn't held to the radius: it is filled with a smooth patch, which is about {Off(corner)} off what a ball rolling along the edges leaves. "
            + "Its volume and distances are out by as much there; the rounds along the edges are right."
            + (corner.SharpEdges == 3 ? " Near its tip the patch can fold slightly, over up to about 4% of its area." : "")));

    private static Diagnostic Reason(PatchedCorner corner, Shape shape, EdgeFillet[] specs)
    {
        string size = specs.All(s => !s.Varies && s.Radius == specs[0].Radius) ? $" with a radius of {Number(specs[0].Radius)}" : "";
        string where = corner.Rounds < 2 ? "where one of them ends at a corner"
            : $"where two of them meet at a corner{(FilletLimits.MeetAtDifferentAngles(shape, AtCorner(corner, specs)) ? " at different angles" : "")}";
        return Told(corner, specs, Diagnostic.Error(FilletDiagnostics.Failed,
            $"The fillet{size} on {(specs.Length == 1 ? "this edge" : $"these {specs.Length} edges")} is {(specs.Length == 1 ? "wrong where it ends at a corner" : $"wrong {where}")}, at {At(corner)}: "
            + (double.IsFinite(corner.Off) ? $"the patch that fills the corner is about {Off(corner)} off what a ball rolling along the edges leaves, and this case can't be built yet. "
                                            + "A smaller radius helps only where the faces there curve or a round runs past a face's end: elsewhere the patch is off by the same share of any radius."
                                          : "the two rounds' meeting wasn't found, and the patch in its place couldn't be shown to be what a ball rolling along the edges leaves, and this case can't be built yet. A smaller radius may help.")));
    }

    // The edges at the corner, the figures as values for a program
    private static Diagnostic Told(PatchedCorner corner, EdgeFillet[] specs, Diagnostic said)
    {
        said = said.WithShapes([corner.Corner, .. AtCorner(corner, specs).Select(static e => (Shape)e)])
                   .WithValue("radius", double.IsNaN(corner.Radius) ? specs.Max(static s => s.Largest) : corner.Radius);
        return double.IsFinite(corner.Off) ? said.WithValue("off", corner.Off) : said;
    }

    private static Edge[] AtCorner(PatchedCorner corner, EdgeFillet[] specs) =>
        [.. specs.Select(static s => s.Edge).Where(e => e.AllVertices().Any(v => v.IsSame(corner.Corner)))];

    private static string Off(PatchedCorner corner) =>
        $"{Number(corner.Off, 2)} ({Number(corner.Off / corner.Radius, 2)} of the radius)";

    private static string At(PatchedCorner corner) => LocalFrame.Said(corner.Corner.Point, static c => Number(c));

    private static string Number(double value, int digits = 6) => value.ToString("G" + digits, CultureInfo.InvariantCulture);
}
