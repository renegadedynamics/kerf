// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Collections.Immutable;
using System.Globalization;
using Kerf.Engine.Fillets;
using Kerf.Engine.Fillets.Api;
using Kerf.Geometry;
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

    /// <summary>The reasons ChFi3d's fillet was refused for a corner, or none.</summary>
    public static ImmutableArray<Diagnostic> Reasons(MakeFillet fillet, Shape shape, EdgeFillet[] specs) =>
        [.. fillet.InternalBuilder().PatchesOffTheBall.Where(static c => c.Refused).Select(c => Reason(c, shape, specs))];

    /// <summary>The corners of two rounds ChFi3d's fillet was refused for.</summary>
    public static Vertex[] Refused(MakeFillet fillet) =>
        [.. fillet.InternalBuilder().PatchesOffTheBall.Where(static c => c.Refused && c.Rounds == 2).Select(static c => c.Corner)];

    private static Diagnostic Warning(PatchedCorner corner, EdgeFillet[] specs) =>
        Told(corner, specs, Diagnostic.Warning(FilletDiagnostics.CornerPatched,
            $"The fillet's corner at {At(corner)}, where {corner.SharpEdges} edges meet and {(corner.Rounds == 1 ? "one of them is" : $"{corner.Rounds} of them are")} rounded, "
            + $"isn't held to the radius: it is filled with a smooth patch, which is about {Off(corner)} off what a ball rolling along the edges leaves. "
            + "Its volume and distances are out by as much there; the rounds along the edges are right."));

    private static Diagnostic Reason(PatchedCorner corner, Shape shape, EdgeFillet[] specs)
    {
        string size = specs.All(s => s.EndRadius is null && s.Radius == specs[0].Radius) ? $" with a radius of {Number(specs[0].Radius)}" : "";
        string where = corner.Rounds < 2 ? "where one of them ends at a corner"
            : $"where two of them meet at a corner{(FilletLimits.MeetAtDifferentAngles(shape, AtCorner(corner, specs)) ? " at different angles" : "")}";
        return Told(corner, specs, Diagnostic.Error(FilletDiagnostics.Failed,
            $"The fillet{size} on {(specs.Length == 1 ? "this edge" : $"these {specs.Length} edges")} is {(specs.Length == 1 ? "wrong where it ends at a corner" : $"wrong {where}")}, at {At(corner)}: "
            + $"the patch that fills the corner is about {Off(corner)} off what a ball rolling along the edges leaves, "
            + "and this case can't be built yet: try a smaller radius."));
    }

    // The edges at the corner, the figures as values for a program
    private static Diagnostic Told(PatchedCorner corner, EdgeFillet[] specs, Diagnostic said)
    {
        said = said.WithShapes([corner.Corner, .. AtCorner(corner, specs).Select(static e => (Shape)e)]).WithValue("radius", corner.Radius);
        return double.IsFinite(corner.Off) ? said.WithValue("off", corner.Off) : said;
    }

    private static Edge[] AtCorner(PatchedCorner corner, EdgeFillet[] specs) =>
        [.. specs.Select(static s => s.Edge).Where(e => e.AllVertices().Any(v => v.IsSame(corner.Corner)))];

    private static string Off(PatchedCorner corner) =>
        double.IsFinite(corner.Off) ? $"{Number(corner.Off, 2)} ({Number(corner.Off / corner.Radius, 2)} of the radius)" : "an unknown distance";

    private static string At(PatchedCorner corner)
    {
        Point3D p = corner.Corner.Point;
        return $"({Number(p.X)}, {Number(p.Y)}, {Number(p.Z)})";
    }

    private static string Number(double value, int digits = 6) => value.ToString("G" + digits, CultureInfo.InvariantCulture);
}
