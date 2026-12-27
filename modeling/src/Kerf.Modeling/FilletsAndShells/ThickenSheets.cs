using System.Globalization;
using Kerf.Offsets;

namespace Kerf.Modeling;

/// <summary>
/// Faces thickened together that meet at bends, thickened as one sheet (decision 88801): one offset of them all, mitred where they
/// bend, closed along the sheet's free edges.
/// </summary>
internal static class ThickenSheets
{
    /// <summary>Faces that hang together by the edges they share, all thickened to one side of the sheet, with its corners.</summary>
    internal sealed class Sheet(List<int> faces, List<ThickenCorners.Corner> corners)
    {
        /// <summary>The faces, by their places among those thickened, in order.</summary>
        internal List<int> Faces { get; } = faces;

        internal List<ThickenCorners.Corner> Corners { get; } = corners;

        /// <summary>Whether slabs of its faces, fused, are sure to be wrong at one of its corners.</summary>
        internal bool SlabsWrong => Corners.Any(c => c.Wrong);

        /// <summary>Why it couldn't be thickened as one, or null.</summary>
        internal string? Why { get; set; }
    }

    /// <summary>The sheets of two faces or more among <paramref name="faces"/>: joined where just two of them share an edge and
    /// are thickened to the same side of it, each by the sign of <paramref name="way"/> along its normal.</summary>
    internal static List<Sheet> Of(IReadOnlyList<Face> faces, IReadOnlyList<double> way, IReadOnlyList<ThickenCorners.Corner> corners)
    {
        int[] of = [.. Enumerable.Range(0, faces.Count)];
        int Root(int i)
        {
            while (of[i] != i)
                i = of[i] = of[of[i]];
            return i;
        }
        foreach (var (_, at) in ThickenCorners.Meeting(faces))
            if (at.Count == 2 && at[0].Face != at[1].Face && OneSide(at[0], at[1], way))
            {
                var (a, b) = (Root(at[0].Face), Root(at[1].Face));
                of[Math.Max(a, b)] = Math.Min(a, b);
            }
        return [.. Enumerable.Range(0, faces.Count).GroupBy(Root).Where(g => g.Count() > 1)
            .Select(g => new Sheet([.. g], [.. corners.Where(c => Root(c.First) == g.Key && Root(c.Second) == g.Key)]))];
    }

    // Two faces that share an edge are thickened to one side of it where each, turned to the side it is thickened to, walks the
    // edge the other way
    private static bool OneSide((int Face, Edge As) a, (int Face, Edge As) b, IReadOnlyList<double> way) =>
        (a.As.Orientation == b.As.Orientation) != (way[a.Face] < 0 == way[b.Face] < 0);

    /// <summary>
    /// The sheet thickened as one by <paramref name="amount"/>, to the side its faces' <paramref name="way"/> says and, where
    /// <paramref name="both"/>, the other too: the solids, or null, with <see cref="Sheet.Why"/>. Mitred where it bends; where that
    /// can't be built, round, and said (decision 88803).
    /// </summary>
    internal static List<Shape>? Joined(Sheet sheet, IReadOnlyList<Face> faces, IReadOnlyList<double> way, double amount, bool both, double tolerance)
    {
        var turned = sheet.Faces.Select(i => way[i] < 0 ? (Face)faces[i].Reversed() : faces[i]).ToList();
        if (ThickenCorners.Meeting(turned).Any(m => m.At.Count > 2))
        {
            sheet.Why = "more than two of them meet at one edge";
            return null;
        }
        var shell = Shell.Create(turned);
        if (Built(JoinKind.Intersection, out var why) is { } mitred)
            return mitred;
        if (Built(JoinKind.Arc, out _) is not { } round)
        {
            sheet.Why = why;
            return null;
        }
        // Inside a corner there is nothing to round
        if (sheet.Corners.Where(c => c.Gap > 0).ToList() is [var first, ..] open)
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.ThickenCornerRounded, string.Create(CultureInfo.InvariantCulture,
                    $"The sheet's bend{(open.Count == 1 ? "" : "s")} at {(open.Count == 1 ? "an edge" : $"{open.Count} edges")} couldn't be mitred ({why}), so {(open.Count == 1 ? "it is" : "they are")} round outside, as at {Formatting.Point(first.GapAt, "G6")}."))
                .WithValue("count", open.Count).WithValue("x", first.GapAt.X).WithValue("y", first.GapAt.Y).WithValue("z", first.GapAt.Z)
                .WithShapes([.. open.Select(c => (Shape)c.Edge).Distinct(ShapeComparer.Same)]));
        return round;

        List<Shape>? Built(JoinKind join, out string? refused)
        {
            // A trial until it holds: what it warns of is the step's only where it is kept
            using var trial = WarningLog.Trying();
            var made = new List<Shape>();
            foreach (var sign in both ? new[] { 1, -1 } : [1])
            {
                var thickened = shell.Thicken(sign * Math.Abs(amount), SolidExtensions.ThickenOptions(tolerance, join));
                if (!thickened.TryGetValue(out var solid))
                {
                    refused = Reason(thickened.Error);
                    return null;
                }
                foreach (var warning in thickened.Diagnostics)
                    if (!warning.IsError)
                        WarningLog.Raise(warning);
                var slab = solid.Shape.MadeFrom(solid.History, [shell]);
                // As a slab's of one face; a bend's edge has no wall
                made.Add(slab.History is { } kernels ? slab.MadeBy(kernels.NamingWalls(turned, slab)) : slab);
            }
            trial.Stands();
            refused = null;
            return made;
        }
    }

    // The first sentence of what the kernel said, as a clause
    private static string Reason(Diagnostic? error)
    {
        var said = error?.Message ?? "no reason given";
        int end = said.IndexOf(". ", StringComparison.Ordinal);
        return (end < 0 ? said : said[..end]).TrimEnd('.');
    }

    /// <summary>
    /// Whether slabs of the sheet's faces, fused, are the sheet thickened as one: they have its volume, within what the
    /// tolerances can hold along the bends (decision 88801).
    /// </summary>
    internal static bool Agree(Sheet sheet, Shape slabs, Shape joined, double amount, double tolerance)
    {
        double volume = joined.Volume, loose = Math.Max(tolerance, joined.SubShapes<Edge>().Where(e => !e.IsDegenerate).Max(e => e.Tolerance));
        double along = sheet.Corners.Sum(c => c.Edge.Length);
        return Math.Abs(slabs.Volume - volume) <= loose * Math.Abs(amount) * along + 1e-9 * Math.Abs(volume);
    }
}
