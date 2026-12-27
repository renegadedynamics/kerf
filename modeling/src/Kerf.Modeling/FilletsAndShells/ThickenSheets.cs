using System.Globalization;
using Kerf.Construction;
using Kerf.Healing;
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
    /// The faces, those of them that lie edge to edge at a corner but don't share the edge sewn, each turned as it was given, with
    /// the sewing's record; null where that joins none of <paramref name="touching"/> or loses a face (decision 88804).
    /// </summary>
    internal static (IReadOnlyList<Face> Faces, ModelHistory Record)? Sewn(IReadOnlyList<Face> faces, IReadOnlyList<ThickenCorners.Corner> touching, double reach)
    {
        if (touching.Count == 0)
            return null;
        List<Face> given = [.. faces];
        // Its warnings are of gaps no wider than the thickening's own tolerance, which counts them as one place
        using var trial = WarningLog.Trying();
        if (HealingOperations.Sew(given.Select(f => (Shape)f), new SewOptions { Tolerance = reach, CheckResult = true })
                is not { IsSuccess: true, Value: var sewing })
            return null;
        var present = new HashSet<Shape>(sewing.Shape.SubShapes<Face>().Select(f => (Shape)f), ShapeComparer.Same);
        var images = new List<Face>();
        foreach (var face in given)
        {
            List<Shape> now = [.. sewing.History.Modified(face).Append(face).Where(present.Contains).Distinct(ShapeComparer.Same)];
            if (now is not [var image])
                return null;
            var turned = (Face)image;
            images.Add(turned.NormalAt().Dot(face.NormalAt()) < 0 ? (Face)turned.Reversed() : turned);
        }
        var shared = ThickenCorners.Meeting(images);
        return touching.Any(c => shared.Any(m => m.At.Any(x => x.Face == c.First) && m.At.Any(x => x.Face == c.Second)))
            ? (images, ModelHistory.FromHistory(sewing.History, given.Select(f => (Shape)f)))
            : null;
    }

    /// <summary>
    /// The sheet thickened as one by <paramref name="amount"/>, to the side its faces' <paramref name="way"/> says and, where
    /// <paramref name="both"/>, the other too: the solid, or null, with <see cref="Sheet.Why"/>. Mitred where it bends; where that
    /// can't be built, round, and said (decision 88803). <paramref name="given"/> are the faces before any were sewn, by
    /// <paramref name="sewn"/>.
    /// </summary>
    internal static Shape? Joined(Sheet sheet, IReadOnlyList<Face> faces, IReadOnlyList<double> way, double amount, bool both, double tolerance,
                                       IReadOnlyList<Face> given, ModelHistory? sewn)
    {
        var turned = sheet.Faces.Select(i => way[i] < 0 ? (Face)faces[i].Reversed() : faces[i]).ToList();
        if (ThickenCorners.Meeting(turned).Any(m => m.At.Count > 2))
        {
            sheet.Why = "more than two of them share an edge";
            return null;
        }
        var shell = Shell.Create(turned);
        if (sewn is not null)
            shell.MadeBy(sewn);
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

        Shape? Built(JoinKind join, out string? refused)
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
                // By its faces, which are what was given, unless the sewing's record tells the shell's from them
                var slab = solid.Shape.MadeFrom(solid.History, sewn is null ? [.. sheet.Faces.Select(i => (Shape)faces[i])] : [shell]);
                // As a slab's of one face; a bend's edge has no wall
                made.Add(slab.History is { } kernels ? slab.MadeBy(kernels.NamingWalls(sheet.Faces.Select(i => given[i]), slab)) : slab);
            }
            var whole = both ? OfBothSides(made[0], made[1], [.. sheet.Faces.Select(i => given[i])], tolerance) : made[0];
            refused = whole is null ? "its two sides couldn't be made one solid" : null;
            if (whole is not null)
                trial.Stands();
            return whole;
        }
    }

    /// <summary>
    /// A sheet thickened to one side and to the other, made one solid: they share the sheet and nothing else, so together they hold
    /// what each holds. Fused; where the fuse doesn't hold that (a turned sheet of four arcs lost 0.05% of it, valid and with
    /// nothing said), their faces but the sheet's sewn; null where that doesn't either (decision 88805).
    /// </summary>
    private static Shape? OfBothSides(Shape one, Shape other, List<Face> sheet, double tolerance)
    {
        double volume = one.Volume + other.Volume;
        bool Holds(Shape made) => Math.Abs(made.Volume - volume) <= 1e-7 * volume && made.Solids().Count == 1;
        using (var trial = WarningLog.Trying())
        {
            var fused = Operations.FusedAfterSteps(one, [other], [one, other]);
            if (Holds(fused))
            {
                trial.Stands();
                return fused;
            }
        }
        List<Face> skin = [.. new[] { one, other }.SelectMany(side =>
        {
            var inside = new HashSet<Shape>(sheet.SelectMany(f => (side.History?.Modified(f) ?? []).Append(f)), ShapeComparer.Same);
            return side.SubShapes<Face>().Where(f => !inside.Contains(f));
        })];
        if (HealingOperations.Sew(skin.Select(f => (Shape)f), new SewOptions { Tolerance = tolerance, CheckResult = true }) is not { IsSuccess: true, Value: var sewing })
            return null;
        // A sheet closed on itself has a shell outside and one inside
        List<Shell> shells = [.. sewing.Shape.SubShapes<Shell>()];
        if (shells.Count is not (1 or 2) || shells.Sum(s => s.SubShapes<Face>().Count()) != skin.Count
            || shells.Any(s => !ThickenCorners.Closed(s)) || !Solid.FromShells(shells, checkResult: true).TryGetValue(out var solid))
            return null;
        var made = (Shape)solid;
        if (made.Volume < 0)
            made = made.Reversed();
        if (!Holds(made))
            return null;
        return made.MadeBy(ModelHistory.AfterSteps([one, other], ModelHistory.FromHistory(sewing.History, [one, other])));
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
