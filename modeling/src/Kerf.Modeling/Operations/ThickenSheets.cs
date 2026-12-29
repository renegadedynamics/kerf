using System.Globalization;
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
    internal sealed class Sheet(List<int> faces, IReadOnlyList<bool> turned, List<ThickenCorners.Corner> corners)
    {
        /// <summary>The faces, by their places among those thickened, in order.</summary>
        internal List<int> Faces { get; } = faces;

        /// <summary>By the same places, whether a face is turned over in the shell thickened, by the thickness's size.</summary>
        internal IReadOnlyList<bool> Turned { get; } = turned;

        internal List<ThickenCorners.Corner> Corners { get; } = corners;

        /// <summary>Whether slabs of its faces, fused, are sure to be wrong at one of its corners.</summary>
        internal bool SlabsWrong => Corners.Any(c => c.Wrong);

        /// <summary>Whether the slabs were found to be the sheet, so that no other was made.</summary>
        internal bool SlabsHold { get; set; }

        /// <summary>The solid given, cleaned as the operation cleans its result, or null where it wasn't to be.</summary>
        internal Shape? Cleaned { get; set; }

        /// <summary>The solid last asked whether two of its faces cross, with the check, where it passed.</summary>
        internal (Shape Solid, GeneralCheck Passed)? Uncrossed { get; set; }

        /// <summary>Why it couldn't be thickened as one, or null.</summary>
        internal string? Why { get; set; }
    }

    /// <summary>The sheets of two faces or more among <paramref name="faces"/>: joined where just two of them share an edge and
    /// are thickened to the same side of it, each by the sign of <paramref name="way"/> along its normal, or, where
    /// <paramref name="both"/>, whichever way they look, as each is thickened to both sides.</summary>
    internal static List<Sheet> Of(IReadOnlyList<Face> faces, IReadOnlyList<double> way, IReadOnlyList<ThickenCorners.Corner> corners, bool both)
    {
        var beside = new List<(int Face, bool Other)>[faces.Count];
        foreach (var (_, at) in ThickenCorners.Meeting(faces))
            if (at.Count == 2 && at[0].Face != at[1].Face && OneSide(at[0], at[1], way) is var same && (same || both))
            {
                (beside[at[0].Face] ??= []).Add((at[1].Face, !same));
                (beside[at[1].Face] ??= []).Add((at[0].Face, !same));
            }
        bool[] turned = [.. way.Select(w => w < 0)];
        var of = Enumerable.Repeat(-1, faces.Count).ToArray();
        var sheets = new List<Sheet>();
        for (int i = 0; i < faces.Count; i++)
        {
            if (of[i] >= 0 || beside[i] is null)
                continue;
            List<int> found = [i];
            of[i] = i;
            var oneSided = false;
            for (int k = 0; k < found.Count; k++)
                foreach (var (next, other) in beside[found[k]])
                {
                    var turn = turned[found[k]] ^ (way[found[k]] < 0) ^ (way[next] < 0) ^ other;
                    if (of[next] < 0)
                    {
                        (of[next], turned[next]) = (i, turn);
                        found.Add(next);
                    }
                    else if (turned[next] != turn)
                        oneSided = true;
                }
            found.Sort();
            sheets.Add(new(found, turned, [.. corners.Where(c => found.Contains(c.First) && found.Contains(c.Second))]) { Why = oneSided ? "they have only one side, as a twisted band has" : null });
        }
        return sheets;
    }

    // Two faces that share an edge are thickened to one side of it where each, turned to the side it is thickened to, walks the
    // edge the other way
    private static bool OneSide((int Face, Edge As) a, (int Face, Edge As) b, IReadOnlyList<double> way) =>
        (a.As.Orientation == b.As.Orientation) != (way[a.Face] < 0 == way[b.Face] < 0);

    /// <summary>
    /// The corners where two faces that share an edge are thickened to opposite sides of the sheet they make, as their normals
    /// disagree there (decision 88808).
    /// </summary>
    internal static List<ThickenCorners.Corner> Opposed(IReadOnlyList<Face> faces, IReadOnlyList<double> way, double tolerance) =>
        [.. ThickenCorners.Meeting(faces)
            .Where(m => m.At.Count == 2 && m.At[0].Face != m.At[1].Face && !OneSide(m.At[0], m.At[1], way))
            .Select(m => ThickenCorners.Between(m.Edge, faces, [.. way.Select((w, i) => new[] { i == m.At[1].Face ? -w : w })], m.At[0], m.At[1], tolerance))
            .OfType<ThickenCorners.Corner>()];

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
    /// The sheet thickened as one by <paramref name="amount"/>, to the side its faces' ways say and, where
    /// <paramref name="both"/>, the other too: the solid, or null, with <see cref="Sheet.Why"/>. Mitred where it bends; where that
    /// can't be built, round, and said (decision 88803). Given only where it is shown good (<see cref="Unproved"/>).
    /// </summary>
    /// <param name="sheet">The sheet.</param>
    /// <param name="faces">The faces thickened, those that only touched sewn.</param>
    /// <param name="amount">The thickness.</param>
    /// <param name="both">Whether to both sides.</param>
    /// <param name="tolerance">The thickening's coincidence tolerance.</param>
    /// <param name="given">The faces before any were sewn, by <paramref name="sewn"/>.</param>
    /// <param name="sewn">The sewing's record, or null.</param>
    /// <param name="slabVolume">The volume of a face's own slab, by its place, one to a side.</param>
    /// <param name="clean">Whether to clean it, as the operation does its result.</param>
    /// <param name="slabsHold">Asked of the solid before the dearest of the tests: whether the slabs are the same, when it isn't
    /// wanted; or null.</param>
    internal static Shape? Joined(Sheet sheet, IReadOnlyList<Face> faces, double amount, bool both, double tolerance,
                                  IReadOnlyList<Face> given, ModelHistory? sewn, Func<int, bool, double> slabVolume, bool clean, Func<Shape, bool>? slabsHold)
    {
        if (sheet.Why is not null)
            return null;
        // As few as can be are turned over: where most would be, the others are, and the thickness is given the other sign. Turned
        // over, a sheet can take the kernel ten times as long (decision 88811)
        bool against = 2 * sheet.Faces.Count(i => sheet.Turned[i]) > sheet.Faces.Count;
        var turned = sheet.Faces.Select(i => sheet.Turned[i] != against ? (Face)faces[i].Reversed() : faces[i]).ToList();
        var shared = ThickenCorners.Meeting(turned);
        if (shared.Exists(m => m.At.Count > 2))
        {
            sheet.Why = "more than two of them share an edge";
            return null;
        }
        if (FannedOut(sheet, turned, [.. shared.Select(m => m.Edge)]))
        {
            sheet.Why = "three or more of them meet at a corner where the sheet ends, outside a bend, which can't be offset";
            return null;
        }
        var shell = Shell.Create(turned);
        if (sewn is not null)
            shell.MadeBy(sewn);
        const string apart = "the far sides of four or more faces that meet at a corner have no one point to meet at there";
        var parted = Parted(sheet, turned, amount, tolerance);
        if (parted is false)
        {
            sheet.Why = apart;
            return null;
        }
        string? why = apart;
        if (parted is null && Built(JoinKind.Intersection, out why) is { } mitred)
            return mitred;
        if (sheet.SlabsHold)
            return null;
        if (Built(JoinKind.Arc, out var whyRound) is not { } round)
        {
            if (!sheet.SlabsHold)
                sheet.Why = why == whyRound ? why : $"mitred, {why}; round, {whyRound}";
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
            foreach (var other in both ? new[] { false, true } : [false])
            {
                var thickened = shell.Thicken(other != against ? -Math.Abs(amount) : Math.Abs(amount), SolidExtensions.ThickenOptions(tolerance, join));
                if (!thickened.TryGetValue(out var solid))
                {
                    refused = Reason(thickened.Error);
                    return null;
                }
                // Shown good, or not given: the kernel says where it couldn't tell
                if (thickened.Diagnostics.Any(d => d.Code == DiagnosticCode.CrossingUndecided))
                {
                    refused = "whether it runs into itself couldn't be told";
                    return null;
                }
                foreach (var warning in thickened.Diagnostics)
                    if (!warning.IsError)
                        WarningLog.Raise(warning);
                refused = Unproved(sheet, solid.Shape, Math.Abs(amount), tolerance, sheet.Faces.Sum(i => slabVolume(i, other)), slabsHold)
                          ?? (both && !sheet.SlabsHold ? Faulty(sheet, solid.Shape) : null);
                if (refused is not null || sheet.SlabsHold)
                    return null;
                // By its faces, which are what was given, unless the sewing's record tells the shell's from them
                var slab = solid.Shape.MadeFrom(solid.History, sewn is null ? [.. sheet.Faces.Select(i => (Shape)faces[i])] : [shell]);
                // As a slab's of one face; a bend's edge has no wall
                made.Add(slab.History is { } kernels ? slab.MadeBy(kernels.NamingWalls(sheet.Faces.Select(i => given[i]), slab)) : slab);
            }
            var whole = both ? OfBothSides(made[0], made[1], Math.Abs(amount)) : made[0];
            if (whole is not { } raw)
            {
                refused = "its two sides couldn't be made one solid";
                return null;
            }
            // Looked at as it will be given: faces that only touch are each valid, but merged with those beside them they may make one that isn't
            var cleaned = raw.Clean();
            refused = Faulty(sheet, cleaned)
                      ?? (cleaned.SubShapes<Face>().Count() == raw.SubShapes<Face>().Count() || cleaned.IsValid ? null : "it touches itself");
            if (refused is not null)
                return null;
            sheet.Cleaned = clean ? cleaned : null;
            trial.Stands();
            return clean ? cleaned : raw;
        }
    }

    /// <summary>
    /// Whether no mitre can be built at some corner of the sheet, told before the offset is tried, which would cost more than the slabs
    /// do (decision 88810): where four flat faces or more meet, as in a bumpy triangulated sheet, their far sides mostly have no one
    /// point in common. Null where there is no such corner; true where a round join may still do, as every bend at each such corner is
    /// open; false where nothing can.
    /// </summary>
    private static bool? Parted(Sheet sheet, List<Face> turned, double amount, double tolerance)
    {
        var at = new Dictionary<Vertex, List<Vector3D>>(ShapeComparer<Vertex>.Same);
        foreach (var face in turned)
        {
            if (face.GeometryKind != GeometryKind.Plane)
                continue;
            foreach (var vertex in face.SubShapes<Vertex>().Distinct(ShapeComparer<Vertex>.Same))
            {
                if (!at.TryGetValue(vertex, out var normals))
                    at.Add(vertex, normals = []);
                normals.Add(face.NormalAt());
            }
        }
        bool? parted = null;
        foreach (var (vertex, normals) in at)
        {
            if (normals.Count < 4 || !Parts(normals, Math.Abs(amount), tolerance))
                continue;
            if (sheet.Corners.Exists(c => c.InwardAt is not null && c.Edge.SubShapes<Vertex>().Any(v => v.IsSame(vertex))))
                return false;
            parted = true;
        }
        return parted;
    }

    // Whether three faces or more meet, outside a bend, at a corner on the sheet's own edge, as an open fan's do: the kernel's offset
    // has been seen to close no such corner, mitred or round, so it isn't tried (decision 88810)
    private static bool FannedOut(Sheet sheet, List<Face> turned, List<Edge> shared)
    {
        List<Vertex> bent = [.. sheet.Corners.Where(c => c.Gap > 0).SelectMany(c => c.Edge.SubShapes<Vertex>()).Distinct(ShapeComparer<Vertex>.Same)];
        if (turned.Count < 3 || bent.Count == 0)
            return false;
        var within = new HashSet<Edge>(shared, ShapeComparer<Edge>.Same);
        List<Vertex> ends = [.. turned.SelectMany(f => f.SubShapes<Edge>()).Where(e => !e.IsDegenerate && !within.Contains(e)).SelectMany(e => e.SubShapes<Vertex>())];
        return bent.Exists(v => ends.Exists(e => e.IsSame(v)) && turned.Count(f => f.SubShapes<Vertex>().Any(o => o.IsSame(v))) >= 3);
    }

    // Whether planes moved from one point along their normals no longer share one: some miss the point of the three that fix one best
    private static bool Parts(List<Vector3D> normals, double thickness, double tolerance)
    {
        double most = 0;
        var point = Vector3D.Zero;
        for (int a = 0; a < normals.Count; a++)
            for (int b = a + 1; b < normals.Count; b++)
                for (int c = b + 1; c < normals.Count; c++)
                {
                    var across = normals[b].Cross(normals[c]);
                    double held = normals[a].Dot(across);
                    if (Math.Abs(held) > Math.Abs(most))
                        (most, point) = (held, (across + normals[c].Cross(normals[a]) + normals[a].Cross(normals[b])) * (thickness / held));
                }
        // All along one line, or in one plane, they share more than a point
        return Math.Abs(most) > 1e-9 && normals.Exists(n => Math.Abs(n.Dot(point) - thickness) > tolerance);
    }

    // The share of the thickness an edge or a vertex of a sheet may be open by: the slabs' edges are tight (decision 88806)
    private const double Loosest = 0.05;

    /// <summary>
    /// The one test a sheet thickened as one must pass to be given in place of its slabs (decision 88806): why it isn't shown good,
    /// as a clause, or null where it is one solid the right way out, tight, and of a volume its faces and bends can hold. That it doesn't
    /// run through itself is asked last (<see cref="Faulty"/>), of what is given and of each of its two sides, if it has two.
    /// </summary>
    private static string? Unproved(Sheet sheet, Shape made, double thickness, double tolerance, double slabs, Func<Shape, bool>? slabsHold)
    {
        double volume = made.Volume;
        if (made.Solids().Count != 1 || !(volume > 0))
            return "the solid came out in pieces or inside out";
        double loose = Loosened(made);
        if (loose > Loosest * thickness)
            return string.Create(CultureInfo.InvariantCulture, $"its edges came out open by as much as {loose:G3}");
        // Each bend turned by φ adds or takes thickness² tan(φ/2) for each mm, more where three meet: twice that is allowed
        double bends = 0;
        foreach (var corner in sheet.Corners)
        {
            // How far apart the far sides' ends stand is 2 t sin(φ/2)
            double half = Math.Min(corner.Apart / (2 * thickness), 1), tan = half / Math.Sqrt(Math.Max(1 - half * half, 1e-30));
            bends += thickness * thickness * tan * (corner.Edge.Length + 2 * thickness * tan);
        }
        double most = 2 * bends + Math.Max(tolerance, loose) * made.Area + 1e-6 * volume;
        if (!(Math.Abs(volume - slabs) <= most))
            return string.Create(CultureInfo.InvariantCulture, $"it came out holding {volume:G6}, which its faces can't");
        if (slabsHold?.Invoke(made) == true)
            sheet.SlabsHold = true;
        return null;
    }

    // Why a solid can't be given by what the general checks find of it, as a clause, or null where they find no fault and no two of its
    // faces cross: made here, where another solid can still be given instead, and not again of the one that is (decision 88806)
    private static string? Faulty(Sheet sheet, Shape made)
    {
        var checks = ResultChecks.CheckResult(made, [], cancellationToken: Cancellation.Current);
        foreach (var check in checks)
        {
            if (check.Code == DiagnosticCode.OutlineOpen && check.Outcome == CheckOutcome.Failed)
                return "one of its faces came out with an outline that doesn't close";
            if (check.Code != DiagnosticCode.FacesCross)
                continue;
            if (check.Outcome != CheckOutcome.Passed)
                return check.Outcome == CheckOutcome.Failed ? "it runs into itself" : "whether it runs into itself couldn't be told";
            sheet.Uncrossed = (made, check);
        }
        return null;
    }

    // How far the solid's edges and vertices are open at the most
    private static double Loosened(Shape made) =>
        Math.Max(made.SubShapes<Edge>().Where(e => !e.IsDegenerate).Max(e => e.Tolerance), made.SubShapes<Vertex>().Max(v => v.Tolerance));

    /// <summary>
    /// A sheet thickened to one side and to the other, made one solid by a fuse, which holds what each holds less what they share
    /// besides the sheet, as the sides of a sheet whose turns are close do; null where it doesn't, or can't be made (decision 88805).
    /// </summary>
    private static Shape? OfBothSides(Shape one, Shape other, double thickness)
    {
        using var trial = WarningLog.Trying();
        try
        {
            var fused = Operations.FusedAfterSteps(one, [other], [one, other]);
            double sum = one.Volume + other.Volume, held = fused.Volume;
            if (fused.Solids().Count != 1 || !fused.IsValid || Loosened(fused) > Loosest * thickness
                || Math.Abs(sum - held) > 1e-7 * sum && Math.Abs(sum - held - one.Intersect(other).Sum(s => s.Volume)) > 1e-6 * sum)
                return null;
            trial.Stands();
            return fused;
        }
        catch (Exception e) when (Failures.IsFailure(e))
        {
            return null;
        }
    }

    // The first sentence of what the kernel said, as a clause
    private static string Reason(Diagnostic? error)
    {
        var said = error?.Message ?? "no reason given";
        int end = said.IndexOf(". ", StringComparison.Ordinal);
        said = (end < 0 ? said : said[..end]).TrimEnd('.');
        return said.StartsWith("The ", StringComparison.Ordinal) ? "t" + said[1..] : said;
    }

    /// <summary>
    /// Whether slabs of the sheet's faces, fused, are the sheet thickened as one: they have its volume, within what the thickening's
    /// tolerance can hold along the bends (decision 88801); null where they do only within what its own edges are open by.
    /// </summary>
    internal static bool? Agree(Sheet sheet, Shape slabs, Shape joined, double amount, double tolerance)
    {
        double volume = joined.Volume, off = Math.Abs(slabs.Volume - volume);
        double across = Math.Abs(amount) * sheet.Corners.Sum(c => c.Edge.Length);
        return off <= tolerance * across + 1e-9 * volume ? true : off <= Loosened(joined) * across ? null : false;
    }
}
