using Kerf.Booleans;
using Kerf.Construction;
using Kerf.Healing;

namespace Kerf.Modeling;

/// <summary>
/// The draft of a side with free-form faces: every side of an outline that was extruded along the pull, a boss, a pocket or a whole
/// part, where the kernel's draft turns planes, cylinders and cones alone (decision 88303). The outline is taken where the neutral plane
/// cuts it and extruded again with the angle for its taper, in the old side's place.
/// </summary>
internal static class OutlineDraft
{
    /// <summary>
    /// The solid with the faces drafted, or null where they aren't all of such an outline's sides, or what is made isn't right:
    /// <paramref name="why"/> then says so, or is null for faces that are no outline's.
    /// </summary>
    /// <exception cref="ModelingException">The outline can't be tapered so far.</exception>
    internal static Solid? Make(Solid solid, IReadOnlyList<Face> faces, Frame3D neutral, double degrees, out string? why)
    {
        why = null;
        var pull = neutral.ZDirection;
        double Height(Point3D p) => (p - neutral.Origin).Dot(pull);
        if (degrees == 0 || !faces.All(f => RunsAlong(f, pull)))
            return null;

        // Round the sides: each edge is between two of them (or one's seam), or with a flat face square to the pull, at one of two heights
        var ends = new List<Edge>();
        foreach (var face in faces)
        {
            foreach (var edge in face.Edges())
            {
                var others = solid.Faces().Where(f => !faces.Any(g => g.IsSame(f)) && f.Edges().Any(e => e.IsSame(edge))).ToList();
                if (others.Count == 0)
                    continue;
                if (others.Count > 1 || others[0].GeometryKind != GeometryKind.Plane || Math.Abs(others[0].NormalAt().Dot(pull)) < 1 - 1e-12)
                    return null;
                ends.Add(edge);
            }
        }
        if (ends.Count == 0)
            return null;
        double low = ends.Min(e => Height(e.PositionAt(0.5))), high = ends.Max(e => Height(e.PositionAt(0.5)));
        const double near = Constants.Tolerance;
        if (high - low <= near || ends.Any(e => Height(e.PositionAt(0.5)) is var h && h - low > near && high - h > near))
            return null;
        var foot = ends.Where(e => Height(e.PositionAt(0.5)) - low <= near).ToList();
        if (!Operations.ConnectEdges(foot).TryGetValue(out var wires) || wires.Count != 1 || !wires[0].IsClosed)
            return null;
        if (low > near || high < -near)
        {
            why = "the neutral plane doesn't cross them";
            return null;
        }
        var outline = FaceExtensions.MakeFromWires(wires[0], [], null);
        why = "something crosses them or stands on them that doesn't fit them once they lean";

        // Whether the material is inside the outline or round it, which says which way the side leans
        var (at, side) = faces.SelectMany(f => f.Edges().Where(e => foot.Any(g => g.IsSame(e))).Select(e => (e.PositionAt(0.37), f))).First();
        double reach = 1e-3 * Math.Sqrt(outline.Area);
        var within = outline.IsInside(at - reach * side.NormalAt(at), near);
        if (within == outline.IsInside(at + reach * side.NormalAt(at), near))
            return null;
        double taper = within ? degrees : -degrees;

        var column = Volume(outline.Extrude((high - low) * pull));
        var level = (Face)((Shape)outline).Moved(Placement.Translation(-low * pull));
        Shape? drafted = null;
        foreach (var (length, way) in new[] { (high, 1), (-low, -1) })
        {
            if (length <= near)
                continue;
            Shape half;
            try
            {
                half = SolidExtensions.ExtrudeTaperOf(level, way * length * pull, way * taper, ModelExtrudeOptions.DefaultMaxTaperDeviation, 0);
            }
            catch (ModelingException e)
            {
                throw Failures.Expected(ModelingDiagnostics.DraftFailed, $"The outline whose sides are to be drafted couldn't be tapered: {e.Message}", shapes: [.. faces.Select(f => (Shape)f)]);
            }
            drafted = drafted is { } first ? (Joined(BooleanOperations.Fuse([first], [half])) is { } both ? both.Shape : null) : half;
            if (drafted is null)
                return null;
        }
        if (column is not { } old || drafted is not { } leaning)
            return null;

        // Out with the old side, and in with the new
        ShapeWithHistory<Shape>? made;
        double before = solid.Volume, straight = new Part(old).Volume, slanted = new Part(leaning).Volume, slack = 1e-7 * (before + straight + slanted);
        if (within && Math.Abs(before - straight) <= slack && solid.Faces().Count == faces.Count + 2)
        {
            made = new ShapeWithHistory<Shape>(leaning, ShapeHistory.Empty);
        }
        else
        {
            if (Joined(within ? BooleanOperations.Cut([solid], [old]) : BooleanOperations.Fuse([solid], [old])) is not { } without
                || Math.Abs(new Part(without.Shape).Volume - before - (within ? -straight : straight)) > slack
                || Joined(within ? BooleanOperations.Fuse([without.Shape], [leaning]) : BooleanOperations.Cut([without.Shape], [leaning])) is not { } with)
                return null;
            made = new ShapeWithHistory<Shape>(with.Shape, without.History.Then(with.History));
            // What the new side runs into, or out of
            if (Math.Abs(new Part(with.Shape).Volume - new Part(without.Shape).Volume - (within ? slanted : -slanted)) > slack)
                return null;
        }
        if (made.Shape.Solids() is not [var result])
            return null;
        if (!((Shape)result).Validate().IsValid)
            return null;

        // Each side is the new face that crosses the neutral plane where it did; a flat end is the one in its plane
        var entries = made.History.Entries.Where(e => !faces.Any(f => f.IsSame(e.Initial))).ToList();
        foreach (var face in faces)
        {
            var places = face.Edges().Where(e => foot.Any(g => g.IsSame(e))).Select(e => e.PositionAt(0.37) - low * pull).ToList();
            var images = result.Faces().Where(f => places.Any(p => f.DistanceTo(p) <= 1e-5) && !IsSquare(f)).Select(f => (Shape)f).ToList();
            if (images.Count == 0)
                return null;
            entries.Add(new ShapeHistoryEntry(face, ShapeHistoryKind.Modified, [.. images]));
        }
        if (made.History.Entries.FirstOrDefault().Results.IsDefault)
        {
            foreach (var end in solid.Faces().Where(f => !faces.Any(g => g.IsSame(f))))
                entries.Add(new ShapeHistoryEntry(end, ShapeHistoryKind.Modified,
                    [.. result.Faces().Where(f => IsSquare(f) && Math.Abs(Height(f.Center()) - Height(end.Center())) <= near).Select(f => (Shape)f)]));
        }
        // A boss's top or a pocket's floor goes with the old side, and comes back with the new one: the one new flat face at its height that looks its way
        else
        {
            var taken = entries.SelectMany(e => e.Results).ToList();
            var added = result.Faces().Where(f => IsSquare(f) && !taken.Any(t => t.IsSame(f)) && !solid.Faces().Any(g => g.IsSame(f))).ToList();
            foreach (var end in solid.Faces().Where(f => IsSquare(f) && f.Edges().Any(e => ends.Any(g => g.IsSame(e)))))
            {
                if (result.Faces().Any(f => f.IsSame(end) || entries.Any(e => e.Initial.IsSame(end) && e.Results.Any(t => t.IsSame(f)))))
                    continue;
                if (added.Where(f => Math.Abs(Height(f.Center()) - Height(end.Center())) <= near && f.NormalAt().Dot(end.NormalAt()) > 0).ToList() is [var now])
                {
                    entries.RemoveAll(e => e.Initial.IsSame(end));
                    entries.Add(new ShapeHistoryEntry(end, ShapeHistoryKind.Modified, [now]));
                }
            }
        }
        return (Solid)result.MadeBy(ModelHistory.FromReplacing(ShapeHistory.Create(entries), [solid], result));

        bool IsSquare(Face f) => f.GeometryKind == GeometryKind.Plane && Math.Abs(f.NormalAt().Dot(pull)) > 1 - 1e-12;

        static ShapeWithHistory<Shape>? Joined(Result<ShapeWithHistory<Shape>> joined) => joined.TryGetValue(out var kept) ? kept : null;

        static Shape? Volume(Result<ShapeWithHistory<Shape>> extruded) => extruded.TryGetValue(out var kept) ? kept.Shape : null;
    }

    // Whether a face is a line along the pull swept along a curve: its normal is square to the pull all over
    private static bool RunsAlong(Face face, Vector3D pull)
    {
        if (face.GeometryKind is not (GeometryKind.Plane or GeometryKind.Cylinder or GeometryKind.Extrusion))
            return false;
        var (u0, u1, v0, v1) = face.ParameterRange();
        for (int i = 0; i < 25; i++)
        {
            if (Math.Abs(TopoUtil.FaceNormalVector(face, u0 + (u1 - u0) * (i % 5 + 0.37) / 5, v0 + (v1 - v0) * (i / 5 + 0.37) / 5).Dot(pull)) > 1e-9)
                return false;
        }
        return true;
    }
}
