using Kerf.Booleans;

namespace Kerf.Modeling;

/// <summary>
/// The pieces a target's faces cut a body into, and which of them hold one of the body's ends: how an extrusion and a revolution up to a target
/// and a rib find where they stop (decisions 81205 and 81206). The body runs past anything it could stop at, so a piece that holds
/// its far end is one nothing stopped.
/// </summary>
internal static class Cells
{
    /// <summary>The target's faces that are no solid's, which divide a body and have no inside.</summary>
    internal static List<Shape> Sheets(Shape target) =>
        [.. TopoUtil.TopLevelShapes(target).Where(s => !s.IsEmpty && s.Solids().Count == 0).SelectMany(s => s.Faces()).Select(f => (Shape)f)];

    /// <summary>
    /// What of a body, swept from <paramref name="start"/> to <paramref name="end"/>, its way reaches before the first face of the target it
    /// meets; or up to the last (<paramref name="last"/>), all of it but what going back from the end reaches. Null where the start is
    /// partly inside the target and partly out, so that no one face comes first.
    /// </summary>
    /// <param name="body">The body, running past all of the target.</param>
    /// <param name="target">What is in its way.</param>
    /// <param name="start">The face it starts at.</param>
    /// <param name="end">The face it ends at.</param>
    /// <param name="flow">Its way.</param>
    /// <param name="back">Its way from the end.</param>
    /// <param name="last">Up to the last face met, not the first.</param>
    /// <exception cref="Flow.Untold">Where it stops can't be told.</exception>
    internal static Stop? UpTo(Solid body, Shape target, Face start, Face end, Flow flow, Flow back, bool last)
    {
        var sheets = Sheets(target);
        var solids = target.Solids().Select(s => (Shape)s).ToList();
        var loose = TopoUtil.TopLevelShapes(target).Where(s => !s.IsEmpty && s.Solids().Count == 0).ToList();
        List<Solid> Divided(List<Solid> pieces) => loose.Count > 0 ? [.. pieces.SelectMany(p => Pieces(p, loose, BooleanKind.Split))] : pieces;
        var outside = Divided(solids.Count > 0 ? Outside(body, solids) : [body]);
        if (last)
        {
            // The end is past all of the target, so what holds it is outside
            var free = new List<Solid>();
            var cut = false;
            foreach (var piece in outside.Where(p => On(p, end) > 0))
            {
                try
                {
                    free.AddRange(back.Reached(piece, end, sheets, out var hidden, (body, solids)));
                    cut |= hidden;
                }
                catch (Flow.Untold) when (On(piece, start) > 0 && Misses())
                {
                    return new Stop([], [piece], true, false, false);
                }
            }
            if (free.Any(p => On(p, start) > 0))
                return new Stop([], free, cut, false, false);
            return new Stop(free.Count == 0 ? [body] : Outside(body, free.Select(p => (Shape)p)), free, cut, true, false);
        }
        // Where the pieces outside hold all of the start there is no need of those inside
        var (holding, inside) = (outside.Where(p => On(p, start) > 0).ToList(), false);
        if (solids.Count > 0 && !(holding.Sum(p => On(p, start)) >= start.Area * (1 - 1e-9)))
        {
            var within = Divided(Pieces(body, solids, BooleanKind.Common)).Where(p => On(p, start) > 0).ToList();
            if (within.Count > 0 && holding.Count > 0)
                return null;
            if (holding.Count == 0)
                (holding, inside) = (within, true);
        }
        if (holding.Count == 0)
            return null;
        var reached = new List<Solid>();
        var some = false;
        foreach (var piece in holding)
        {
            try
            {
                reached.AddRange(flow.Reached(piece, start, sheets, out var hidden, inside ? null : (body, solids)));
                some |= hidden;
            }
            catch (Flow.Untold) when (On(piece, end) > 0 && Misses())
            {
                // How far each part goes isn't told, but some of it goes right past the target, which is refused just the same
                return new Stop([], holding, true, false, false);
            }
        }
        return new Stop(reached, reached, some, !reached.Any(p => On(p, end) > 0), inside);

        // Whether some point of the start goes all the way without meeting the target: found, it is so; not found, nothing is said
        bool Misses()
        {
            using var measuring = WarningLog.Trying();
            for (int i = 0; i < 9; i++)
                for (int j = 0; j < 9; j++)
                {
                    var p = start.PositionAt((i + 0.5) / 9, (j + 0.5) / 9);
                    if (start.DistanceTo(p) <= 1e-9 * (1 + start.BoxWithWarnings().Diagonal) && target.DistanceTo(flow.Path(p)) > 1e-6)
                        return true;
                }
            return false;
        }
    }

    /// <summary>Pieces that together are one body, joined: more than one solid only where they meet along a line or not at all.</summary>
    internal static Shape Joined(IReadOnlyList<Solid> pieces)
    {
        if (pieces.Count == 1)
            return pieces[0];
        var given = pieces.Select(p => (Shape)p).ToList();
        var made = Failures.Get(TopoUtil.Boolean(BooleanKind.Fuse, [given[0]], [.. given.Skip(1)]), () => "fuse");
        var joined = TopoUtil.Downcast(made.Shape);
        return (joined.IsCompound() ? TopoUtil.UnwrapCompound((Compound)joined) : joined).MadeFrom(made.History, given);
    }

    /// <summary>What stops a body: see <see cref="UpTo"/>.</summary>
    /// <param name="Kept">The body up to where it stops: its pieces, to be <see cref="Joined"/>.</param>
    /// <param name="Free">What was reached, from the start or (up to the last face) from the end: its other faces are where the target is met.</param>
    /// <param name="Hidden">Whether an obstacle hid some of it.</param>
    /// <param name="Whole">Whether all of it is stopped.</param>
    /// <param name="Inside">Whether it starts inside the target.</param>
    internal sealed record Stop(List<Solid> Kept, List<Solid> Free, bool Hidden, bool Whole, bool Inside);

    /// <summary>The body's pieces outside the solids.</summary>
    /// <param name="body">The body.</param>
    /// <param name="solids">What is cut from it.</param>
    /// <param name="brought">Whether the body is itself brought into an operation on something else, as a rib's wall is.</param>
    internal static List<Solid> Outside(Solid body, IEnumerable<Shape> solids, bool brought = false) => Pieces(body, [.. solids], BooleanKind.Cut, brought);

    /// <summary>
    /// The body's pieces outside the shadows of what is in its way. Those meet the target's own faces edge to edge, and past a long thin strip the kernel's cut by them all
    /// can leave a solid in two parts: so what is left is checked, and made again one shadow at a time, then from the <paramref name="whole"/> it came from, then as a
    /// wrong checked Boolean is.
    /// </summary>
    internal static List<Solid> Beside(Solid body, List<Shape> shadows, (Solid Body, List<Shape> Gone)? whole = null)
    {
        Func<List<Solid>>[] ways =
        [
            () => Outside(body, shadows),
            () => shadows.Aggregate(new List<Solid> { body }, (left, shadow) => [.. left.SelectMany(p => Outside(p, [shadow]))]),
            () => whole is { } from ? Outside(from.Body, from.Gone) : [],
            () =>
            {
                var made = Failures.Get(BooleanOperations.RetryWithVolumeCheck(global::Kerf.Booleans.BooleanKind.Cut, [body], shadows, new BooleanOptions { Simplify = false, CheckResult = true }), () => "cut");
                return [.. made.Shape.Solids().Select(s => s.MadeFrom(made.History, [body]))];
            },
        ];
        ModelingException? failed = null;
        foreach (var way in ways)
        {
            try
            {
                var left = way();
                if (left.Count > 0 && left.All(p => p.IsValid))
                    return left;
            }
            catch (ModelingException e)
            {
                failed = e;
            }
        }
        throw failed ?? Failures.Expected(DiagnosticCode.InvalidResult, "What is left beside an obstacle isn't a valid solid.", shapes: body);
    }

    // What a Boolean leaves of the body, each piece noting how it was made of it: of the body alone, as what the target brings is new to it (decision 81217)
    private static List<Solid> Pieces(Solid body, List<Shape> with, BooleanKind kind, bool brought = false)
    {
        var made = Failures.Get(TopoUtil.Boolean(kind, [body], with), () => TopoUtil.BooleanName(kind));
        if (brought)
            return [.. made.Shape.Solids().Select(s => s.MadeBy(ModelHistory.FromHistory(made.History, [], [body])))];
        return [.. made.Shape.Solids().Select(s => s.MadeFrom(made.History, [body]))];
    }

    /// <summary>
    /// How much of one of the body's ends a piece holds: the area of its faces that lie on it. A face lies on the end where its edges do,
    /// at points along them, and, on a planar end, where it is in the end's plane.
    /// </summary>
    internal static double On(Solid piece, Shape end) => Lying(piece.Faces(), end).Sum(f => f.Area);

    /// <summary>Whether a face lies on an end, as <see cref="On"/> reads it.</summary>
    internal static bool Lies(Face face, Shape end) => Lying([face], end).Count > 0;

    /// <summary>The faces that lie on an end, as <see cref="On"/> reads it.</summary>
    internal static List<Face> Lying(IEnumerable<Face> faces, Shape end)
    {
        using var measuring = WarningLog.Trying();
        var box = end.BoxWithWarnings();
        var far = Math.Max(Math.Abs(box.Minimum.X), Math.Max(Math.Abs(box.Minimum.Y), Math.Abs(box.Minimum.Z)));
        var within = 1e-6 + 1e-9 * box.Diagonal + 1e-12 * (far + box.Diagonal);
        Frame3D? plane = end.TryAs<Face>(out var cap) && cap.TryGetPlane(out _) ? Frame3D.Of(cap) : null;
        return faces.Where(OnIt).ToList();

        bool OnIt(Face face) =>
            !(plane is { } frame && !(face.TryGetPlane(out _) && Points(face).All(p => Math.Abs((p - frame.Origin).Dot(frame.ZDirection.ToVector())) <= within)))
            && Points(face).All(p => Near(box, p, within) && end.DistanceTo(p) <= within);

        static IEnumerable<Point3D> Points(Face face) => face.Edges().SelectMany(e => new[] { 0, 0.31, 0.5, 0.77 }.Select(t => e.PositionAt(t)));
    }

    private static bool Near(in BoundingBox box, Point3D p, double within) =>
        p.X >= box.Minimum.X - within && p.X <= box.Maximum.X + within && p.Y >= box.Minimum.Y - within && p.Y <= box.Maximum.Y + within
        && p.Z >= box.Minimum.Z - within && p.Z <= box.Maximum.Z + within;
}
