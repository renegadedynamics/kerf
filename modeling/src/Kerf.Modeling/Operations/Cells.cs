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
        var (cut, shared) = solids.Count > 0 ? Cut(body, solids, (start, flow)) : ([body], null);
        var outside = Divided(cut);
        var rays = flow.RaysFrom(start);
        if (last)
        {
            // The end is past all of the target, so what holds it is outside
            var free = new List<Solid>();
            var hid = false;
            foreach (var piece in outside.Where(p => On(p, end) > 0))
            {
                try
                {
                    free.AddRange(back.Reached(piece, end, sheets, out var hidden, (body, solids)));
                    hid |= hidden;
                }
                catch (Flow.Untold) when (On(piece, start) > 0 && Misses())
                {
                    return new Stop([], [piece], true, false, false);
                }
            }
            if (free.Any(p => On(p, start) > 0))
                return new Stop([], free, hid, false, false);
            return new Stop(free.Count == 0 ? [body] : Rest(body, free, end, rays), free, hid, true, false);
        }
        // Where the pieces outside hold all of the start there is no need of those inside
        var (holding, inside) = (outside.Where(p => On(p, start) > 0).ToList(), false);
        if (solids.Count > 0 && !(holding.Sum(p => On(p, start)) >= start.Area * (1 - 1e-9)))
        {
            var within = Divided(shared ?? Told(() => Pieces(body, solids, BooleanKind.Common))).Where(p => On(p, start) > 0).ToList();
            if (within.Count > 0 && holding.Count > 0)
                return null;
            if (holding.Count == 0)
                (holding, inside) = (within, true);
            // A sliver of the start inside the target, too thin for the kernel to give as a piece
            else if (start.Area - holding.Sum(p => On(p, start)) > 1e-9 * start.Area)
                return null;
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
            return pieces[0].IsValid ? pieces[0] : throw new Flow.Untold("what is left isn't a valid solid");
        var given = pieces.Select(p => (Shape)p).ToList();
        var made = Failures.Get(TopoUtil.Boolean(BooleanKind.Fuse, [given[0]], [.. given.Skip(1)]), () => "fuse");
        var joined = TopoUtil.Downcast(made.Shape);
        // Pieces that share nothing but faces, edges and corners hold together what they hold apart
        if (!joined.IsValid || !Same(joined.Solids().Sum(s => s.Volume), pieces.Sum(p => p.Volume), pieces))
            throw new Flow.Untold("the parts of it couldn't be joined");
        return (joined.IsCompound() ? TopoUtil.UnwrapCompound((Compound)joined) : joined).MadeFrom(made.History, given);
    }

    /// <summary>
    /// The body's pieces outside the solids; and those inside, where they were asked for to check it: the two must be the whole of the body, and those outside valid (decision 87202).
    /// They are asked for where the kernel warned of its cut, or a face is free-form: such a face can lose where it crosses the body with nothing said by the
    /// cut, and only the common says so. Where the common can't be made or doesn't agree, lines along a straight way say whether the cut is right (decision 87205).
    /// </summary>
    /// <param name="body">The body.</param>
    /// <param name="solids">What it is cut by.</param>
    /// <param name="swept">What the body was swept from, and its way.</param>
    /// <param name="brought">Whether the body is brought into an operation on the solids.</param>
    /// <exception cref="Flow.Untold">They aren't the whole of the body.</exception>
    internal static (List<Solid> Outside, List<Solid>? Inside) Cut(Solid body, List<Shape> solids, (Shape Start, Flow Way) swept, bool brought = false)
    {
        var rays = swept.Way.RaysFrom(swept.Start);
        var (left, quiet, right, unnoticed) = Parted(body, solids, remade: rays is null, brought);
        if (right)
        {
            if (quiet && solids.All(s => s.Faces().All(ExtrudeUntil.CarriesOn)) && left.All(p => p.IsValid) && unnoticed.All(Clear))
                return (left, null);
            try
            {
                var inside = Pieces(body, solids, BooleanKind.Common);
                if (AddsUp(body, left, inside))
                    return (left, inside);
            }
            catch (ModelingException e) when (IsExpected(e))
            {
                // Then only the lines can say
            }
        }
        if (rays?.Outside(left, body, solids) == true)
            return (left, null);
        // One that lost an edge where faces cross, made again the kernel's other ways
        if (!right && rays is not null && Remade() is { } again)
            return again;
        throw new Flow.Untold("the kernel's cut of the way there by what is in it isn't right");

        (List<Solid>, List<Solid>?)? Remade()
        {
            try
            {
                (left, _, right, _) = Parted(body, solids, remade: true, brought);
                if (!right)
                    return null;
                var inside = Pieces(body, solids, BooleanKind.Common);
                return AddsUp(body, left, inside) ? (left, inside) : null;
            }
            catch (ModelingException e) when (IsExpected(e))
            {
                return null;
            }
        }

        // Whether a solid none of whose faces the cut left a trace of is clear of the body, and not one it took no notice of
        bool Clear(Shape solid)
        {
            using var measuring = WarningLog.Trying();
            if (!body.BoxWithWarnings(optimal: false).Intersects(solid.BoxWithWarnings(optimal: false)))
                return true;
            if (rays is not null)
                return rays.Gone(left, solid);
            return BooleanOperations.Cut([body], [solid], new BooleanOptions { Simplify = false }).TryGetValue(out var checked_)
                && Same(checked_.Shape.Solids().Sum(s => s.Volume), body.Volume, [body]);
        }
    }

    private static bool IsExpected(ModelingException e) => !Failures.DiagnosticsOf(e).Any(d => d.Code == DiagnosticCode.EngineFault);

    private static T Told<T>(Func<T> make)
    {
        try
        {
            return make();
        }
        catch (ModelingException e) when (IsExpected(e))
        {
            throw new Flow.Untold("the kernel couldn't cut the way there by what is in it");
        }
    }

    // Whether what was kept of a body and what was dropped are the whole of it, and what was kept valid (decision 87202)
    private static bool AddsUp(Solid body, List<Solid> kept, List<Solid> dropped) =>
        Same(kept.Sum(p => p.Volume) + dropped.Sum(p => p.Volume), body.Volume, [body]) && kept.All(p => p.IsValid);

    // Volumes the same but for the kernel's own tolerance over their faces
    private static bool Same(double a, double b, IEnumerable<Solid> of) => Math.Abs(a - b) <= 1e-7 * (Math.Abs(b) + of.Sum(s => s.Area));

    // What is left of a body without the pieces of it reached from its end: they and it are the whole body, which costs nothing to ask. The pieces lie on it face to
    // face, where the kernel's cut can lose some of it or give a piece back; what holds the end is one of those
    private static List<Solid> Rest(Solid body, List<Solid> free, Face end, Rays? rays)
    {
        var gone = free.Select(p => (Shape)p).ToList();
        return Ways(left => AddsUp(body, left, free) || rays?.Outside(left, body, gone) == true,
        [
            () => [.. Outside(body, gone).Where(p => On(p, end) == 0)],
            () => [.. OneByOne(body, gone).Where(p => On(p, end) == 0)],
            () => [.. MadeAgain(body, gone).Where(p => On(p, end) == 0)],
        ]) ?? throw new Flow.Untold("what is left of the way there couldn't be cut from what lies past the target");
    }

    private static List<Solid> OneByOne(Solid body, List<Shape> tools) =>
        tools.Aggregate(new List<Solid> { body }, (left, tool) => [.. left.SelectMany(p => Outside(p, [tool]))]);

    // As the kernel makes a checked cut proved wrong
    private static List<Solid> MadeAgain(Solid body, List<Shape> tools)
    {
        var made = Failures.Get(BooleanOperations.RetryWithVolumeCheck(global::Kerf.Booleans.BooleanKind.Cut, [body], tools, new BooleanOptions { Simplify = false, CheckResult = true }), () => "cut");
        return [.. made.Shape.Solids().Select(s => s.MadeFrom(made.History, [body]))];
    }

    // The first way whose result is right, or null: one that fails in the kernel is as one that comes out wrong
    private static List<Solid>? Ways(Func<List<Solid>, bool> right, IEnumerable<Func<List<Solid>>> ways)
    {
        foreach (var way in ways)
        {
            try
            {
                if (way() is { Count: > 0 } left && right(left))
                    return left;
            }
            catch (ModelingException e) when (IsExpected(e))
            {
            }
        }
        return null;
    }

    /// <summary>What stops a body: see <see cref="UpTo"/>.</summary>
    /// <param name="Kept">The body up to where it stops: its pieces, to be <see cref="Joined"/>.</param>
    /// <param name="Free">What was reached, from the start or (up to the last face) from the end: its other faces are where the target is met.</param>
    /// <param name="Hidden">Whether an obstacle hid some of it.</param>
    /// <param name="Whole">Whether all of it is stopped.</param>
    /// <param name="Inside">Whether it starts inside the target.</param>
    internal sealed record Stop(List<Solid> Kept, List<Solid> Free, bool Hidden, bool Whole, bool Inside);

    /// <summary>The body's pieces outside the solids, as the kernel cuts them.</summary>
    internal static List<Solid> Outside(Solid body, IEnumerable<Shape> solids) => Pieces(body, [.. solids], BooleanKind.Cut);

    /// <summary>
    /// The body's pieces outside the shadows of what is in its way. Those meet the target's own faces edge to edge, and past a long thin strip the kernel's cut by them all
    /// can leave a solid in two parts: so what is left is checked, and made again one shadow at a time, then from the <paramref name="whole"/> it came from, then as a
    /// wrong checked Boolean is.
    /// </summary>
    /// <param name="body">The body.</param>
    /// <param name="shadows">What is hidden from its way.</param>
    /// <param name="whole">The body it came from, and all that is gone from that.</param>
    /// <param name="start">Where a straight way starts, none of which can be hidden; null for a turn, which can come round to it.</param>
    /// <param name="rays">Lines along the way, to ask where no other Boolean can say; null for a turn.</param>
    /// <param name="sheets">Loose faces that stop the way.</param>
    internal static List<Solid> Beside(Solid body, List<Shape> shadows, (Solid Body, List<Shape> Gone)? whole, Shape? start, Rays? rays, IReadOnlyList<Shape> sheets)
    {
        // Nothing hid from a straight way takes any of where it starts
        bool Holds(Solid from, List<Solid> left) => start is not { } begin || left.Sum(p => On(p, begin)) >= On(from, begin) * (1 - 1e-6);
        // Where the kernel said nothing of its cut it was right in every one of the lane's scenes, and wrong only where it warned: so what the shadows take is
        // asked for only then
        (List<Solid> Left, bool Quiet, bool Right, List<Shape> Unnoticed) first = ([], false, false, []);
        try
        {
            first = Parted(body, shadows, remade: rays is null);
        }
        catch (ModelingException e) when (IsExpected(e))
        {
            // As one that comes out wrong: the other ways are tried
        }
        if (first is { Quiet: true, Right: true, Left.Count: > 0 } && first.Left.All(p => p.IsValid) && Holds(body, first.Left) && first.Unnoticed.All(t => rays?.Gone(first.Left, t) != false))
            return first.Left;
        // Shadows lie on the body face to face, where the common often fails though the cut is right: the split's pieces then say what is what
        List<Solid>? taken = null, parts = null;
        bool Right(List<Solid> left)
        {
            if (!Holds(body, left))
                return false;
            if (parts is null)
            {
                try
                {
                    return AddsUp(body, left, taken ??= Pieces(body, shadows, BooleanKind.Common));
                }
                catch (ModelingException e) when (IsExpected(e))
                {
                    parts = Pieces(body, shadows, BooleanKind.Split);
                }
            }
            var others = parts.ToList();
            foreach (var piece in left)
            {
                var at = others.FindIndex(p => Same(p.Volume, piece.Volume, [piece]) && p.Center().DistanceTo(piece.Center()) <= 1e-6 * (1 + Math.Sqrt(piece.Area)));
                if (at < 0)
                    return false;
                others.RemoveAt(at);
            }
            return others.Count > 0 && AddsUp(body, left, others);
        }
        // Where neither can be made, or they are wrong themselves, lines along the way say whether what is left is what it reaches: before the ways that take long
        bool Seen(List<Solid> left) => rays is not null && Holds(body, left) && rays.Reached([.. left.Where(p => On(p, start!.Value) > 0)], body, sheets);
        return (first.Right ? Ways(Right, [() => first.Left]) : null) ?? Ways(Seen, [() => first.Left]) ?? Ways(left => Right(left) || Seen(left), [() => OneByOne(body, shadows)])
            ?? (whole is { } from ? Ways(left => Holds(from.Body, left) && AddsUp(from.Body, left, Pieces(from.Body, from.Gone, BooleanKind.Common)), [() => Outside(from.Body, from.Gone)]) : null)
            ?? Ways(left => Right(left) || Seen(left), [() => MadeAgain(body, shadows)])
            ?? throw Failures.Expected(DiagnosticCode.InvalidResult, "What is left beside an obstacle isn't a valid solid.", shapes: body);
    }

    // The body's pieces outside the tools, whether the kernel made them with nothing to say, whether it holds them right (one it says is wrong can be right), and the
    // tools that left no trace in them
    private static (List<Solid> Left, bool Quiet, bool Right, List<Shape> Unnoticed) Parted(Solid body, List<Shape> tools, bool remade, bool brought = false)
    {
        var made = TopoUtil.Boolean(BooleanKind.Cut, [body], tools, retry: remade);
        var quiet = !made.Diagnostics.Any(d => d.Severity == Severity.Warning);
        var right = !made.TryGetInvalid(out var cut);
        if (right)
            cut = Failures.Get(made, () => "cut");
        List<Shape> unnoticed = [.. tools.Where(t => !t.Faces().Any(f => cut!.History.Modified(f).Any() || !cut.History.IsRemoved(f)))];
        if (!brought)
            return ([.. cut!.Shape.Solids().Select(s => s.MadeFrom(cut.History, [body]))], quiet, right, unnoticed);
        // The body is itself brought into an operation on something else, as a rib's wall is. Of the tools, which are that, the kernel tells what lies
        // on them in the pieces cut away: not what becomes of them (decision 87204)
        var own = ModelHistory.FromAlgorithm(cut!.History.Modified, cut.History.Generated, cut.History.IsRemoved, [body], cut.Shape);
        var record = ModelHistory.FromHistory(own.ToHistory(), [], [body]);
        return ([.. cut.Shape.Solids().Select(s => s.MadeBy(record))], quiet, right, unnoticed);
    }

    // What a Boolean leaves of the body, each piece noting that it was made of the body alone, as what the target brings is new to it (decision 81217)
    private static List<Solid> Pieces(Solid body, List<Shape> with, BooleanKind kind)
    {
        var made = Failures.Get(TopoUtil.Boolean(kind, [body], with), () => TopoUtil.BooleanName(kind));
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

    internal static bool Near(in BoundingBox box, Point3D p, double within) =>
        p.X >= box.Minimum.X - within && p.X <= box.Maximum.X + within && p.Y >= box.Minimum.Y - within && p.Y <= box.Maximum.Y + within
        && p.Z >= box.Minimum.Z - within && p.Z <= box.Maximum.Z + within;
}
