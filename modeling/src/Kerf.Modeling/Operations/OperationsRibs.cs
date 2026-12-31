using System.Globalization;

namespace Kerf.Modeling;

// Ribs and webs (decision 4026): a wall along a line, run from it to whatever of the part stands in its way. The wall is first made
// too long, reaching past all of the part; the part is cut out of it; and the pieces that still hold the line are the rib. A piece that
// also reaches the far end is one the part didn't stop, somewhere across its width, and is refused.
public static partial class Operations
{
    /// <summary>
    /// <paramref name="part"/> with a rib: a wall of <paramref name="thickness"/> along <paramref name="line"/>, filled out from it along
    /// <paramref name="direction"/> to the part's faces.
    /// </summary>
    /// <remarks>
    /// <para>
    /// <b>Which way the wall stands</b> follows from the direction. In the plane of the line (a gusset, its line drawn across the corner),
    /// the line is the rib's edge, and the thickness is across the plane, half each side. Square to that plane (a divider in a tray, its line drawn
    /// on the rim), the wall stands on the line, the thickness half each side of it. A straight line may be ribbed any way but along itself.
    /// </para>
    /// <para>
    /// <b>Every part of the wall must meet the part</b>, all along the line and across its thickness: one that hangs past an edge, or over a
    /// hole right through, is refused rather than left short. The wall fills what it meets on the way: it runs on into a blind hole or a
    /// pocket, to its floor. Where the line runs into the part, the rib starts at the part's face.
    /// </para>
    /// <para>
    /// <b>The line's ends.</b> The rib ends square where the line does. An end that stops just short of the part, by less than the rib's
    /// thickness, is said with the warning <see cref="ModelingDiagnostics.RibEndShort"/>: <see cref="ModelRibOptions.ExtendEnds"/> runs the ends on to
    /// the part, which also closes the wedge between a square end and a wall that is curved or at an angle.
    /// </para>
    /// <para>The rib is joined to the part by one Boolean: <see cref="Select.New"/> gives the edges where it meets the part, and <see cref="Select.Last"/> its own faces
    /// and edges besides.</para>
    /// </remarks>
    /// <param name="part">The part to stiffen.</param>
    /// <param name="line">The open line, or joined lines and curves in a plane, the rib starts from.</param>
    /// <param name="direction">Which way the rib fills, from the line to the part.</param>
    /// <param name="thickness">The rib's thickness.</param>
    /// <param name="options">Both ways, a depth and extended ends; null for the defaults.</param>
    /// <returns>
    /// The part with its rib, or a failure: <see cref="ModelingDiagnostics.RibNotReached"/> where some of it meets nothing of the part;
    /// <see cref="ModelingDiagnostics.RibFailed"/> for a closed or branching line, one that turns back along the direction, a direction along
    /// the line or neither in its plane nor square to it, a line inside the part, or a rib that would add nothing;
    /// <see cref="ModelingDiagnostics.ThinWallFailed"/> where the thickness is too much for the line's bends.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="part"/> or <paramref name="line"/> is null.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The thickness isn't finite and more than zero, or the direction has no length.</exception>
    public static Result<Part> Rib(Part part, IShape line, Vector3D direction, double thickness, ModelRibOptions? options = null)
    {
        LayerArgumentNullException.ThrowIfNull(part);
        LayerArgumentNullException.ThrowIfNull(line);
        return Failures.Try(() => RibsOrThrow(part, [line.AsShape()], direction, thickness, options ?? ModelRibOptions.Default, "rib"));
    }

    /// <summary>
    /// <paramref name="part"/> with several ribs at once, one along each of <paramref name="lines"/>: the grid of a waffle pocket, or the
    /// dividers of a tray. Each is a rib as <see cref="Rib"/> makes one, filled to the part as it was given, and the lines may cross.
    /// </summary>
    /// <param name="part">The part to stiffen.</param>
    /// <param name="lines">The open lines, each a rib.</param>
    /// <param name="direction">Which way the ribs fill, from the lines to the part.</param>
    /// <param name="thickness">The ribs' thickness.</param>
    /// <param name="options">Both ways, a depth and extended ends; null for the defaults.</param>
    /// <returns>The part with its ribs, all joined by one Boolean, or a failure as for <see cref="Rib"/>, saying which line; none is
    /// added if one fails.</returns>
    /// <exception cref="ArgumentNullException"><paramref name="part"/>, <paramref name="lines"/> or one of them is null.</exception>
    /// <exception cref="ArgumentException">No lines are given.</exception>
    /// <exception cref="ArgumentOutOfRangeException">The thickness isn't finite and more than zero, or the direction has no length.</exception>
    public static Result<Part> Web(Part part, IEnumerable<IShape> lines, Vector3D direction, double thickness, ModelRibOptions? options = null)
    {
        LayerArgumentNullException.ThrowIfNull(part);
        var given = Listed(lines);
        if (given.Any(l => l is null))
            throw new LayerArgumentNullException(nameof(lines), "A line is null.");
        if (given.Count == 0)
            throw new LayerArgumentException("A web needs a line for each of its ribs, and none was given.", nameof(lines));
        return Failures.Try(() => RibsOrThrow(part, Shapes(given).ToList(), direction, thickness, options ?? ModelRibOptions.Default, "web"));
    }

    private static Part RibsOrThrow(Part part, List<Shape> lines, Vector3D direction, double thickness, ModelRibOptions options, string what)
    {
        if (!(double.IsFinite(thickness) && thickness > 0))
            throw new LayerArgumentOutOfRangeException(nameof(thickness), thickness, "A rib's thickness must be finite and more than zero.");
        if (!(direction.Magnitude > 0 && double.IsFinite(direction.Magnitude)))
            throw new LayerArgumentOutOfRangeException(nameof(direction), direction, "A rib's direction must have a length.");
        if (part.IsEmpty || !(part.Volume > 0))
            throw Failures.Expected(ModelingDiagnostics.RibFailed, $"The part has no volume, so there is nothing for a {what} to meet.");
        var along = direction.Normalized();
        using var log = HistoryLog.Open();
        var added = InFrame.Run(RibsNear, WarningLog.OpenIn, part.Shape, (IReadOnlyList<Shape>)lines, along, thickness, options, what);
        Part made;
        try
        {
            made = part.With([.. added.Select(a => (a, a.History))], what == "web" ? "Web" : "Rib");
        }
        catch (ModelingException e) when (!Failures.DiagnosticsOf(e).Any(d => d.Code == DiagnosticCode.EngineFault))
        {
            throw Failures.Expected(ModelingDiagnostics.RibFailed, $"The {what} was made up to the part's faces, but couldn't be joined to the part: {e.Error.Message} A thicker {what}, "
                                    + "or a line that crosses round faces more squarely, may build.", Failures.DiagnosticsOf(e), shapes: [.. lines]);
        }
        if (!(made.Volume > part.Volume))
            throw Failures.Expected(ModelingDiagnostics.RibFailed, $"The {what} adds nothing to the part.", shapes: [.. lines]);
        return made;
    }

    // The ribs' pieces, each up to the part
    [NearOrigin]
    private static ShapeList<Shape> RibsNear(Shape part, IReadOnlyList<Shape> lines, Vector3D along, double thickness, ModelRibOptions options, string what)
    {
        var added = new List<Shape>();
        var loose = new List<(string Which, Shape Line, Shape Piece)>();
        // Given as one shape, not face by face: faces of a scaled solid given apart make the kernel's Boolean fail (decision 4038)
        var skin = Skin(part);
        bool Joins(Shape piece) => Area(TopoUtil.BoolOp([Skin(piece)], [skin], BooleanKind.Common)) > 1e-9 * thickness * thickness;
        for (int i = 0; i < lines.Count; i++)
        {
            var which = lines.Count == 1 ? $"The {what}" : $"Rib {(i + 1).ToString(CultureInfo.InvariantCulture)} of the {what}";
            var pieces = RibPieces(part, lines[i], along, thickness, options, which);
            if (options.BothDirections)
                pieces.AddRange(RibPieces(part, lines[i], -along, thickness, options, $"{which}'s other side"));
            // Without a depth the part stopped it. With one, each rib by itself, in all its pieces, has to lie against the part, or against ribs that do: how
            // many solids the whole makes doesn't say so, as one rib can join two bodies while another hangs loose
            if (options.Depth is not null)
                loose.AddRange(TopoUtil.TopLevelShapes(Fused(pieces)).Where(p => !Joins(p)).Select(p => (which, lines[i], p)));
            added.AddRange(pieces);
        }
        if (loose.Count > 0)
        {
            var standing = lines.Count == 1 ? [] : TopoUtil.TopLevelShapes(Fused(added)).Where(Joins).ToList();
            foreach (var rib in loose.GroupBy(l => l.Which))
                if (rib.Count(l => standing.Count == 0 || !(TopoUtil.BoolOp([l.Piece], standing, BooleanKind.Common).Solids().Sum(s => s.Volume) >= l.Piece.Solids().Sum(s => s.Volume) * (1 - 1e-6))) is > 0 and var left)
                    throw Failures.Expected(ModelingDiagnostics.RibNotReached, $"{rib.Key} doesn't join the part{(lines.Count == 1 ? "" : ", by itself or by the others")}: it would be left as {N(left)} loose "
                                            + (left == 1 ? "piece" : "pieces") + " beside it. Give more depth, or none to fill to the part's faces.", shapes: rib.First().Line);
        }
        return new(added);

        static Shape Skin(Shape of) => TopoUtil.MakeCompound(of.Faces().Select(f => (Shape)f));

        static Shape Fused(List<Shape> pieces) => pieces.Count == 1 ? pieces[0] : TopoUtil.BoolOp([pieces[0]], pieces.Skip(1), BooleanKind.Fuse);
    }

    // One side of one rib: what the part leaves of a wall too long for it, where the wall still holds the line
    private static List<Shape> RibPieces(Shape part, Shape given, Vector3D along, double thickness, ModelRibOptions options, string which)
    {
        ModelingException Refused(DiagnosticCode code, string why) => Failures.Expected(code, $"{which} {why}", shapes: given);

        var edges = given.Edges().Where(e => !e.IsEmpty).ToList();
        if (edges.Count == 0 || given.Faces().Count > 0)
            throw Refused(ModelingDiagnostics.RibFailed, "needs a line to run along: an open line, or joined lines and curves.");
        var wires = edges.Count == 1 ? [WireExtensions.MakeWire(edges)] : OneD.EdgesToWires(edges).ToList();
        if (wires.Count != 1)
            throw Refused(ModelingDiagnostics.RibFailed, $"runs along one line, and {N(wires.Count)} that don't join were given: give each its own rib, or all of them as a web.");
        var line = wires[0];
        if (line.IsClosed)
            throw Refused(ModelingDiagnostics.RibFailed, "needs an open line, and this one closes. To fill or wall a closed outline, extrude it.");

        var bounds = TopoUtil.MakeCompound([part, line]).BoxWithWarnings();
        var reach = 2 * (bounds.Diagonal + thickness);
        var within = 1e-6 + 1e-9 * reach;
        // How far a point is outside everything there is: only the far end of a wall that nothing stopped is far out
        double Beyond(Point3D p) => Math.Max(Math.Max(Math.Max(bounds.Minimum.X - p.X, p.X - bounds.Maximum.X), Math.Max(bounds.Minimum.Y - p.Y, p.Y - bounds.Maximum.Y)),
                                             Math.Max(bounds.Minimum.Z - p.Z, p.Z - bounds.Maximum.Z));

        var (first, last) = (line.PositionAt(0), line.PositionAt(1));
        var (from, to) = (-line.TangentAt(0.0), line.TangentAt(1.0));
        var whole = line;
        if (options.ExtendEnds)
            whole = WireExtensions.MakeWire([ShapeBuilders.LineEdge(first + from * reach, first), .. line.OrderedEdges().ValueOrFailure(), ShapeBuilders.LineEdge(last, last + to * reach)]);
        else
            foreach (var end in new[] { first, last })
                if (part.DistanceTo(end) is var gap && gap > within && gap < thickness)
                    WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.RibEndShort, $"{which} ends {N(gap)} short of the part, at {Formatting.Point(end)}: less than its "
                                                        + "thickness, so a gap may not be meant. ExtendEnds runs the ends on to the part.")
                                               .WithShapes([given]).WithValue(DiagnosticValue.Bound, gap));

        var length = options.Depth ?? reach;
        // The wall, and the sheet at its start that the rib must hold
        Solid Wall(Wire run, out Shape start)
        {
            var straight = run.Edges().All(e => e.GeometryKind == GeometryKind.Line)
                           && run.Edges().All(e => new[] { 0.0, 1.0 }.All(t => (e.PositionAt(t) - first).Cross(to).Magnitude <= 1e-9 * reach));
            var plane = straight ? null : run.CommonPlane();
            if (!straight && plane is null)
                throw Refused(ModelingDiagnostics.RibFailed, "needs a line in one plane, and this one isn't.");
            var normal = straight ? to.Cross(along) : plane!.Value.ZDirection.ToVector();
            if (normal.Magnitude <= 1e-6)
                throw Refused(ModelingDiagnostics.RibFailed, "can't fill along its own line: give a direction across it.");
            normal = normal.Normalized();
            var square = Math.Abs(normal.Dot(along));
            if (!straight && square > 1 - 1e-12)
            {
                // Standing on the line
                var bands = ThinWalls.Of([run], ThinWall.Centered(thickness), along).Faces;
                start = bands[0];
                return Failures.Doing(() => "extrude", () => (Solid)TopoUtil.Extrude(bands[0], along * length));
            }
            if (square > 1e-9)
                throw Refused(ModelingDiagnostics.RibFailed, $"fills neither in its line's plane nor square to it: the direction is {N(Math.Asin(Math.Min(1, square)) * Constants.RadToDeg)}° out of the plane.");
            // In the line's plane: the strip between the line and its copy, thickened across the plane. It is a strip only where the line
            // goes one way across the direction
            var across = along.Cross(normal);
            ModelingException Back() => Refused(ModelingDiagnostics.RibFailed, "can't fill where its line runs along the direction or turns back across it: the wall "
                                                + "would lie on itself. Give the line in stretches that each go one way, as a web.");
            double advanced = 0;
            foreach (var edge in run.Edges())
            {
                if (!edge.TryGetCurve(out var curve, out var range))
                    continue;
                double Advance(double t) => curve.Derivatives(t, 1).FirstDerivative.Normalized().Dot(across);
                // The least the edge advances across the direction, over every span of its curve with every dip refined
                var (knots, each) = DenseMeasure.Stretches(curve, range);
                var sites = DenseMeasure.Sites(range.Minimum, range.Maximum, knots, each);
                var way = Math.Sign(Advance(sites[0]));
                if (-DenseMeasure.Largest(t => -way * Advance(t), sites) < 1e-6)
                    throw Back();
                advanced += Math.Abs((edge.PositionAt(1) - edge.PositionAt(0)).Dot(across));
            }
            // Each edge goes one way; they go the same way where their advances add up to the line's
            if (Math.Abs(advanced - Math.Abs((run.PositionAt(1) - run.PositionAt(0)).Dot(across))) > within)
                throw Back();
            var half = normal * (thickness / 2);
            var near = (Wire)((Shape)run).Moved(Placement.Translation(-half));
            var far = (Wire)((Shape)near).Moved(Placement.Translation(along * length));
            var strip = FaceExtensions.MakeFromWires(WireExtensions.MakeWire([.. near.Edges(), ShapeBuilders.LineEdge(near.PositionAt(1), far.PositionAt(1)), .. far.Edges(),
                                                                             ShapeBuilders.LineEdge(near.PositionAt(0), far.PositionAt(0))]), null, null);
            start = TopoUtil.Extrude(near, normal * thickness);
            return Failures.Doing(() => "extrude", () => (Solid)TopoUtil.Extrude(strip, normal * thickness));
        }

        var wall = Wall(line, out var strip);
        var full = strip;
        if (options.ExtendEnds)
            wall = Wall(whole, out full);
        // Of what the part leaves of the wall, what its way reaches from the line with nothing between (decision 4026)
        var flow = new Flow.Along(along, 2 * (length + reach));
        List<Solid> pieces;
        try
        {
            pieces = [.. Cells.Cut(wall, [.. TopLevelSolids(part)], (full, flow), brought: true).Outside.Where(Held).SelectMany(p => flow.Reached(p, full, [], out _, (wall, [.. TopLevelSolids(part)]))).Where(Held)];
        }
        catch (Flow.Untold e)
        {
            throw Refused(ModelingDiagnostics.RibFailed, $"can't be told where to stop: {e.Message}. Draw the line clear of what is in the way.");
        }
        flow.Warn(part);
        if (pieces.Count == 0)
            throw Refused(ModelingDiagnostics.RibFailed, "has nowhere to start: its line lies inside the part.");
        foreach (var piece in pieces)
        {
            var loose = piece.Vertices().Select(v => v.Point).Where(p => Beyond(p) > 0.05 * reach && (options.Depth is null || options.ExtendEnds)).ToList();
            if (loose.Count == 0)
                continue;
            // Past the far end, or past an extended end
            var sideways = options.ExtendEnds && loose.Any(p => Math.Abs((p - first).Dot(along)) < 0.4 * reach);
            throw Refused(ModelingDiagnostics.RibNotReached, sideways
                ? "can't extend its ends to the part: some of an end's wall meets nothing. Draw the line to where the rib should end, without ExtendEnds."
                : "doesn't reach the part: some of it, along its line or across its thickness, passes an edge or runs through a hole and meets nothing. Draw the line "
                  + "where all of the rib meets the part, turn the direction, or give a Depth to end it at.");
        }
        if (options.ExtendEnds && (RunsPast(first, from) ?? RunsPast(last, to)) is { } past)
            throw Refused(ModelingDiagnostics.RibNotReached, $"can't extend its ends to the part: what one of them meets at {Formatting.Point(past)} is narrower than the rib, "
                          + "which would run round it and on to whatever is behind. Draw the line to where the rib should end, without ExtendEnds, or make the rib thinner.");
        return [.. pieces.Select(p => (Shape)p)];

        // Where the sheet the rib starts on begins again beyond an end of the line, behind something of the part: the end was run on past it, not to it
        // (decision 4189). There a step on along the end's way is on the sheet, and a step back isn't
        Point3D? RunsPast(Point3D end, Vector3D way)
        {
            var step = 1e-4 * thickness;
            var sheet = pieces.SelectMany(p => Cells.Lying(p.Faces(), full)).ToList();
            double Off(Point3D p) => sheet.Min(f => ((Shape)f).DistanceTo(p));
            foreach (var edge in sheet.SelectMany(f => f.Edges()).Where(e => !e.IsEmpty))
                foreach (var t in new[] { 0.03, 0.25, 0.5, 0.75, 0.97 })
                    if (edge.PositionAt(t) is var p && (p - end).Dot(way) > within + 2 * step && Off(p + way * step) <= 1e-3 * step && Off(p - way * step) > 1e-2 * step)
                        return p;
            return null;
        }

        // Whether a piece starts on the line as drawn, not only on an end run on past it
        bool Held(Solid piece) => Cells.Lying(piece.Faces(), full) is { Count: > 0 } starts
            && (!options.ExtendEnds || Area(TopoUtil.BoolOp([.. starts.Select(f => (Shape)f)], [strip], BooleanKind.Common)) > 1e-9 * thickness * line.Length);
    }

    private static double Area(Shape shape) => shape.Faces().Sum(f => f.Area);

    private static IEnumerable<Shape> TopLevelSolids(Shape part) => part.Solids().Select(s => (Shape)s);
}
