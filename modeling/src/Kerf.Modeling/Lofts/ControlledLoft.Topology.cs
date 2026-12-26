using System.Globalization;
using Kerf.Construction;
using Kerf.Healing;

namespace Kerf.Modeling;

internal static partial class ControlledLoft
{
    /// <summary>
    /// Why a loft's faces didn't close, where it is an edge off a face beside it and the loft is so large that the edges'
    /// 1e-7 mm is finer than its surfaces are held (review 5, S5): its surfaces are fitted to 1e-11 of their coordinates
    /// (decision 3282), so beyond about 1e4 mm two faces' shared edge can part by more than 1e-7 mm. Said, with what to
    /// do; otherwise nothing more.
    /// </summary>
    private static string ApartAtSize(IEnumerable<Shell> shells)
    {
        var points = shells.SelectMany(x => ((Shape)x).Vertices()).Select(x => x.Point).ToList();
        if (points.Count == 0)
            return "";
        var extent = Math.Max(points.Max(p => p.X) - points.Min(p => p.X), Math.Max(points.Max(p => p.Y) - points.Min(p => p.Y), points.Max(p => p.Z) - points.Min(p => p.Z)));
        var reach = points.Max(p => Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z))));
        if (!(EdgeTolerance < 1e-11 * reach))
            return "";
        // The checker's own code for it, check. and OCCT's status in words
        if (!shells.Any(x => ((Shape)x).Validate().Problems.Any(p => p.Code.Value == "check.invalid-curve-on-surface")))
            return "";
        return string.Create(CultureInfo.InvariantCulture,
            $" An edge between two of its faces lies off one of them by more than the edges' {EdgeTolerance:G1} mm: the loft reaches {reach:G3} mm from the origin ({extent:G3} mm across), where {EdgeTolerance:G1} mm is {EdgeTolerance / reach:G2} of its coordinates, finer than its surfaces are held (1e-11 of them). Build it smaller, nearer the origin, and scale or move the part after.");
    }

    /// <summary>
    /// The solid, built directly (decision 2715): one face per column (two for a ring, cut at a middle section, so no
    /// face meets itself), each breakpoint's edge carrying its curve on both faces it bounds, the end sections' edges
    /// shared by the lateral faces and the caps. A banded loft (Straight or NoOvershoot, decision 3296) has a band of
    /// faces for each span, so each section within it is a row of edges the faces either side share. And its record
    /// (decision 2716), kept only where it names every piece of the sections it was given. Each hole is a loop of faces
    /// made as the outer's are, turned to face into the hole, and an inner wire of each cap (decision 3250).
    /// </summary>
    private static (Shape Made, ModelHistory? Record, LoftLateralFaces[] Sides) Assemble(List<Loop> loops, double[] v, bool closed, bool banded,
                                                                IReadOnlyList<Shape> given, Point3D? startTip = null, Point3D? endTip = null, bool surface = false,
                                                                bool straight = false)
    {
        // Each loop without corners as one face round (decisions 3511, 3512); where the solid or sheet so made fails, the
        // loft is made again as decision 2712 cut it, which is the same shape, so nothing is lost but the joins (said for
        // whoever traces the loft); a failure there is the loft's, as before
        Exception? failed = null;
        if (!JoinsOff.Value)
        {
            (Shape Made, ModelHistory? Record, LoftLateralFaces[] Sides)? kept = null;
            IReadOnlyList<Diagnostic> raised = [];
            using (var trying = WarningLog.Trying())
                try
                {
                    kept = AssembleKinds(loops, v, closed, banded, given, startTip, endTip, surface, straight, join: true);
                    raised = trying.Raised;
                }
                catch (Exception e) when (e is not OutOfMemoryException and not OperationCanceledException)
                {
                    failed = e;
                    JoinFellBack?.Invoke(e);
                }
            if (kept is { } joinedMade)
            {
                foreach (var warning in raised)
                    WarningLog.Raise(warning);
                return joinedMade;
            }
        }
        var split = AssembleKinds(loops, v, closed, banded, given, startTip, endTip, surface, straight, join: false);
        // Said, so the face count is explained (decision 3513)
        if (failed is not null)
            WarningLog.Raise(Diagnostic.Info(ModelingDiagnostics.LoftFacesSplit, string.Create(CultureInfo.InvariantCulture,
                $"The loft's sides are one face between each two joined points, not one face round each loop without corners: joined, they didn't make a valid {(surface ? "sheet" : "solid")} ({failed.Message})."))
                .WithValue("loop", -1).WithValue("faces", loops.Sum(x => x.Columns.Length)));
        return split;
    }

    // For tests: told why a loft's joined faces (decision 3511) were given up
    internal static Action<Exception>? JoinFellBack { get; set; }

    private static (Shape Made, ModelHistory? Record, LoftLateralFaces[] Sides) AssembleKinds(List<Loop> loops, double[] v, bool closed, bool banded,
                                                                IReadOnlyList<Shape> given, Point3D? startTip, Point3D? endTip, bool surface,
                                                                bool straight, bool join)
    {
        // A Straight loft's faces and edges as the plain geometry they are (decision 3377); where that can't be built, as
        // B-splines, as before: the same shape either way, so nothing is lost but the kinds
        // (the try's warnings, if any, said for the step only where it is kept)
        if (straight && banded)
        {
            (Shape Made, ModelHistory? Record, LoftLateralFaces[] Sides)? kept = null;
            IReadOnlyList<Diagnostic> raised = [];
            using (var trying = WarningLog.Trying())
                try
                {
                    kept = AssembleOnce(loops, v, closed, banded, given, startTip, endTip, surface, ruled: true, join);
                    raised = trying.Raised;
                }
                catch (Exception e) when (e is not OutOfMemoryException and not OperationCanceledException)
                {
                    // Not silent: why the plain faces were given up, for whoever traces the loft (the shape is the same)
                    System.Diagnostics.Trace.TraceInformation($"Loft: a Straight loft's plain faces (decision 3377) couldn't be built ({e.GetType().Name}: {e.Message}); its faces are B-splines.");
                    RuledFellBack?.Invoke(e);
                }
            if (kept is { } ruledMade)
            {
                foreach (var warning in raised)
                    WarningLog.Raise(warning);
                return ruledMade;
            }
        }
        return AssembleOnce(loops, v, closed, banded, given, startTip, endTip, surface, ruled: false, join);
    }

    // For tests: told why a Straight loft's plain faces were given up (decision 3377), and made to give them up
    internal static Action<Exception>? RuledFellBack { get; set; }
    internal static readonly AsyncLocal<bool> RuledFails = new();

    private static (Shape Made, ModelHistory? Record, LoftLateralFaces[] Sides) AssembleOnce(List<Loop> loops, double[] v, bool closed, bool banded,
                                                                IReadOnlyList<Shape> given, Point3D? startTip, Point3D? endTip, bool surface, bool ruled, bool join)
    {
        // An open loop's breakpoints run from its sections' starts to their ends, one more than its columns, and its first
        // and last edges along the loft bound one face each (decision 3251); a surface loft has no caps
        var open = loops[0].Sections[0].Open;
        // Every section along the loft, a tip among them; a tip's row is one vertex with a degenerate edge for each column
        // (decision 3252)
        var first = startTip is null ? 0 : 1;
        var k = loops[0].Sections.Count + first + (endTip is null ? 0 : 1);
        Point3D? TipAt(int s) => s == 0 && startTip is not null ? startTip : s == k - 1 && endTip is not null ? endTip : null;
        var middle = k / 2;
        // The rows of edges round the loft, each a section at a v; a ring's first row is its last too
        (double V, int Section)[] rows;
        // The bands of faces along the loft, each between two rows (a ring's last ends on its first)
        (int Bottom, int Top, double V0, double V1)[] bands;
        if (banded)
        {
            rows = [.. Enumerable.Range(0, k).Select(s => (v[s], s))];
            var spans = closed ? k : k - 1;
            bands = [.. Enumerable.Range(0, spans).Select(s => (s, (s + 1) % k, v[s], v[s + 1]))];
        }
        else
        {
            rows = closed ? [(0.0, 0), (v[middle], middle)] : [(0.0, 0), (1.0, k - 1)];
            bands = closed ? [(0, 1, 0.0, v[middle]), (1, 0, v[middle], 1.0)] : [(0, 1, 0.0, 1.0)];
        }
        Curve2D Across(double at) => new LineCurve2D(new Point2D(0, at), new Direction2D(1, 0));
        Curve2D Along(double at) => new LineCurve2D(new Point2D(at, 0), new Direction2D(0, 1));

        var faces = new List<Face>();
        // Each loop without corners joined into one face round (decision 3511), on its exact surfaces where its sections
        // are circles on one axis (decision 3512); null where it keeps a face per column
        var joins = new JoinedLoop?[loops.Count];
        for (int l = 0; l < loops.Count; l++)
        {
            if (!join)
                continue;
            joins[l] = JoinOf(loops[l], open, out var why);
            // A loop without corners left split says why, so its face count is explained (decision 3513); while joined
            // B-spline faces are held back (below), such a loop is split as in 0.12.0, and needs no word
            if (why is not null && BSplineJoinsOn.Value)
                WarningLog.Raise(Diagnostic.Info(ModelingDiagnostics.LoftFacesSplit, string.Create(CultureInfo.InvariantCulture,
                    $"The loft's side round {(l == 0 ? "its sections" : $"hole {loops[l].Sections[0].Hole + 1} of the first section")} is {loops[l].Columns.Length} faces, one between each two joined points, not one face round: {why}."))
                    .WithValue("loop", l).WithValue("faces", loops[l].Columns.Length));
        }
        if (!closed)
            for (int l = 0; l < loops.Count; l++)
                if (joins[l] is { } joined)
                {
                    var reach = 0.0;
                    foreach (var p in loops[l].Points)
                        reach = Math.Max(reach, Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z))));
                    joined.Exact = ExactOff.Value ? null : ExactOf(loops[l], joined, bands, rows, s => TipAt(s) is null, first, EdgeTolerance / 10 + 1e-12 * reach);
                }
        // A loop joined into one B-spline face (not on an exact surface) stays split for now (decision 3513): the kernel's
        // shell can't yet open some such faces (Hollow with an opening, "Intersecting wires", where the faces cut shell),
        // and the joined loft mustn't lose what the split one does; its face count is 0.12.0's, so nothing is said. The exact
        // faces shell as the cut ones did
        for (int l = 0; l < loops.Count; l++)
            if (joins[l] is { Exact: null } && !BSplineJoinsOn.Value)
                joins[l] = null;
        var made = loops.Select((loop, l) => joins[l] is { } joined ? JoinedLateral(loop, joined) : Lateral(loop.Columns, loop.Points, loop.Sections)).ToList();
        var sides = joins.Select(x => x is null ? LoftLateralFaces.Split : x.Exact is null ? LoftLateralFaces.Joined : LoftLateralFaces.Revolved).ToArray();
        for (int l = 0; l < loops.Count; l++)
            foreach (var list in made[l].Lateral)
                faces.AddRange(list);

        // A loop's lateral faces, its rows' edges and vertices, and its breakpoints' edges. Within a band, a column may be cut
        // further along the loft (decisions 3283 and 3286: where a rail's curvature can't run on smoothly, or where a
        // column closes to a point at a middle section): its band is then several faces, and the breakpoints either side
        // have an edge for each piece between the cuts of either neighbor
        (List<Face>[,] Lateral, Edge[,] RowEdges, Vertex[,] Vertices, List<Edge>[,] BreakEdges) Lateral(Column[] columns, Point3D[,] points, List<Section> sections)
        {
            var count = columns.Length;
            var breaks = open ? count + 1 : count;
            int Next(int j) => open ? j + 1 : (j + 1) % count;
            int Before(int j) => (j + count - 1) % count;
            // Each column's cuts within each band, besides the band's own ends (none, but beside rails and closed columns)
            var cuts = new double[count, bands.Length][];
            var cut = columns.Any(c => c.Cuts.Count > 0);
            for (int j = 0; j < count; j++)
                for (int b = 0; b < bands.Length; b++)
                    cuts[j, b] = !cut || columns[j].Cuts.Count == 0 ? [] : [.. columns[j].Cuts.Where(x => x > bands[b].V0 && x < bands[b].V1).Order()];
            // Each column's band's pieces along the loft, and each piece's surface
            var whole = new BSplineSurface[count];
            var pieces = new (double V0, double V1, Surface Surface)[count, bands.Length][];
            for (int j = 0; j < count; j++)
            {
                whole[j] = SurfaceOf(columns[j].Grid, columns[j].Basis, columns[j].VBasis);
                for (int b = 0; b < bands.Length; b++)
                {
                    double[] at = cuts[j, b].Length == 0 ? [bands[b].V0, bands[b].V1] : [bands[b].V0, .. cuts[j, b], bands[b].V1];
                    pieces[j, b] = new (double, double, Surface)[at.Length - 1];
                    for (int i = 0; i + 1 < at.Length; i++)
                        // Cut exactly at the middle section: the default tolerance would snap the cut to a knot within 1e-9 of it
                        pieces[j, b][i] = (at[i], at[i + 1], bands.Length == 1 && at.Length == 2 ? whole[j] : whole[j].Segmented(0, 1, at[i], at[i + 1], 1e-15, 1e-15));
                }
            }
            Surface PieceAt(int j, int b, double a0, double a1)
            {
                foreach (var (v0, v1, surface) in pieces[j, b])
                    if (v0 <= a0 && v1 >= a1)
                        return surface;
                throw new InvalidOperationException("A loft's breakpoint edge lies within no piece of its face.");
            }

            var vertices = new Vertex[rows.Length, breaks];
            // Where a column closes to a point on a row's section (decision 3286)
            bool Closes(int r, int j) => TipAt(rows[r].Section) is null && columns[j].Collapsed.Length > 0 && columns[j].Collapsed[rows[r].Section - first];
            for (int r = 0; r < rows.Length; r++)
            {
                var tip = TipAt(rows[r].Section) is { } t ? Vertex.VertexAt(t) : default;
                for (int j = 0; j < breaks; j++)
                    vertices[r, j] = TipAt(rows[r].Section) is null ? Vertex.VertexAt(points[rows[r].Section - first, j]) : tip;
                // Both ends of a column closed to a point are one vertex
                for (int j = 0; j < count; j++)
                    if (Closes(r, j))
                        vertices[r, Next(j)] = vertices[r, j];
            }
            // A Straight loft's ruled faces as planes, cylinders and cones, its sections' lines and arcs as themselves, and its
            // edges along the loft as lines (decision 3377): each band's face where it lies on one; each row's edge its
            // section's own line or arc where every face it bounds can carry it (a plane, cylinder or cone does; a B-spline
            // face a line whose parameter runs with the face's); each breakpoint's edge a line where it is one, its
            // parameter running with the faces'. A face whose edges can't all be so stays a B-spline, and so on round
            var ruledFaces = new RuledFace?[count, bands.Length];
            var ownCurves = new (Curve3D Curve, double T0, double T1, bool Forward, bool Runs)?[rows.Length, count];
            var lines = new bool[breaks, bands.Length];
            if (ruled)
            {
                if (RuledFails.Value)
                    throw new InvalidOperationException("Made to fail, for a test.");
                var reach = 0.0;
                foreach (var p in points)
                    reach = Math.Max(reach, Math.Max(Math.Abs(p.X), Math.Max(Math.Abs(p.Y), Math.Abs(p.Z))));
                var tolerance = EdgeTolerance / 10 + 1e-12 * reach;
                bool Plain(int r) => TipAt(rows[r].Section) is null;
                Piece PieceOf(int r, int j) => sections[rows[r].Section - first].Pieces[columns[j].Piece[rows[r].Section - first]];
                for (int j = 0; j < count; j++)
                    for (int b = 0; b < bands.Length; b++)
                    {
                        var (bottom, top) = (bands[b].Bottom, bands[b].Top);
                        if (columns[j].VBasis.Degree != 1 || pieces[j, b].Length != 1 || columns[j].Rails.Count > 0
                            || !Plain(bottom) || !Plain(top) || Closes(bottom, j) || Closes(top, j))
                            continue;
                        ruledFaces[j, b] = RuledFaceOf(pieces[j, b][0].Surface, bands[b].V0, bands[b].V1, PieceOf(bottom, j), PieceOf(top, j), tolerance);
                    }
                for (int r = 0; r < rows.Length; r++)
                    for (int j = 0; j < count; j++)
                    {
                        if (!Plain(r) || Closes(r, j))
                            continue;
                        var s = rows[r].Section - first;
                        var (ta, tb) = (columns[j].TA[s], columns[j].TB[s]);
                        if (!(Math.Abs(tb - ta) > 0) || OwnCurveOf(PieceOf(r, j), ta, tb, tolerance) is not { } own)
                            continue;
                        // A line runs with its column's B-spline where the column's curve is the line at its parameter mapped
                        // linearly (both bands either side share the curve at their row)
                        var runs = false;
                        if (own is LineCurve3D)
                        {
                            var b = Array.FindIndex(bands, x => x.Bottom == r || x.Top == r);
                            var (surface, at) = bands[b].Bottom == r ? (pieces[j, b][0].Surface, bands[b].V0) : (pieces[j, b][^1].Surface, bands[b].V1);
                            runs = true;
                            for (int i = 0; i <= 16 && runs; i++)
                                runs = surface.Evaluate(i / 16.0, at).DistanceTo(own.Evaluate(ta + (tb - ta) * i / 16.0)) <= tolerance;
                        }
                        ownCurves[r, j] = (own, Math.Min(ta, tb), Math.Max(ta, tb), ta < tb, runs);
                    }
                for (int j = 0; j < breaks; j++)
                    for (int b = 0; b < bands.Length; b++)
                    {
                        var (bottom, top) = (bands[b].Bottom, bands[b].Top);
                        var (hasAfter, hasBefore) = (j < count, !open || j > 0);
                        if (!Plain(bottom) || !Plain(top) || (hasAfter && (cuts[j, b].Length > 0 || columns[j].VBasis.Degree != 1))
                            || (hasBefore && (cuts[Before(j), b].Length > 0 || columns[Before(j)].VBasis.Degree != 1)))
                            continue;
                        var (p0, p1) = (vertices[bottom, j].Point, vertices[top, j].Point);
                        if (!(p0.DistanceTo(p1) > tolerance))
                            continue;
                        // Straight, its parameter running evenly along it, on the faces either side
                        var straight = true;
                        foreach (var (column, side) in new[] { (j, 0.0), (Before(j), 1.0) }.Where((_, n) => n == 0 ? hasAfter : hasBefore))
                            for (int i = 0; i <= 8 && straight; i++)
                                straight = pieces[column, b][0].Surface.Evaluate(side, bands[b].V0 + (bands[b].V1 - bands[b].V0) * i / 8)
                                    .DistanceTo(p0 + (p1 - p0) * (i / 8.0)) <= tolerance;
                        lines[j, b] = straight;
                    }
                // A ruled face only where every edge round it can be carried on it
                for (var changed = true; changed;)
                {
                    changed = false;
                    void Demote(int j, int b)
                    {
                        if (ruledFaces[j, b] is not null)
                            (ruledFaces[j, b], changed) = (null, true);
                    }
                    for (int r = 0; r < rows.Length; r++)
                        for (int j = 0; j < count; j++)
                        {
                            var adjacent = Enumerable.Range(0, bands.Length).Where(b => bands[b].Bottom == r || bands[b].Top == r).ToList();
                            if (adjacent.Any(b => ruledFaces[j, b] is not null) && !OwnRow(r, j))
                                foreach (var b in adjacent)
                                    Demote(j, b);
                        }
                    for (int j = 0; j < breaks; j++)
                        for (int b = 0; b < bands.Length; b++)
                            if (!lines[j, b])
                            {
                                if (j < count)
                                    Demote(j, b);
                                if (!open || j > 0)
                                    Demote(Before(j), b);
                            }
                }
            }
            // Whether a row's edge is its section's own curve (decision 3377)
            bool OwnRow(int r, int j) => ownCurves[r, j] is { } own
                && Enumerable.Range(0, bands.Length).All(b => (bands[b].Bottom != r && bands[b].Top != r) || ruledFaces[j, b] is not null || own.Runs);

            // Each row's edges, one per column: the section's own curve there, on every band it bounds
            var rowEdges = new Edge[rows.Length, count];
            // Where a row is a point bounding two bands (a column closed to a point at a middle section, decision 3286),
            // each band's face has a degenerate edge of its own there
            Dictionary<(int R, int J, int B, bool Top), Edge>? degenerate = null;
            Edge RowEdge(int r, int j, int b, bool top) => degenerate is not null && degenerate.TryGetValue((r, j, b, top), out var own) ? own : rowEdges[r, j];
            for (int r = 0; r < rows.Length; r++)
                for (int j = 0; j < count; j++)
                {
                    var on = new List<(Curve2D, Surface)>();
                    for (int b = 0; b < bands.Length; b++)
                    {
                        if (bands[b].Bottom == r)
                            on.Add((Across(bands[b].V0), pieces[j, b][0].Surface));
                        if (bands[b].Top == r)
                            on.Add((Across(bands[b].V1), pieces[j, b][^1].Surface));
                    }
                    if (TipAt(rows[r].Section) is not null || Closes(r, j))
                    {
                        // The tip: a point of space, a line in the one band's parameters it bounds
                        var vertex = vertices[r, TipAt(rows[r].Section) is null ? j : 0];
                        rowEdges[r, j] = Failures.Get(Edge.Degenerate(vertex, on[0].Item1, on[0].Item2, new Interval(0, 1), EdgeTolerance), () => "a loft's tip");
                        // The other bands' (in the order `on` took them)
                        var n = 0;
                        for (int b = 0; b < bands.Length; b++)
                            foreach (var top in new[] { false, true })
                                if ((top ? bands[b].Top : bands[b].Bottom) == r && n++ > 0)
                                    (degenerate ??= [])[(r, j, b, top)] = Failures.Get(Edge.Degenerate(vertex, on[n - 1].Item1, on[n - 1].Item2, new Interval(0, 1), EdgeTolerance), () => "a loft's tip");
                        continue;
                    }
                    if (OwnRow(r, j))
                    {
                        // The section's own line or arc, on each face as its surface carries it (decision 3377)
                        var (own, t0, t1, forward, _) = ownCurves[r, j]!.Value;
                        var onOwn = new List<(Curve2D, Surface)>();
                        for (int b = 0; b < bands.Length; b++)
                            foreach (var top in new[] { false, true })
                            {
                                if ((top ? bands[b].Top : bands[b].Bottom) != r)
                                    continue;
                                var at = top ? bands[b].V1 : bands[b].V0;
                                onOwn.Add(ruledFaces[j, b] is { } face ? (OwnCurveOn(face, own, t0), face.Surface)
                                    : (forward ? Segment2D(new Point2D(0, at), new Point2D(1, at), t0, t1) : Segment2D(new Point2D(1, at), new Point2D(0, at), t0, t1),
                                       top ? pieces[j, b][^1].Surface : pieces[j, b][0].Surface));
                            }
                        var (from, to) = forward ? (vertices[r, j], vertices[r, Next(j)]) : (vertices[r, Next(j)], vertices[r, j]);
                        var edge = Failures.Get(Edge.FromCurves(own, new Interval(t0, t1), from, to, onOwn, EdgeTolerance), () => "a loft's section edge");
                        rowEdges[r, j] = forward ? edge : edge.Reversed();
                        continue;
                    }
                    var curve = columns[j].Curves[rows[r].Section].ToBSpline();
                    rowEdges[r, j] = Failures.Get(Edge.FromCurves(curve, new Interval(0, 1), vertices[r, j], vertices[r, Next(j)], on, EdgeTolerance),
                                                  () => "a loft's section edge");
                }

            // The cuts' vertices on each breakpoint, made once: on the column after it (or, at an open loop's end, before)
            var cutVertices = cut ? new Dictionary<(int J, double V), Vertex>() : null!;
            // Where a column closes to a point at the cut (a middle section, decision 3286)
            bool ClosesAt(int j, double at)
            {
                var column = columns[j];
                for (int s = 1; s + 1 < column.Collapsed.Length; s++)
                    if (column.Collapsed[s] && Math.Abs(v[s + first] - at) < 1e-12)
                        return true;
                return false;
            }
            Vertex CutVertex(int j, double at)
            {
                // Both ends of a column closed to a point are one vertex
                if (j > 0 && j - 1 < count && ClosesAt(j - 1, at) || j == 0 && !open && ClosesAt(count - 1, at))
                    return CutVertex(Before(j), at);
                if (!cutVertices.TryGetValue((j, at), out var vertex))
                {
                    var column = columns[Math.Min(j, count - 1)];
                    var p = Evaluate(column.Grid, column.Basis, column.VBasis, j == count ? 1 : 0, at).S;
                    cutVertices[(j, at)] = vertex = Vertex.VertexAt(p);
                }
                return vertex;
            }
            // A cut's own edges across its column (the surface's iso-curve there), shared by the two faces it parts
            // (the piece below's and the one above's: the same edge, but where the column closes to a point there, which
            // leaves each a degenerate edge of its own)
            var cutEdges = cut ? new Dictionary<(int J, double V), (Edge Below, Edge Above)>() : null!;
            for (int j = 0; j < count; j++)
                for (int b = 0; b < bands.Length; b++)
                    for (int i = 0; i + 1 < pieces[j, b].Length; i++)
                    {
                        var at = pieces[j, b][i].V1;
                        if (ClosesAt(j, at))
                        {
                            var vertex = CutVertex(j, at);
                            cutEdges[(j, at)] = (Failures.Get(Edge.Degenerate(vertex, Across(at), pieces[j, b][i].Surface, new Interval(0, 1), EdgeTolerance), () => "a loft's point"),
                                                 Failures.Get(Edge.Degenerate(vertex, Across(at), pieces[j, b][i + 1].Surface, new Interval(0, 1), EdgeTolerance), () => "a loft's point"));
                            continue;
                        }
                        var curve = IsoAlong(columns[j], at);
                        var on = new List<(Curve2D, Surface)> { (Across(at), pieces[j, b][i].Surface), (Across(at), pieces[j, b][i + 1].Surface) };
                        var edge = Failures.Get(Edge.FromCurves(curve, new Interval(0, 1), CutVertex(j, at), CutVertex(Next(j), at), on, EdgeTolerance),
                                                () => "a loft's edge across a column");
                        cutEdges[(j, at)] = (edge, edge);
                    }

            // Each breakpoint's edges, a list per band: the iso-curve both columns either side share, on both, in a piece
            // between each two cuts of either
            var breakEdges = new List<Edge>[breaks, bands.Length];
            // Each breakpoint's ends of its pieces in each band, ascending: its n-th edge runs from ends[n] to ends[n + 1]
            var breakEnds = new double[breaks, bands.Length][];
            LoftBasis? lastBasis = null;
            (double[], int[]) lastDistinct = default;
            for (int j = 0; j < breaks; j++)
            {
                // An open loop's last breakpoint is its last column's far side; each column has its own basis along the
                // loft (decision 3282), and the two either side carry the same curve
                var grid = columns[Math.Min(j, count - 1)].Grid;
                var vBasis = columns[Math.Min(j, count - 1)].VBasis;
                // The columns without rails share the loft's basis: its knots made once
                if (!ReferenceEquals(vBasis, lastBasis))
                    (lastBasis, lastDistinct) = (vBasis, vBasis.Distinct());
                var (vKnots, vMultiplicities) = lastDistinct;
                var side = j == count ? grid.GetLength(0) - 1 : 0;
                var vCount = grid.GetLength(1);
                var poles = new Point3D[vCount];
                var weights = new double[vCount];
                for (int m = 0; m < vCount; m++)
                    (poles[m], weights[m]) = (grid[side, m].Point, grid[side, m].W);
                var rational = weights.Any(w => Math.Abs(w - weights[0]) > 1e-15 * Math.Abs(weights[0]));
                var iso = rational
                    ? new BSplineCurve3D(poles, vKnots, vMultiplicities, vBasis.Degree, weights: weights)
                    : new BSplineCurve3D(poles, vKnots, vMultiplicities, vBasis.Degree);
                var before = Before(j);
                var hasAfter = j < count;
                var hasBefore = !open || j > 0;
                for (int b = 0; b < bands.Length; b++)
                {
                    double[] ends = !cut ? [bands[b].V0, bands[b].V1]
                        : [bands[b].V0, .. (hasAfter ? cuts[j, b] : []).Concat(hasBefore ? cuts[before, b] : []).Distinct().Order(), bands[b].V1];
                    breakEnds[j, b] = ends;
                    breakEdges[j, b] = [];
                    if (lines[j, b])
                    {
                        // A line, on each face as its surface carries it (decision 3377)
                        var (from, to) = (vertices[bands[b].Bottom, j], vertices[bands[b].Top, j]);
                        var (p0, p1) = (from.Point, to.Point);
                        var length = p0.DistanceTo(p1);
                        var (a0, a1) = (bands[b].V0, bands[b].V1);
                        (Curve2D, Surface) On(int column, double side)
                        {
                            if (ruledFaces[column, b] is not { } face)
                                return (Segment2D(new Point2D(side, a0), new Point2D(side, a1), 0, length), pieces[column, b][0].Surface);
                            var (q0, q1) = (face.UV(p0), face.UV(p1));
                            var d = q1 - q0;
                            // A plane's, a cylinder's and a cone's parameters run at the line's speed along a ruling
                            return (Math.Abs(d.Magnitude - length) <= 1e-12 * Math.Max(1, length) ? new LineCurve2D(q0, new Direction2D(d.X, d.Y)) : Segment2D(q0, q1, 0, length), face.Surface);
                        }
                        var onLine = new List<(Curve2D, Surface)>();
                        if (hasAfter)
                            onLine.Add(On(j, 0));
                        if (hasBefore)
                            onLine.Add(On(before, 1));
                        breakEdges[j, b].Add(Failures.Get(Edge.FromCurves(new LineCurve3D(p0, (p1 - p0).ToDirection()), new Interval(0, length), from, to, onLine, EdgeTolerance),
                                                          () => "a loft's edge between faces"));
                        continue;
                    }
                    for (int i = 0; i + 1 < ends.Length; i++)
                    {
                        var (a0, a1) = (ends[i], ends[i + 1]);
                        var on = new List<(Curve2D, Surface)>();
                        if (hasAfter)
                            on.Add((Along(0), PieceAt(j, b, a0, a1)));
                        if (hasBefore)
                            on.Add((Along(1), PieceAt(before, b, a0, a1)));
                        // A banded loft's edge is its band's own span of the iso-curve, which turns a corner at each section
                        var curve = banded || ends.Length > 2 ? iso.Segmented(a0, a1, 1e-15) : iso;
                        var from = i == 0 ? vertices[bands[b].Bottom, j] : CutVertex(j, a0);
                        var to = i + 2 == ends.Length ? vertices[bands[b].Top, j] : CutVertex(j, a1);
                        breakEdges[j, b].Add(Failures.Get(Edge.FromCurves(curve, new Interval(a0, a1), from, to, on, EdgeTolerance),
                                                          () => "a loft's edge between faces"));
                    }
                }
            }

            // The lateral faces, each bounded anticlockwise in its parameters: its bottom row (or cut), its right breakpoint's
            // pieces up, its top row (or cut) back, its left breakpoint's pieces down. A section runs anticlockwise about the
            // loft's way, so S_u × S_v points out
            var lateral = new List<Face>[count, bands.Length];
            for (int j = 0; j < count; j++)
                for (int b = 0; b < bands.Length; b++)
                {
                    lateral[j, b] = [];
                    for (int i = 0; i < pieces[j, b].Length; i++)
                    {
                        var (a0, a1, surface) = pieces[j, b][i];
                        if (ruledFaces[j, b] is { } ruledFace)
                            surface = ruledFace.Surface;
                        var bottom = i == 0 ? RowEdge(bands[b].Bottom, j, b, false) : cutEdges[(j, a0)].Above;
                        var top = i + 1 == pieces[j, b].Length ? RowEdge(bands[b].Top, j, b, true) : cutEdges[(j, a1)].Below;
                        Edge[] loop;
                        if (!cut)
                            loop = [bottom, breakEdges[Next(j), b][0], top.Reversed(), breakEdges[j, b][0].Reversed()];
                        else
                        {
                            var right = Between(Next(j), b, a0, a1).ToList();
                            var left = Between(j, b, a0, a1).Reverse().Select(e => e.Reversed()).ToList();
                            loop = [bottom, .. right, top.Reversed(), .. left];
                        }
                        var wire = Failures.Get(Wire.FromEdges(loop), () => "a loft's face's wire");
                        var face = Failures.Get(Face.FromSurface(surface, boundary: wire, checkResult: false), () => "a loft's face");
                        // A hole's faces face into it
                        lateral[j, b].Add(columns != loops[0].Columns ? face.Reversed() : face);
                    }
                }
            return (lateral, rowEdges, vertices, breakEdges);

            // A breakpoint's edges in a band that lie within [a0, a1], in order. Its ends ascend, so they are one run: from
            // the first edge starting at or after a0, while each ends at or before a1. Found by bisection on the ends kept
            // when the edges were made, not by remaking the ends for every edge of every face, which took a long
            // centerline's cuts O(n³ log n) (decision 3292)
            IEnumerable<Edge> Between(int j, int b, double a0, double a1)
            {
                var ends = breakEnds[j, b];
                var edges = breakEdges[j, b];
                int lo = 0, hi = edges.Count;
                while (lo < hi)
                {
                    var mid = (lo + hi) / 2;
                    if (ends[mid] >= a0)
                        hi = mid;
                    else
                        lo = mid + 1;
                }
                for (int n = lo; n < edges.Count && ends[n + 1] <= a1; n++)
                    yield return edges[n];
            }
        }
        // A joined loop's faces (decision 3511): one face for each band, round the loop, its surface the joined one (or
        // its band's exact surface, decision 3512); one edge for each row, closed at the seam's vertex, the section's curve
        // round it (its circle, on an exact surface); one seam edge for each band, carried on its face's surface twice, at
        // u = 0 and at u's end; the faces' edges in the same arrays as a loop of one column's
        (List<Face>[,] Lateral, Edge[,] RowEdges, Vertex[,] Vertices, List<Edge>[,] BreakEdges) JoinedLateral(Loop loop, JoinedLoop joined)
        {
            if (joined.Exact is not null)
                try
                {
                    return JoinedFaces(loop, joined, joined.Exact);
                }
                // (while joined B-spline faces are held back, decision 3513, the whole loft is made again split instead)
                catch (Exception e) when (e is not OutOfMemoryException and not OperationCanceledException && BSplineJoinsOn.Value)
                {
                    // Not silent: why the exact surfaces were given up (the shape is the same, within the plain faces' tolerance)
                    System.Diagnostics.Trace.TraceInformation($"Loft: a loop's exact surfaces (decision 3512) couldn't be built ({e.GetType().Name}: {e.Message}); its face is the joined B-spline.");
                    joined.Exact = null;
                }
            return JoinedFaces(loop, joined, null);
        }

        (List<Face>[,] Lateral, Edge[,] RowEdges, Vertex[,] Vertices, List<Edge>[,] BreakEdges) JoinedFaces(Loop loop, JoinedLoop joined, ExactBand[]? exact)
        {
            var points = loop.Points;
            var vertices = new Vertex[rows.Length, 1];
            for (int r = 0; r < rows.Length; r++)
                vertices[r, 0] = TipAt(rows[r].Section) is { } t ? Vertex.VertexAt(t) : Vertex.VertexAt(points[rows[r].Section - first, 0]);
            var surfaces = new Surface[bands.Length];
            for (int b = 0; b < bands.Length; b++)
                surfaces[b] = exact is not null ? exact[b].Surface
                    : bands.Length == 1 && bands[b].V0 == 0 && bands[b].V1 == 1 ? joined.Surface
                    : joined.Surface.Segmented(0, joined.End, bands[b].V0, bands[b].V1, 1e-15, 1e-15);
            // Where a row is on a band's surface: a line across it at the row's v
            Curve2D RowOn(int b, bool top) => exact is not null
                ? new LineCurve2D(new Point2D(0, top ? exact[b].Top : exact[b].Bottom), new Direction2D(1, 0))
                : Across(top ? bands[b].V1 : bands[b].V0);
            var turn = exact is not null ? 2 * Math.PI : joined.End;

            var rowEdges = new Edge[rows.Length, 1];
            Dictionary<(int R, int B, bool Top), Edge>? degenerate = null;
            for (int r = 0; r < rows.Length; r++)
            {
                var on = new List<(Curve2D, Surface)>();
                var at = new List<(int B, bool Top)>();
                for (int b = 0; b < bands.Length; b++)
                    foreach (var top in new[] { false, true })
                        if ((top ? bands[b].Top : bands[b].Bottom) == r)
                        {
                            on.Add((RowOn(b, top), surfaces[b]));
                            at.Add((b, top));
                        }
                var vertex = vertices[r, 0];
                if (TipAt(rows[r].Section) is not null)
                {
                    // The tip: a point of space, a line in the parameters of each band it bounds, an edge for each
                    rowEdges[r, 0] = Failures.Get(Edge.Degenerate(vertex, on[0].Item1, on[0].Item2, new Interval(0, turn), EdgeTolerance), () => "a loft's tip");
                    for (int n = 1; n < on.Count; n++)
                        (degenerate ??= [])[(r, at[n].B, at[n].Top)] = Failures.Get(Edge.Degenerate(vertex, on[n].Item1, on[n].Item2, new Interval(0, turn), EdgeTolerance), () => "a loft's tip");
                    continue;
                }
                var s = rows[r].Section - first;
                Curve3D curve;
                if (exact is not null)
                {
                    // The section's circle, from its seam, anticlockwise about the axis: its angle is the surfaces' u
                    var circle = joined.Circles![s];
                    var center = circle.Axis.Origin;
                    var radial = vertex.Point - center;
                    radial -= joined.Axis * radial.Dot(joined.Axis);
                    curve = new CircleCurve3D(new Frame3D(center, joined.Axis.ToDirection(), radial.ToDirection()), radial.Magnitude);
                }
                else
                    curve = joined.Curves[s].ToBSpline();
                rowEdges[r, 0] = Failures.Get(Edge.FromCurves(curve, new Interval(0, turn), vertex, vertex, on, EdgeTolerance), () => "a loft's section edge");
            }
            Edge RowEdge(int r, int b, bool top) => degenerate is not null && degenerate.TryGetValue((r, b, top), out var own) ? own : rowEdges[r, 0];

            // The seam's edge in each band, on its face twice: as the face runs up its right side (u at its end), and down
            // its left (u = 0)
            var seams = new List<Edge>[1, bands.Length];
            BSplineCurve3D? iso = exact is null ? IsoAcross(joined.Grid, joined.U, joined.V, 0) : null;
            for (int b = 0; b < bands.Length; b++)
            {
                var (from, to) = (vertices[bands[b].Bottom, 0], vertices[bands[b].Top, 0]);
                Edge seam;
                if (exact is not null)
                    seam = Failures.Get(Edge.FromCurves(exact[b].Seam, exact[b].SeamRange, from, to, [(exact[b].SeamAtTurn, surfaces[b]), (exact[b].SeamAtStart, surfaces[b])], EdgeTolerance),
                                        () => "a loft's seam edge");
                else
                {
                    var (a0, a1) = (bands[b].V0, bands[b].V1);
                    var curve = bands.Length > 1 ? iso!.Segmented(a0, a1, 1e-15) : iso!;
                    seam = Failures.Get(Edge.FromCurves(curve, new Interval(a0, a1), from, to, [(Along(joined.End), surfaces[b]), (Along(0), surfaces[b])], EdgeTolerance),
                                        () => "a loft's seam edge");
                }
                seams[0, b] = [seam];
            }

            // Each band's face, bounded anticlockwise in its parameters: its bottom row, the seam up at u's end, its top row
            // back, the seam down at u = 0
            var lateral = new List<Face>[1, bands.Length];
            for (int b = 0; b < bands.Length; b++)
            {
                var seam = seams[0, b][0];
                Edge[] edges = [RowEdge(bands[b].Bottom, b, false), seam, RowEdge(bands[b].Top, b, true).Reversed(), seam.Reversed()];
                var wire = Failures.Get(Wire.FromEdges(edges), () => "a loft's face's wire");
                var face = Failures.Get(Face.FromSurface(surfaces[b], boundary: wire, checkResult: false), () => "a loft's face");
                // A hole's faces face into it
                lateral[0, b] = [loop != loops[0] ? face.Reversed() : face];
            }
            return (lateral, rowEdges, vertices, seams);
        }

        // The caps, on the end sections' planes, bounded by the lateral faces' own edges (the first row's and the last's):
        // the first faces back along the loft
        var capRows = closed || surface ? [] : new[] { 0, rows.Length - 1 }.Where(r => TipAt(rows[r].Section) is null).ToArray();
        var caps = new Face[capRows.Length];
        for (int c = 0; c < capRows.Length; c++)
        {
            var r = capRows[c];
            var section = loops[0].Sections[rows[r].Section - first];
            // A column closed to a point leaves only its vertex on the cap
            Wire RowWire(int l) => Failures.Get(Wire.FromEdges([.. Enumerable.Range(0, made[l].RowEdges.GetLength(1)).Select(j => made[l].RowEdges[r, j]).Where(e => !e.IsDegenerate)]), () => "a loft's cap's wire");
            var wire = RowWire(0);
            // Its holes' wires run the other way round it
            var holes = Enumerable.Range(1, loops.Count - 1).Select(l => RowWire(l).Reversed()).ToList();
            var plane = new PlaneSurface(section.Centroid, section.Normal.ToDirection());
            var cap = Failures.Get(Face.FromSurface(plane, boundary: wire, holes: holes, checkResult: false), () => "a loft's cap");
            caps[c] = r == 0 ? cap.Reversed() : cap;
            faces.Add(caps[c]);
        }

        Shape result;
        if (surface)
        {
            // A surface loft is one shell of its lateral faces
            var sheet = Shell.Create(faces);
            if (!((Shape)sheet).IsValid)
                throw Failures.Expected(ModelingDiagnostics.LoftFailed, $"The surface loft's faces don't make a valid shell.{ApartAtSize([sheet])}", shapes: [.. given]);
            result = sheet;
        }
        else
        {
            // A ring has no caps to join its loops, so each hole is a shell of its own within the outer's, bounding a void
            var shells = closed && loops.Count > 1
                ? loops.Select((_, l) => Shell.Create([.. made[l].Lateral.Cast<List<Face>>().SelectMany(x => x)])).ToList()
                : [Shell.Create(faces)];
            var closedUp = Solid.FromShells(shells, checkResult: true);
            if (!closedUp.TryKeep(out var made1))
                throw Failures.Expected(ModelingDiagnostics.LoftFailed, $"The loft's faces don't close into a valid solid ({closedUp.Error?.Message}).{ApartAtSize(shells)}",
                                        closedUp.Diagnostics, shapes: [.. given]);
            if (!(made1.Volume > 0))
                throw Failures.Expected(ModelingDiagnostics.LoftFailed, string.Create(CultureInfo.InvariantCulture,
                    $"The loft's faces bound {made1.Volume:G6} mm³, not a volume the right way out."), shapes: [.. given]);
            result = made1;
        }

        // The record: each lateral face generated by its column's section edges; each breakpoint's edge by the vertices it
        // passes through, or by the edges where it passes through none; the end sections' edges and vertices modified into
        // the rows', their pieces where other sections split them; the caps by the end sections (a face given, modified)
        var modified = new Dictionary<Shape, List<Shape>>(ShapeComparer.Same);
        var generated = new Dictionary<Shape, List<Shape>>(ShapeComparer.Same);
        // Its edges where the faces run on smoothly are marked so, as an extrusion's, Sweeps.Loft's and a STEP file's are
        // (decision 86406): a draft or a fillet goes on over such an edge, and a drawing shows it as smooth
        var marked = Failures.Get(result.MarkSmoothEdges(), () => "marking a loft's smooth edges");
        result = marked.Shape;
        void Add(Dictionary<Shape, List<Shape>> map, Shape from, Shape to)
        {
            // The parts were built before the marks: each in the result is its marked copy
            if (marked.History.Modified(to) is [var its])
                to = its;
            if (!map.TryGetValue(from, out var list))
                map[from] = list = [];
            if (!list.Any(x => x.IsSame(to)))
                list.Add(to);
        }
        foreach (var (loop, l) in loops.Select((x, i) => (x, i)))
        {
            var (sections, columns, count) = (loop.Sections, loop.Columns, loop.Columns.Length);
            var (lateral, rowEdges, vertices, breakEdges) = made[l];
            // A joined loop (decision 3511): its band's face generated by every section edge it passes through; its seam's
            // edge by the seam's vertex on each section (or the edge the seam lies in); each section's edges modified into its
            // row's one edge, and its vertex at the seam into the row's vertex. Its other vertices end inside the row's edge
            if (joins[l] is not null)
            {
                for (int b = 0; b < bands.Length; b++)
                {
                    var (v0, v1) = (bands[b].V0, bands[b].V1);
                    var inBand = Enumerable.Range(0, k).Where(s => v[s] >= v0 && v[s] <= v1);
                    if (closed && bands[b].Top == 0)
                        inBand = inBand.Append(0);
                    foreach (var s in inBand.Where(s => TipAt(s) is null))
                    {
                        for (int j = 0; j < count; j++)
                            Add(generated, sections[s - first].Pieces[columns[j].Piece[s - first]].Edge, lateral[0, b][0]);
                        var seamPiece = sections[s - first].Pieces[columns[0].Piece[s - first]];
                        Add(generated, SeamVertex(s) ?? seamPiece.Edge, breakEdges[0, b][0]);
                    }
                }
                for (int r = 0; r < rows.Length; r++)
                {
                    var s = rows[r].Section;
                    if (TipAt(s) is not null)
                    {
                        Add(modified, given[s], vertices[r, 0]);
                        continue;
                    }
                    for (int j = 0; j < count; j++)
                        Add(modified, sections[s - first].Pieces[columns[j].Piece[s - first]].Edge, rowEdges[r, 0]);
                    if (SeamVertex(s) is { } vertex)
                        Add(modified, vertex, vertices[r, 0]);
                    else
                        Add(generated, sections[s - first].Pieces[columns[0].Piece[s - first]].Edge, vertices[r, 0]);
                }
                continue;
            }
            Shape? SeamVertex(int s)
            {
                s -= first;
                var piece = sections[s].Pieces[columns[0].Piece[s]];
                var t = columns[0].TA[s];
                if (t != piece.T0)
                    return null;
                var p = piece.At(t);
                return piece.Edge.Vertices().MinBy(x => x.Point.DistanceTo(p));
            }
            // Section s's vertex at column j's start, if the breakpoint is one
            Shape? EndVertex(int s)
            {
                var piece = sections[s - first].Pieces[columns[^1].Piece[s - first]];
                if (columns[^1].TB[s - first] != piece.T1)
                    return null;
                var p = piece.At(piece.T1);
                return piece.Edge.Vertices().MinBy(x => x.Point.DistanceTo(p));
            }
            Shape? VertexAt(int s, int j)
            {
                s -= first;
                var piece = sections[s].Pieces[columns[j].Piece[s]];
                var t = columns[j].TA[s];
                if (t != piece.T0)
                    return null;
                var p = piece.At(t);
                return piece.Edge.Vertices().MinBy(x => x.Point.DistanceTo(p));
            }
            for (int b = 0; b < bands.Length; b++)
            {
                // The sections the band runs through, its ends included (a ring's last band ends at the first section)
                var (v0, v1) = (bands[b].V0, bands[b].V1);
                var inBand = Enumerable.Range(0, k).Where(s => v[s] >= v0 && v[s] <= v1);
                if (closed && bands[b].Top == 0)
                    inBand = inBand.Append(0);
                foreach (var s in inBand.Where(s => TipAt(s) is null))
                {
                    // An open section's end: the last breakpoint's edge
                    if (open && EndVertex(s) is { } last)
                        foreach (var edge in breakEdges[count, b])
                            Add(generated, last, edge);
                    for (int j = 0; j < count; j++)
                    {
                        var piece = sections[s - first].Pieces[columns[j].Piece[s - first]];
                        foreach (var face in lateral[j, b])
                            Add(generated, piece.Edge, face);
                        foreach (var edge in breakEdges[j, b])
                        {
                            if (VertexAt(s, j) is { } vertex)
                                Add(generated, vertex, edge);
                            else
                            {
                                // The breakpoint lies inside an edge: the edge it lies in, the column's own (it starts there)
                                Add(generated, piece.Edge, edge);
                            }
                        }
                    }
                }
            }
            for (int r = 0; r < rows.Length; r++)
            {
                var s = rows[r].Section;
                // A tip given as a vertex is the loft's tip vertex
                if (TipAt(s) is not null)
                {
                    Add(modified, given[s], vertices[r, 0]);
                    continue;
                }
                if (open && EndVertex(s) is { } last)
                    Add(modified, last, vertices[r, count]);
                for (int j = 0; j < count; j++)
                {
                    var piece = sections[s - first].Pieces[columns[j].Piece[s - first]];
                    Add(modified, piece.Edge, rowEdges[r, j]);
                    if (VertexAt(s, j) is { } vertex)
                        Add(modified, vertex, vertices[r, j]);
                    else
                        Add(generated, piece.Edge, vertices[r, j]);
                }
            }
        }
        for (int c = 0; c < caps.Length; c++)
        {
            var section = loops[0].Sections[rows[capRows[c]].Section - first];
            if (section.Given.TryAs<Face>(out var face))
                Add(modified, face, caps[c]);
            else
                foreach (var piece in loops.SelectMany(x => x.Sections[rows[capRows[c]].Section - first].Pieces))
                    Add(generated, piece.Edge, caps[c]);
        }
        // Each piece of the result found again in the solid as it was made (the shell keeps them as built). The loft makes
        // every part itself and names what it kept of what it was given, so the rest is gone
        var record = ModelHistory.FromAlgorithm(s => modified.TryGetValue(s, out var m) ? m : [],
                                                s => generated.TryGetValue(s, out var g) ? g : [], _ => true, given, result);
        if (!record.NamesEveryPieceOf(given, result))
            record = null;
        return (result, record, sides);
    }

    /// <summary>A column's surface's curve across it at <paramref name="at"/> along the loft, exactly (its poles' rows there).</summary>
    private static BSplineCurve3D IsoAlong(Column column, double at)
    {
        var grid = column.Grid;
        var (nu, nv) = (grid.GetLength(0), grid.GetLength(1));
        var row = column.VBasis.Row(at, 0);
        var poles = new H4[nu];
        for (int i = 0; i < nu; i++)
        {
            var h = new H4(0, 0, 0, 0);
            for (int m = 0; m < nv; m++)
                if (row[m] != 0)
                    h += row[m] * grid[i, m];
            poles[i] = h;
        }
        return new HCurve(column.Basis.Degree, [.. column.Basis.Knots], poles).ToBSpline();
    }

    /// <summary>The kernel's surface of a column's homogeneous poles, rational only where its weights differ.</summary>
    private static BSplineSurface SurfaceOf(H4[,] grid, LoftBasis u, LoftBasis v)
    {
        var (nu, nv) = (grid.GetLength(0), grid.GetLength(1));
        var poles = new Point3D[nu * nv];
        var weights = new double[nu * nv];
        var rational = false;
        for (int i = 0; i < nu; i++)
            for (int m = 0; m < nv; m++)
            {
                poles[i * nv + m] = grid[i, m].Point;
                weights[i * nv + m] = grid[i, m].W;
                rational |= Math.Abs(grid[i, m].W - grid[0, 0].W) > 1e-15 * Math.Abs(grid[0, 0].W);
            }
        var (uKnots, uMultiplicities) = u.Distinct();
        var (vKnots, vMultiplicities) = v.Distinct();
        return rational
            ? new BSplineSurface(new Grid<Point3D>(poles, nu, nv), uKnots, vKnots, uMultiplicities, vMultiplicities, u.Degree, v.Degree,
                                 weights: new Grid<double>(weights, nu, nv))
            : new BSplineSurface(new Grid<Point3D>(poles, nu, nv), uKnots, vKnots, uMultiplicities, vMultiplicities, u.Degree, v.Degree);
    }
}
