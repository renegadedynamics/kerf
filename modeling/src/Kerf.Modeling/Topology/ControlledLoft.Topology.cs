using System.Globalization;
using Kerf.Construction;

namespace Kerf.Modeling;

internal static partial class ControlledLoft
{
    /// <summary>
    /// The solid, built directly (decision 2715): one face per column (two for a ring, cut at a middle section, so no
    /// face meets itself), each breakpoint's edge carrying its curve on both faces it bounds, the end sections' edges
    /// shared by the lateral faces and the caps. A banded loft (Straight or NoOvershoot, decision 85001) has a band of
    /// faces for each span, so each section within it is a row of edges the faces either side share. And its record
    /// (decision 2716), kept only where it names every piece of the sections it was given. Each hole is a loop of faces
    /// made as the outer's are, turned to face into the hole, and an inner wire of each cap (decision 88002).
    /// </summary>
    private static (Shape Made, ModelHistory? Record) Assemble(List<Loop> loops, LoftBasis vBasis, double[] v, bool closed, bool banded,
                                                                IReadOnlyList<Shape> given, Point3D? startTip = null, Point3D? endTip = null, bool surface = false)
    {
        // An open loop's breakpoints run from its sections' starts to their ends, one more than its columns, and its first
        // and last edges along the loft bound one face each (decision 88003); a surface loft has no caps
        var open = loops[0].Sections[0].Open;
        // Every section along the loft, a tip among them; a tip's row is one vertex with a degenerate edge for each column
        // (decision 88004)
        var first = startTip is null ? 0 : 1;
        var k = loops[0].Sections.Count + first + (endTip is null ? 0 : 1);
        Point3D? TipAt(int s) => s == 0 && startTip is not null ? startTip : s == k - 1 && endTip is not null ? endTip : null;
        var (vKnots, vMultiplicities) = vBasis.Distinct();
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
        var made = loops.Select(loop => Lateral(loop.Columns, loop.Points)).ToList();
        for (int l = 0; l < loops.Count; l++)
            foreach (var face in made[l].Lateral)
                faces.Add(face);

        // A loop's lateral faces, its rows' edges and vertices, and its breakpoints' edges
        (Face[,] Lateral, Edge[,] RowEdges, Vertex[,] Vertices, Edge[,] BreakEdges) Lateral(Column[] columns, Point3D[,] points)
        {
            var count = columns.Length;
            var breaks = open ? count + 1 : count;
            int Next(int j) => open ? j + 1 : (j + 1) % count;
            var surfaces = new Surface[count, bands.Length];
            for (int j = 0; j < count; j++)
            {
                var whole = SurfaceOf(columns[j].Grid, columns[j].Basis, vBasis);
                for (int b = 0; b < bands.Length; b++)
                    // Cut exactly at the middle section: the default tolerance would snap the cut to a knot within 1e-9 of it
                    surfaces[j, b] = bands.Length == 1 ? whole : whole.Segmented(0, 1, bands[b].V0, bands[b].V1, 1e-15, 1e-15);
            }

            var vertices = new Vertex[rows.Length, breaks];
            for (int r = 0; r < rows.Length; r++)
            {
                var tip = TipAt(rows[r].Section) is { } t ? Vertex.VertexAt(t) : default;
                for (int j = 0; j < breaks; j++)
                    vertices[r, j] = TipAt(rows[r].Section) is null ? Vertex.VertexAt(points[rows[r].Section - first, j]) : tip;
            }
            // Each row's edges, one per column: the section's own curve there, on every band it bounds
            var rowEdges = new Edge[rows.Length, count];
            for (int r = 0; r < rows.Length; r++)
                for (int j = 0; j < count; j++)
                {
                    var on = new List<(Curve2D, Surface)>();
                    for (int b = 0; b < bands.Length; b++)
                    {
                        if (bands[b].Bottom == r)
                            on.Add((Across(bands[b].V0), surfaces[j, b]));
                        if (bands[b].Top == r)
                            on.Add((Across(bands[b].V1), surfaces[j, b]));
                    }
                    if (TipAt(rows[r].Section) is not null)
                    {
                        // The tip: a point of space, a line in the one band's parameters it bounds
                        rowEdges[r, j] = Failures.Get(Edge.Degenerate(vertices[r, 0], on[0].Item1, on[0].Item2, new Interval(0, 1), EdgeTolerance), () => "a loft's tip");
                        continue;
                    }
                    var curve = columns[j].Curves[rows[r].Section].ToBSpline();
                    rowEdges[r, j] = Failures.Get(Edge.FromCurves(curve, new Interval(0, 1), vertices[r, j], vertices[r, Next(j)], on, EdgeTolerance),
                                                  () => "a loft's section edge");
                }

            // Each breakpoint's edges, one per band: the iso-curve both columns either side share, on both
            var breakEdges = new Edge[breaks, bands.Length];
            for (int j = 0; j < breaks; j++)
            {
                // An open loop's last breakpoint is its last column's far side
                var grid = columns[Math.Min(j, count - 1)].Grid;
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
                var before = (j + count - 1) % count;
                for (int b = 0; b < bands.Length; b++)
                {
                    var on = new List<(Curve2D, Surface)>();
                    if (j < count)
                        on.Add((Along(0), surfaces[j, b]));
                    if (!open || j > 0)
                        on.Add((Along(1), surfaces[before, b]));
                    // A banded loft's edge is its band's own span of the iso-curve, which turns a corner at each section
                    var curve = banded ? iso.Segmented(bands[b].V0, bands[b].V1, 1e-15) : iso;
                    breakEdges[j, b] = Failures.Get(Edge.FromCurves(curve, new Interval(bands[b].V0, bands[b].V1), vertices[bands[b].Bottom, j], vertices[bands[b].Top, j], on, EdgeTolerance),
                                                    () => "a loft's edge between faces");
                }
            }

            // The lateral faces, each bounded anticlockwise in its parameters: its bottom row, its right breakpoint up, its top
            // row back, its left breakpoint down. A section runs anticlockwise about the loft's way, so S_u × S_v points out
            var lateral = new Face[count, bands.Length];
            for (int j = 0; j < count; j++)
                for (int b = 0; b < bands.Length; b++)
                {
                    var loop = new[] { rowEdges[bands[b].Bottom, j], breakEdges[Next(j), b], rowEdges[bands[b].Top, j].Reversed(), breakEdges[j, b].Reversed() };
                    var wire = Failures.Get(Wire.FromEdges(loop), () => "a loft's face's wire");
                    lateral[j, b] = Failures.Get(Face.FromSurface(surfaces[j, b], boundary: wire, checkResult: false), () => "a loft's face");
                    // A hole's faces face into it
                    if (columns != loops[0].Columns)
                        lateral[j, b] = lateral[j, b].Reversed();
                }
            return (lateral, rowEdges, vertices, breakEdges);
        }
        // The caps, on the end sections' planes, bounded by the lateral faces' own edges (the first row's and the last's):
        // the first faces back along the loft
        var capRows = closed || surface ? [] : new[] { 0, rows.Length - 1 }.Where(r => TipAt(rows[r].Section) is null).ToArray();
        var caps = new Face[capRows.Length];
        for (int c = 0; c < capRows.Length; c++)
        {
            var r = capRows[c];
            var section = loops[0].Sections[rows[r].Section - first];
            Wire RowWire(int l) => Failures.Get(Wire.FromEdges([.. Enumerable.Range(0, loops[l].Columns.Length).Select(j => made[l].RowEdges[r, j])]), () => "a loft's cap's wire");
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
                throw Failures.Expected(ModelingDiagnostics.LoftFailed, "The controlled surface loft's faces don't make a valid shell.", shapes: [.. given]);
            result = sheet;
        }
        else
        {
            // A ring has no caps to join its loops, so each hole is a shell of its own within the outer's, bounding a void
            var shells = closed && loops.Count > 1
                ? loops.Select((_, l) => Shell.Create([.. made[l].Lateral.Cast<Face>()])).ToList()
                : [Shell.Create(faces)];
            var closedUp = Solid.FromShells(shells, checkResult: true);
            if (!closedUp.TryKeep(out var made1))
                throw Failures.Expected(ModelingDiagnostics.LoftFailed, $"The controlled loft's faces don't close into a valid solid ({closedUp.Error?.Message}).",
                                        closedUp.Diagnostics, shapes: [.. given]);
            if (!(made1.Volume > 0))
                throw Failures.Expected(ModelingDiagnostics.LoftFailed, string.Create(CultureInfo.InvariantCulture,
                    $"The controlled loft's faces bound {made1.Volume:G6} mm³, not a volume the right way out."), shapes: [.. given]);
            result = made1;
        }

        // The record: each lateral face generated by its column's section edges; each breakpoint's edge by the vertices it
        // passes through, or by the edges where it passes through none; the end sections' edges and vertices modified into
        // the rows', their pieces where other sections split them; the caps by the end sections (a face given, modified)
        var modified = new Dictionary<Shape, List<Shape>>(ShapeComparer.Same);
        var generated = new Dictionary<Shape, List<Shape>>(ShapeComparer.Same);
        void Add(Dictionary<Shape, List<Shape>> map, Shape from, Shape to)
        {
            if (!map.TryGetValue(from, out var list))
                map[from] = list = [];
            if (!list.Any(x => x.IsSame(to)))
                list.Add(to);
        }
        foreach (var (loop, l) in loops.Select((x, i) => (x, i)))
        {
            var (sections, columns, count) = (loop.Sections, loop.Columns, loop.Columns.Length);
            var (lateral, rowEdges, vertices, breakEdges) = made[l];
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
                        Add(generated, last, breakEdges[count, b]);
                    for (int j = 0; j < count; j++)
                    {
                        var piece = sections[s - first].Pieces[columns[j].Piece[s - first]];
                        Add(generated, piece.Edge, lateral[j, b]);
                        if (VertexAt(s, j) is { } vertex)
                            Add(generated, vertex, breakEdges[j, b]);
                        else
                        {
                            // The breakpoint lies inside an edge: the edge it lies in, the column's own (it starts there)
                            Add(generated, piece.Edge, breakEdges[j, b]);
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
        // Each piece of the result found again in the solid as it was made (the shell keeps them as built)
        var record = ModelHistory.FromAlgorithm(s => modified.TryGetValue(s, out var m) ? m : [],
                                                s => generated.TryGetValue(s, out var g) ? g : [], given, result);
        if (!record.NamesEveryPieceOf(given, result))
            record = null;
        return (result, record);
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
