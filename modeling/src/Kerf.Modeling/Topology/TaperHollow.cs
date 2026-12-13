using Kerf.Offsets;
using System.Globalization;
using Kerf.Measurement;

namespace Kerf.Modeling;

/// <summary>
/// A tapered extrusion shelled exactly, with no 3D offset (decision 2940): its walls are surfaces of constant slope over the
/// profile's edges, and such a surface moved by t along its normal is the same surface moved by t / sin(slope) along the
/// extrusion, so the shell's other side is the taper itself, carried on past its ends and moved, cut to the floor and the
/// roof the thickness sets.
/// </summary>
/// <remarks>
/// <para>
/// A side of a taper along its profile's normal is S(u, z) = C(u) + z·k·N(u) + z·Z, C the profile's edge, N its unit normal
/// in the plane outward of its wire, k the offset per unit of height (−tan of the taper, for the outer wire) and Z the
/// extrusion's unit direction. Its unit normal is (N − k·Z) / √(1 + k²) up to its sign, the same at every height, so moved
/// by t along it each point lands on C(u) + (z·k + t·√(1 + k²))·N(u) at height z − t·k/√(1 + k²): the section there is the
/// profile's edge offset by its own normal, which is the side's own section at the height z + t·√(1 + k²) / k. So the
/// moved side is the side itself moved along Z by s = −t·√(1 + k²) / k, its corners where the side's corners are, run on
/// as the taper runs them on: exactly, with nothing fitted that the taper itself doesn't fit.
/// </para>
/// <para>
/// So the solid offset by t with the intersection join, where the profile's every side has the one slope (the taper's,
/// with its holes flipped, as they are by default), is the taper carried on past its ends to the heights it needs, moved by
/// s, and cut to its floor and roof (each moved by t, or the opening's own plane where that face is left open). Carried on
/// above the far end it is a longer taper of the same profile; below the profile, the profile extruded the other way with
/// the taper reversed. The shell is the taper less that (inwards), or that less the taper (outwards). Its walls lie on
/// the moved taper's sides; the cuts at its floor and roof are planes.
/// </para>
/// <para>
/// With the arc join an inward shell is the same wherever the taper's corners are all convex, as no wall moved inwards
/// parts from its neighbour; a concave corner, or an outward shell (whose every edge the arc join rounds), is left to the
/// kernel's offset, as is any solid this doesn't recognise as a taper: a shell asked of it behaves as it always has.
/// </para>
/// </remarks>
internal static class TaperHollow
{
    /// <summary>A test's way to force the meeting's solve to fail, on its own flow only.</summary>
    internal sealed record TestSeams(bool Unsolved = false);

    internal static readonly AsyncLocal<TestSeams?> Seams = new();

    /// <summary>Why a taper built for a shell's wall couldn't be built exactly: the kernel's offset is used instead.</summary>
    internal sealed class NotExact(string why) : Exception(why);

    /// <summary>The outline of a taper built for a shell's wall changes shape, as <see cref="TaperOutline.FirstShapeChange"/> says.</summary>
    internal sealed class PieceChanges(TaperOutline.ShapeChange change) : Exception(change.Failure.Message)
    {
        public TaperOutline.ShapeChange Change { get; } = change;

        /// <summary>Whether the taper that changed is the one carried on past the far end (else past the near one).</summary>
        public bool Above { get; init; }

        /// <summary>Whether the change is two of its wires meeting, rather than one wire changing on its own.</summary>
        public bool Meeting { get; init; }
    }

    /// <summary>
    /// What a solid is a taper of: its profile (its near cap, facing along the extrusion), the extrusion's unit direction and
    /// length, the taper (degrees, positive narrowing away from the profile) and whether its holes are flipped, and its two
    /// caps among its faces.
    /// </summary>
    /// <remarks>
    /// <see cref="Rounding"/> is the corners the taper rounds (decision 2923), each a cone from a vertex of the profile, or null
    /// where none is: the taper is rebuilt and carried on with the same corners rounded, which a round's cone, being a
    /// surface of the taper's slope too, keeps exact.
    /// </remarks>
    internal sealed record Taper(Face Profile, Vector3D Up, double Height, double Angle, bool FlipInner, Face Near, Face Far, bool HasHoles,
                                 TaperOutline.Rounding? Rounding = null);

    // How closely a solid's faces must lie on the taper rebuilt from its cap to be taken for it: the ruled build's own fit
    private const double SameWithin = 1e-7;

    /// <summary>
    /// The taper <paramref name="solid"/> is, or null if it isn't one: two parallel planar caps facing apart, every other face
    /// a side of the one slope, and the taper of the one cap to the other, rebuilt exactly, lying on the solid's faces within
    /// 1e-7, face for face. Only a taper along its profile's normal is recognised.
    /// </summary>
    internal static Taper? Recognise(Solid solid) => Recognise(solid, rebuild: true);

    private static Taper? Recognise(Solid solid, bool rebuild)
    {
        var faces = solid.Faces();
        if (faces.Count < 3)
            return null;
        var planes = faces.Where(f => f.GeometryKind == GeometryKind.Plane).ToList();
        if (planes.Count < 2)
            return null;
        var normals = planes.Select(f => f.NormalAt().Normalized()).ToList();
        var candidates = new List<(Face Near, Face Far, Vector3D Up, double Height)>();
        for (int i = 0; i < planes.Count; i++)
            for (int j = 0; j < planes.Count; j++)
            {
                if (i == j || normals[i].Dot(normals[j]) > -1 + 1e-12)
                    continue;
                var up = -1.0 * normals[i];
                var height = (planes[j].Center() - planes[i].Center()).Dot(up);
                if (height > 0)
                    candidates.Add((planes[i], planes[j], up, height));
            }
        // The cap whose edges are the simpler curves first: a ruled taper's far edges are its near ones' offsets, fitted
        // (both would serve, but the profile's own curves are exact); then the larger, so the taper narrows from it
        foreach (var (near, far, up, height) in candidates.OrderBy(c => Complexity(c.Near)).ThenByDescending(c => c.Near.Area))
            if (Candidate(solid, faces, near, far, up, height) is { } taper && (!rebuild || IsRebuilt(solid, taper)))
                return taper;
        return null;
    }

    /// <summary>
    /// The taper <paramref name="solid"/> looks to be, by its caps and the slope of its sides, not yet confirmed: the shell
    /// confirms it against the taper it carries on for its inside (<see cref="LiesOn"/>), which spans the taper's length,
    /// rather than build the taper again on its own.
    /// </summary>
    internal static Taper? Candidate(Solid solid) => Recognise(solid, rebuild: false);

    // Whether the taper rebuilt from its cap, on its own, is the solid face for face
    private static bool IsRebuilt(Solid solid, Taper taper)
    {
        Solid rebuilt;
        // A trial: the rebuilt taper only confirms the solid, and is then thrown away, so what it warns isn't the shell's
        using (WarningLog.Trying())
        {
            try
            {
                rebuilt = SolidExtensions.ExtrudeTaperExactly(taper.Profile, taper.Height * taper.Up, taper.Angle, taper.FlipInner, taper.Rounding);
            }
            catch (Exception e) when (e is ModelingException or NotExact or PieceChanges || Failures.IsFailure(e))
            {
                return false;
            }
        }
        return SameSolid(solid, rebuilt);
    }

    // How many poles a cap's edges hold: a line or circle counts one
    private static int Complexity(Face cap) =>
        cap.Edges().Sum(e => e.TryGetCurve(out var curve, out _) && curve is BSplineCurve3D spline ? spline.ControlPoints.Count
                             : curve is BezierCurve3D bezier ? bezier.ControlPoints.Count : 1);

    private static Taper? Candidate(Solid solid, ShapeList<Face> faces, Face near, Face far, Vector3D up, double height)
    {
        var walls = faces.Where(f => !f.IsSame(near) && !f.IsSame(far)).ToList();
        // The slope of the side on each of the profile's wires, by the side its first edge makes: positive where it leans
        // away from its wire's region going up (an outer wire narrowing, a hole widening)
        var wires = new List<Wire> { near.OuterWire().ValueOrFailure() };
        wires.AddRange(near.InnerWires());
        var slopes = new List<double>();
        foreach (var wire in wires)
        {
            var edge = wire.Edges().First();
            var side = walls.FirstOrDefault(w => w.Edges().Any(e => e.IsSame(edge)));
            if (side.IsEmpty)
                return null;
            slopes.Add(side.NormalAt(edge.PositionAt(0.5)).Normalized().Dot(up));
        }
        var sine = slopes[0];
        if (!(Math.Abs(sine) > 1e-9) || Math.Abs(sine) >= 1 - 1e-9)
            return null;
        // Every side of the one slope, checked at a point of each: a taper's sides are surfaces of constant slope
        foreach (var wall in walls)
        {
            var normal = wall.NormalAt(0.5, 0.5).Normalized();
            if (!(Math.Abs(Math.Abs(normal.Dot(up)) - Math.Abs(sine)) <= 1e-7))
                return null;
        }
        // The slope read exactly where a side is a plane or a cone (a free-form side's is its far curve's fit, 1e-7 over
        // the height): the shell's other side is off by the slope's error times the height
        var exact = walls.FirstOrDefault(w => w.GeometryKind is GeometryKind.Plane or GeometryKind.Cone);
        if (!exact.IsEmpty)
            sine = Math.Sign(sine) * Math.Abs(exact.NormalAt(0.5, 0.5).Normalized().Dot(up));
        else
        {
            // Every side free-form: the slope averaged over a 5 × 5 grid of each, as each point's is off by its far curve's
            // fit, which runs either way (the wavy spline at 2° over 4 read 6.2e-8 mm off over its length from one point)
            double sum = 0;
            int count = 0;
            foreach (var wall in walls)
                for (int a = 0; a < 5; a++)
                    for (int b = 0; b < 5; b++)
                    {
                        sum += Math.Abs(wall.NormalAt((a + 0.5) / 5, (b + 0.5) / 5).Normalized().Dot(up));
                        count++;
                    }
            sine = Math.Sign(sine) * sum / count;
        }
        // The holes flipped (leaning as the outer wire does about their own regions) or not, all alike
        var flip = slopes.Skip(1).All(s => Math.Sign(s) == Math.Sign(sine));
        if (!flip && slopes.Skip(1).Any(s => Math.Sign(s) == Math.Sign(sine)))
            return null;
        var angle = Math.Asin(sine) / Constants.DegToRad;
        // Rounded corners (decision 2923): a wall that is a cone whose apex is a vertex of the near cap, the round the taper
        // made about that vertex; the taper is rebuilt with those corners rounded
        var size = Math.Max(1, near.BoxWithWarnings().Diagonal);
        var vertices = near.Vertices();
        var apexes = new List<Point3D>();
        // (a round's face is its two rulings from the apex and its arc at the far end, its apex's edge degenerate, so three
        // edges and three vertices; an arc's cone has four edges, and a whole circle's two vertices and a seam)
        foreach (var wall in walls.Where(w => w.GeometryKind == GeometryKind.Cone && w.Edges().Count == 3 && w.Vertices().Count == 3))
            foreach (var apex in wall.Vertices())
                if (vertices.Any(v => v.Point.DistanceTo(apex.Point) <= SameWithin * size))
                    apexes.Add(apex.Point);
        var rounding = apexes.Count > 0 ? new TaperOutline.Rounding(apexes) : null;
        return new Taper((Face)near.Reversed(), up, height, angle, flip, near, far, wires.Count > 1, rounding);
    }

    /// <summary>
    /// Whether <paramref name="solid"/> is <paramref name="taper"/>, judged against <paramref name="longer"/>, the same taper
    /// built exactly to its length or beyond: its near caps the same, each of its sides lying on a side of the longer one
    /// (one each, as many as there are), and its far cap's edges on those sides, each within 1e-7 of the size. A solid whose
    /// faces all lie on the taper's sides and caps, bounded where the taper's are, is the taper.
    /// </summary>
    internal static bool LiesOn(Solid solid, Taper taper, Solid longer)
    {
        var size = Math.Max(1, solid.BoxWithWarnings().Diagonal);
        var within = SameWithin * size;
        bool IsCap(Face f) => f.GeometryKind == GeometryKind.Plane && Math.Abs(f.NormalAt().Normalized().Dot(taper.Up)) > 1 - 1e-12;
        var ourWalls = solid.Faces().Where(f => !f.IsSame(taper.Near) && !f.IsSame(taper.Far)).ToList();
        var theirFaces = longer.Faces();
        var theirWalls = theirFaces.Where(f => !IsCap(f)).ToList();
        if (ourWalls.Count != theirWalls.Count)
            return false;
        // The near caps: the same face of the profile's plane
        var theirNear = theirFaces.Where(IsCap).MinBy(f => (f.Center() - taper.Profile.Center()).Dot(taper.Up) is var h ? Math.Abs(h) : 0);
        if (!(Math.Abs(theirNear.Area - taper.Near.Area) <= 3 * TopoUtil.Measured.Tolerance * Math.Max(1, taper.Near.Area))
            || Points(taper.Near).Any(p => !(theirNear.DistanceTo(p) <= within)))
            return false;
        var used = new bool[theirWalls.Count];
        foreach (var wall in ourWalls)
        {
            var points = Points(wall);
            var match = -1;
            for (int k = 0; k < theirWalls.Count && match < 0; k++)
                if (!used[k] && theirWalls[k].GeometryKind == wall.GeometryKind && points.All(p => theirWalls[k].DistanceTo(p) <= within))
                    match = k;
            if (match < 0)
                return false;
            used[match] = true;
        }
        // The far cap bounded where the longer taper's sides are at its height
        var sides = TopoUtil.MakeCompound(theirWalls.Select(f => (Shape)f));
        return taper.Far.Edges().SelectMany(e => new[] { e.PositionAt(0.25), e.PositionAt(0.5), e.PositionAt(0.75) }).All(p => sides.DistanceTo(p) <= within);
    }

    // Points of a face on a 5 × 5 grid of its parameters, those on the face, and its edges' middles
    private static List<Point3D> Points(Face face)
    {
        var points = new List<Point3D>();
        var (uMin, uMax, vMin, vMax) = face.ParameterRange();
        for (int a = 0; a < 5; a++)
            for (int b = 0; b < 5; b++)
            {
                // Classified by its parameters, which never leaves a point undecided as a point's classification can
                var (u, v) = (uMin + (uMax - uMin) * (a + 0.5) / 5, vMin + (vMax - vMin) * (b + 0.5) / 5);
                if (MeasureOperations.Classify(face, new Point2D(u, v)).ValueOrFailure() == Containment.In)
                    points.Add(face.PositionAt((a + 0.5) / 5, (b + 0.5) / 5));
            }
        points.AddRange(face.Edges().Select(e => e.PositionAt(0.5)));
        return points;
    }

    // Whether two solids are the same, within the ruled build's fit: as many faces, the same volume, and each face of the one
    // matched by a face of the other of the same kind, area and centre, on which points of its own lie
    private static bool SameSolid(Solid solid, Solid rebuilt)
    {
        var (ours, theirs) = (solid.Faces(), rebuilt.Faces());
        if (ours.Count != theirs.Count)
            return false;
        var size = Math.Max(1, solid.BoxWithWarnings().Diagonal);
        var volume = solid.Volume;
        if (!(Math.Abs(volume - rebuilt.Volume) <= 3 * TopoUtil.Measured.Tolerance * Math.Abs(volume)))
            return false;
        var areas = theirs.Select(f => f.Area).ToList();
        var centres = theirs.Select(f => f.Center()).ToList();
        foreach (var face in ours)
        {
            var (area, centre) = (face.Area, face.Center());
            var match = -1;
            for (int k = 0; k < theirs.Count && match < 0; k++)
                if (theirs[k].GeometryKind == face.GeometryKind && Math.Abs(areas[k] - area) <= 3 * TopoUtil.Measured.Tolerance * Math.Max(1, area)
                    && (centres[k] - centre).Magnitude <= 1e-6 * size)
                    match = k;
            if (match < 0)
                return false;
            // Points of the face on a 5 × 5 grid of its parameters, those on the face, and its edges' middles
            var points = Points(face);
            var other = theirs[match];
            if (points.Any(p => !(other.DistanceTo(p) <= SameWithin * size)))
                return false;
        }
        return true;
    }

    /// <summary>
    /// Where the holes of a ruled taper, cut from its outer outline's solid, meet that outline or each other, as a change of
    /// the outline's shape: null where no two wires' sides cross and each hole takes away its own volume (the solid holds
    /// the outer wire's less each hole's). The height where they first meet is the lowest point where their sides cross.
    /// </summary>
    /// <remarks>
    /// The sides are asked first, as a crossing near the far end takes away too little to show in the volume (the K3f
    /// self-attack: Liberation Sans's O, its hole meeting its outline 0.2 below the far end of a taper 21.9 long, held its
    /// volume within 1e-7 of the two wires', and its shell's other side crossed itself by the rim).
    /// </remarks>
    internal static TaperOutline.ShapeChange? WiresMeet(TaperOutline outline, List<Solid> wires, List<double> expected, Solid cut, Vector3D direction)
    {
        var held = expected[0] - expected.Skip(1).Sum();
        var allowed = 3 * TopoUtil.Measured.Tolerance * expected.Sum(Math.Abs);
        // Each pair whose sides cross, the lowest point of their crossing along the extrusion
        var up = direction.Normalized();
        var origin = wires[0].Faces().Select(f => f.Center()).MinBy(c => (c - Point3D.Origin).Dot(up));
        (int Wire, int Other, double Height, double? SampledTo)? first = null;
        for (int i = 1; i < wires.Count; i++)
            for (int j = 0; j < i; j++)
            {
                // Their sides only: their caps share the profile's plane and the far end's
                var (vertices, edges) = Sides(wires[i], up).OcpSection(Sides(wires[j], up));
                var points = vertices.Select(v => v.Point).Concat(edges.SelectMany(e => Enumerable.Range(0, 33).Select(k => e.PositionAt(k / 32.0)))).ToList();
                if (points.Count == 0)
                    continue;
                // The lowest of the section's points, then the lowest point where the two sides meet, solved from it: the
                // sampled point is late by its spacing (an off-centre hole's meeting read 4.1e-7 high, the review of e7b02401d)
                var lowest = points.MinBy(p => (p - origin).Dot(up));
                // (the section's spacing: the longest step between its edges' samples)
                var spacing = edges.Count == 0 ? 0 : edges.Max(e => e.Length) / 32;
                var solved = Seams.Value?.Unsolved == true ? null : Lowest(SideFaces(wires[i], up), SideFaces(wires[j], up), lowest, up, origin, spacing);
                var h = solved ?? (lowest - origin).Dot(up);
                if (first is not { } f || h < f.Height)
                    first = (i, j, h, solved is null ? spacing : null);
            }
        if (first is null && Math.Abs(cut.Volume - held) <= allowed)
            return null;
        // They take away less than their own volumes without crossing: one hole lies wholly in another, or outside
        var (wire, other, height, sampledTo) = first ?? (1, 0, 0.0, null);
        return outline.Meeting(wire, other, Math.Clamp(height / direction.Magnitude, 0, 1), sampledTo);
    }

    // A wire's solid's sides, without its caps
    private static Shape Sides(Solid wire, Vector3D up) => TopoUtil.MakeCompound(SideFaces(wire, up).Select(f => (Shape)f));

    private static List<Face> SideFaces(Solid wire, Vector3D up) =>
        [.. wire.Faces().Where(f => !(f.GeometryKind == GeometryKind.Plane && Math.Abs(f.NormalAt().Normalized().Dot(up)) > 1 - 1e-9))];

    /// <summary>
    /// The height along <paramref name="up"/> of the lowest point where a side of the one set meets a side of the other,
    /// solved by Newton's method from <paramref name="near"/>, a point of their section: on the two surfaces at once, and
    /// lowest there, so the line the two meet along is level (n₁ × n₂ across <paramref name="up"/>); null where it doesn't
    /// settle, within 1e-12 of the size, on two faces' insides.
    /// </summary>
    internal static double? Lowest(List<Face> ours, List<Face> theirs, Point3D near, Vector3D up, Point3D origin, double spacing)
    {
        static (Surface S, Face F, double U, double V, double Gap)? On(List<Face> faces, Point3D p)
        {
            (Surface S, Face F, double U, double V, double Gap)? best = null;
            foreach (var face in faces)
            {
                var surface = face.AsSurface();
                if (surface.TryProjectNearest(p, out var at) && (best is not { } b || at.Point.DistanceTo(p) < b.Gap))
                    best = (surface, face, at.U, at.V, at.Point.DistanceTo(p));
            }
            return best;
        }
        if (On(ours, near) is not { } a || On(theirs, near) is not { } b)
            return null;
        var x = new[] { a.U, a.V, b.U, b.V };
        double[] F(double[] q)
        {
            var da = a.S.Derivatives(q[0], q[1], 1);
            var db = b.S.Derivatives(q[2], q[3], 1);
            var gap = da.Point - db.Point;
            var na = da.DerivativeU.Cross(da.DerivativeV);
            var nb = db.DerivativeU.Cross(db.DerivativeV);
            var level = na.Normalized().Cross(nb.Normalized()).Dot(up);
            return [gap.X, gap.Y, gap.Z, level];
        }
        var scale = Math.Max(1, (near - origin).Magnitude);
        for (int n = 0; n < 60; n++)
        {
            var f = F(x);
            if (Math.Abs(f[0]) + Math.Abs(f[1]) + Math.Abs(f[2]) <= 1e-12 * scale && Math.Abs(f[3]) <= 1e-12)
            {
                // Taken only where it is on both faces, and no higher than the section's own lowest point nor further below
                // it than the section's spacing could hide (a solve that wandered off the faces, or to another branch of
                // where the surfaces meet, is the sampled point's: Liberation Sans's a)
                var height = (a.S.Evaluate(x[0], x[1]) - origin).Dot(up);
                var sampled = (near - origin).Dot(up);
                // (on the faces by Kerf's distance to each: a periodic surface's projection can name the parameter a turn away)
                var point = a.S.Evaluate(x[0], x[1]);
                bool Touches(Face face) => MeasureOperations.Distance(Kerf.Construction.ShapeFactory.VertexAt(point), face).TryGetValue(out var d) && d.Value <= 1e-9 * scale + d.Uncertainty;
                // (on any of each set's faces: a hole's side ruled in two halves meets the outline across their seam, its
                // solve on the one half's surface carried past it: the review's off-centre hole)
                var onBoth = ours.Any(Touches) && theirs.Any(Touches);
                return onBoth && height <= sampled + 1e-9 * scale && height >= sampled - spacing ? height : null;
            }
            // The Jacobian by central differences
            var j = new double[4, 4];
            for (int c = 0; c < 4; c++)
            {
                var h = 1e-7 * Math.Max(1, Math.Abs(x[c]));
                var (xp, xm) = ((double[])x.Clone(), (double[])x.Clone());
                xp[c] += h;
                xm[c] -= h;
                var (fp, fm) = (F(xp), F(xm));
                for (int r = 0; r < 4; r++)
                    j[r, c] = (fp[r] - fm[r]) / (2 * h);
            }
            if (SolveFour(j, [-f[0], -f[1], -f[2], -f[3]]) is not { } step)
                return null;
            for (int c = 0; c < 4; c++)
                x[c] += step[c];
        }
        return null;
    }

    // Gaussian elimination with partial pivoting for a 4 × 4 system; null where it is singular
    private static double[]? SolveFour(double[,] m, double[] r)
    {
        const int n = 4;
        for (int c = 0; c < n; c++)
        {
            var pivot = c;
            for (int k = c + 1; k < n; k++)
                if (Math.Abs(m[k, c]) > Math.Abs(m[pivot, c]))
                    pivot = k;
            if (m[pivot, c] == 0)
                return null;
            for (int k = 0; k < n; k++)
                (m[c, k], m[pivot, k]) = (m[pivot, k], m[c, k]);
            (r[c], r[pivot]) = (r[pivot], r[c]);
            for (int k = c + 1; k < n; k++)
            {
                var f = m[k, c] / m[c, c];
                for (int q = c; q < n; q++)
                    m[k, q] -= f * m[c, q];
                r[k] -= f * r[c];
            }
        }
        var x = new double[n];
        for (int k = n - 1; k >= 0; k--)
        {
            var sum = r[k];
            for (int q = k + 1; q < n; q++)
                sum -= m[k, q] * x[q];
            x[k] = sum / m[k, k];
        }
        return x;
    }

    /// <summary>
    /// <paramref name="solid"/> shelled to <paramref name="thickness"/> (positive outwards) with <paramref name="openings"/>
    /// left open, built exactly where it is a taper this can shell (decision 2940); null where it isn't, and the kernel's
    /// offset is used, as for any other solid. Throws where the shell is refused: its inner wall's outline changes shape
    /// (<see cref="ModelingDiagnostics.TaperChangesShape"/>, <see cref="ModelingDiagnostics.TaperCornerGap"/>, each with
    /// the thickness that keeps it as its <see cref="DiagnosticValue.Limit"/>), or the shell is too thick for the taper.
    /// </summary>
    internal static Shape? Shell(Solid solid, IReadOnlyList<Face> openings, double thickness, JoinKind join)
    {
        if (!double.IsFinite(thickness) || thickness == 0)
            return null;
        // The arc join rounds every convex edge outwards (the caps' among them), which this doesn't build
        if (join == JoinKind.Arc && thickness > 0)
            return null;
        if (Candidate(solid) is not { } taper)
            return null;
        // A slope so slight that the sides move along the extrusion past ten thousand times the part's size is all but a
        // prism's: the taper carried on that far loses more to rounding than the shell's tolerance (3e-7°, its open top
        // 1.04e-7 off: the review of e7b02401d), so the kernel's offset shells it as it does a prism
        if (Math.Abs(thickness / Math.Sin(taper.Angle * Constants.DegToRad)) > 1e4 * Math.Max(1, solid.BoxWithWarnings().Diagonal))
            return null;
        // Only the caps may be left open: a side left open needs its neighbours carried on to meet it
        var (nearOpen, farOpen) = (false, false);
        foreach (var opening in openings)
        {
            if (opening.IsSame(taper.Near))
                nearOpen = true;
            else if (opening.IsSame(taper.Far))
                farOpen = true;
            else
                return null;
        }
        // The holes, not flipped, would move the other way along the extrusion from the outer outline
        if (taper.HasHoles && !taper.FlipInner)
            return null;
        // The arc join is the intersection join inwards but at a corner concave for the solid, which it rounds about the
        // taper's corner edge: built where that edge is straight (two lines meeting), else left to the kernel's offset
        var concave = join == JoinKind.Arc ? ConcaveCorners(taper) : [];
        if (concave.Any(c => !c.Straight))
            return null;
        return Build(solid, taper, nearOpen, farOpen, thickness, concave);
    }

    /// <summary>
    /// A corner of the profile concave for the solid: its vertex, and the unit normals of the two sides meeting there in the
    /// profile's plane, outward of the solid (into a hole, for a hole's corner), the side ending there first; straight
    /// where both are lines, so the taper's corner edge is a line.
    /// </summary>
    internal readonly record struct Concave(Point3D Vertex, Vector3D OutA, Vector3D OutB, bool Straight);

    // Whether any corner of the taper's profile is concave for the solid: where its wire turns away from the solid's side
    internal static bool HasConcaveCorner(Taper taper) => ConcaveCorners(taper).Count > 0;

    // The corners of the taper's profile concave for the solid: where its wire turns away from the solid's side
    private static List<Concave> ConcaveCorners(Taper taper)
    {
        var plane = Frame3D.Of(taper.Profile);
        var up = plane.ZDirection;
        var wires = new List<Wire> { taper.Profile.OuterWire().ValueOrFailure() };
        wires.AddRange(taper.Profile.InnerWires());
        var found = new List<Concave>();
        for (int w = 0; w < wires.Count; w++)
        {
            var edges = wires[w].OrderedEdges().ValueOrFailure().ToList();
            var travel = Travel(edges);
            // The wire's own turning about the profile's normal, by the shoelace of its points as it runs
            double twice = 0;
            foreach (var path in travel)
                for (int k = 0; k + 1 < path.Count; k++)
                {
                    var (p, q) = (path[k] - plane.Origin, path[k + 1] - plane.Origin);
                    twice += p.Cross(q).Dot(up);
                }
            // The solid lies inside the outer wire's region and outside a hole's: its outward normal is the travel's
            // tangent across Z, turned by the wire's turning and by which side the solid is
            var side = (w == 0 ? 1 : -1) * Math.Sign(twice);
            for (int k = 0; k < edges.Count; k++)
            {
                var (a, b) = (travel[k], travel[(k + 1) % edges.Count]);
                var ta = (a[^1] - a[^2]).Normalized();
                var tb = (b[1] - b[0]).Normalized();
                var turn = ta.Cross(tb).Dot(up);
                // Smooth (a font's curves join within a millionth), or turning towards the solid's side: convex
                if (Math.Abs(turn) <= 1e-6 && ta.Dot(tb) > 0 || turn * side > 0)
                    continue;
                // A corner the taper rounds is smooth in the solid, its sides tangent to its cone (decision 2923)
                if (taper.Rounding is { } rounded && rounded.At.Any(p => p.DistanceTo(a[^1]) <= SameWithin * Math.Max(1, taper.Profile.BoxWithWarnings().Diagonal)))
                    continue;
                var straight = edges[k].GeometryKind == GeometryKind.Line && edges[(k + 1) % edges.Count].GeometryKind == GeometryKind.Line;
                found.Add(new Concave(a[^1], (1.0 * side) * ta.Cross(up), (1.0 * side) * tb.Cross(up), straight));
            }
        }
        return found;
    }

    // Each edge's points as its wire runs, its first two and last two a ten-millionth apart, so the travel's tangent at each
    // end is read from them; each edge turned to start where the one before it ends
    private static List<List<Point3D>> Travel(List<Edge> edges)
    {
        static List<Point3D> Points(Edge edge)
        {
            var points = new List<Point3D> { edge.PositionAt(0), edge.PositionAt(1e-7) };
            for (int k = 1; k < 16; k++)
                points.Add(edge.PositionAt(k / 16.0));
            points.Add(edge.PositionAt(1 - 1e-7));
            points.Add(edge.PositionAt(1));
            return points;
        }
        var travel = edges.Select(Points).ToList();
        if (travel.Count == 1)
            return travel;
        // The first runs towards the second; each after it from where the one before ends
        double Gap(Point3D p, List<Point3D> path) => Math.Min((p - path[0]).Magnitude, (p - path[^1]).Magnitude);
        if (Gap(travel[0][0], travel[1]) < Gap(travel[0][^1], travel[1]))
            travel[0].Reverse();
        for (int k = 1; k < travel.Count; k++)
            if ((travel[k][^1] - travel[k - 1][^1]).Magnitude < (travel[k][0] - travel[k - 1][^1]).Magnitude)
                travel[k].Reverse();
        return travel;
    }

    private static Shape? Build(Solid solid, Taper taper, bool nearOpen, bool farOpen, double t, List<Concave> concave)
    {
        var (up, height) = (taper.Up, taper.Height);
        var sine = Math.Sin(taper.Angle * Constants.DegToRad);
        // The sides moved by t along their normals are the taper moved by s along the extrusion (the remarks)
        var s = t / sine;
        // The offset solid's floor and roof, and the heights of the taper they come from
        var low = nearOpen ? 0 : -t;
        var high = farOpen ? height : height + t;
        if (!(high - low > 1e-9 * height))
            throw TooThick(t, nearOpen || farOpen ? height : height / 2,
                           $"its floor and roof would meet, as the taper is only {Formatting.Number(height)} long");
        var (a, b) = (low - s, high - s);
        Shape region;
        // A trial: the taper carried on only confirms the solid and bounds the region taken from it, whose own faces are
        // the shell's; the shell is checked as a whole after, and what that warns is the shell's (as before ERR, decision
        // 60003 names this the one deliberate discard)
        using (WarningLog.Trying())
        {
            try
            {
                // The taper carried on above the profile to its own length at least, so the solid is confirmed as the taper
                // against it (decision 2921's cheaper form), and not built again on its own
                var length = Math.Max(b, height);
                Solid above;
                try
                {
                    above = SolidExtensions.ExtrudeTaperExactly(taper.Profile, length * up, taper.Angle, taper.FlipInner, taper.Rounding);
                }
                catch (PieceChanges changed)
                {
                    throw new PieceChanges(changed.Change) { Above = true, Meeting = changed.Meeting };
                }
                if (!LiesOn(solid, taper, above))
                    return null;
                region = Region(taper, a, b, above, length);
            }
            catch (PieceChanges changed) when (changed.Change.Code == ModelingDiagnostics.TaperChangesShape
                                               || changed.Change.Code == ModelingDiagnostics.TaperCornerGap)
            {
                // Said only of a solid confirmed as the taper: one that merely looks like it is the kernel's to shell
                if (!IsRebuilt(solid, taper))
                    return null;
                throw Changes(taper, changed.Change, changed.Above, t, nearOpen, farOpen);
            }
            catch (Exception e) when (e is NotExact or PieceChanges or ModelingException || Failures.IsFailure(e))
            {
                // Not built exactly: the kernel's offset, as for any other solid
                return null;
            }
            region = region.Moved(Placement.Translation(s * up));
        }
        // Nothing inside: the walls moved in fill the taper (an O whose stroke is thinner than the shell's two walls)
        if (!(region.Volume > TopoUtil.Measured.Tolerance * solid.Volume))
            throw TooThick(t, 0, "its walls moved in by the thickness meet everywhere, leaving no inside");
        // The arc join's rounds at the concave corners (inwards only), each the room between the sharp corner and the blend
        List<Shape> tools = [region];
        var removed = region.Volume;
        foreach (var corner in concave)
        {
            Shape blend;
            try
            {
                blend = CornerBlend(taper, corner, -t, low, high);
            }
            catch (Exception e) when (e is ModelingException || Failures.IsFailure(e))
            {
                return null;
            }
            tools.Add(blend);
            removed += blend.Volume;
        }
        // Inwards the shell is the taper less the region; outwards the region less the taper
        // The kernel's Boolean, its history naming what became of each of the taper's faces, edges and vertices: the walls
        // and caps it keeps are the taper's, carried; the inside's faces, from the region, which is no input, are the
        // shell's own (rule B); the opening's rim is what is left of the opening (decisions 2763 and 2918)
        var cut = t < 0 ? TopoUtil.Boolean(BooleanKind.Cut, [solid], tools) : TopoUtil.Boolean(BooleanKind.Cut, [region], [solid]);
        if (!cut.TryGetValue(out var cutBuilt))
        {
            // A bug met turning the Boolean's seams or spheres (kerf.engine-fault carrying turning) fails the shell, never
            // read as "use the kernel's offset" (the split lane's review 5, M1); any other failure, a bug met in the Boolean
            // itself too, is read as before (review 6, S1)
            if (Failures.Faulted(cut, () => "The shell of the tapered extrusion's cut") is { } fault)
                throw fault;
            if (concave.Count > 0)
                return null;
            throw Failures.Expected(ModelingDiagnostics.OffsetFailed, "The shell of the tapered extrusion couldn't be built: the Boolean that cuts its inside away failed.", cut);
        }
        var shell = TopoUtil.Downcast(cutBuilt.Shape);
        if (shell.IsCompound() && TopoUtil.TopLevelShapes(shell) is { Count: 1 } one)
            shell = one[0];
        shell = shell.MadeFrom(cutBuilt.History, [solid]);
        var expected = Math.Abs(solid.Volume - removed);
        var made = shell.Volume;
        // One solid in, one out: a shell in pieces has lost a wall somewhere
        var whole = shell.Solids().Count == 1;
        var right = shell.IsValid && whole && Math.Abs(made - expected) <= 3 * TopoUtil.Measured.Tolerance * Math.Max(solid.Volume, removed);
        // The arc join's rounds cut where the Boolean meets a cylinder tangent to a wall along a line: where that went wrong
        // (the sweep: random polygons whose concave corners turn a few degrees, the rounds slivers the Boolean left in
        // pieces), the kernel's offset is used, as before, with its own checks
        if (!right && concave.Count > 0)
            return null;
        // The cut kept, its warnings are the step's (decision 3033)
        Failures.Keep(cut);
        if (!right)
            throw Failures.Expected(ModelingDiagnostics.OffsetFailed, string.Create(CultureInfo.InvariantCulture,
                $"The shell of the tapered extrusion couldn't be built right: Kerf builds it exactly, as the taper less its own sides moved by "
                + $"the thickness, and that came out {(!shell.IsValid ? "not valid" : !whole ? $"in {shell.Solids().Count} pieces" : $"holding {Formatting.Number(made)} where the taper less its inside holds {Formatting.Number(expected)}")}."), shapes: [shell]);
        return shell;
    }

    /// <summary>
    /// The arc join's blend at a corner concave for the solid, as the room it takes from the sharp corner's: the taper's
    /// corner edge E is a line (two lines meet), and the shell's other side rounds it with the cylinder of radius
    /// <paramref name="radius"/> about E, tangent to both sides moved in (the exact offset of the edge), cut to the shell's
    /// floor and roof (heights <paramref name="low"/> and <paramref name="high"/> along the extrusion). Built by
    /// <see cref="CornerRound.Room"/>, which a taper's own rounded corners share (a cone about the vertical through the
    /// vertex, its radius growing with the height).
    /// </summary>
    internal static Shape CornerBlend(Taper taper, Concave corner, double radius, double low, double high)
    {
        var (up, sine) = (taper.Up, Math.Sin(taper.Angle * Constants.DegToRad));
        var (cos, tan) = (Math.Sqrt(1 - sine * sine), sine / Math.Sqrt(1 - sine * sine));
        // The corner moves with the sides, each moved along its outward normal by −z·tan α: at height z it is
        // v − z·tan α·m, m the vector whose dot with each normal is 1, so E runs along Z − tan α·m
        var (na, nb) = (corner.OutA, corner.OutB);
        var m = (1 / (1 + na.Dot(nb))) * (na + nb);
        var along = (up - tan * m).Normalized();
        // The sides' unit normals in space, tilted up by the slope, both across E; the round touches each side moved in
        // by the radius, so from E towards it is against its normal
        var (sa, sb) = (cos * na + sine * up, cos * nb + sine * up);
        var axis = new CornerRound.Axis(corner.Vertex, along, radius, 0);
        // Along E from a little below the floor to a little above the roof, so the round spans both
        var origin = taper.Profile.Center();
        var reach = Math.Max(radius, 1e-3 * (high - low));
        double At(double height) => (height - (corner.Vertex - origin).Dot(up)) / along.Dot(up);
        return CornerRound.Room(axis, -1.0 * sa, -1.0 * sb, At(low - reach), At(high + reach), up, origin, low, high);
    }

    // The kernel's own code for a shell too thick for the solid, with the thickness no shell reaches as its bound where it is
    // known: a bound, not a limit, as the shell's other side may change shape before it (the sweep: random polygons whose
    // floor and roof would meet at 0.2656 change shape at 0.17)
    private static ModelingException TooThick(double t, double bound, string why)
    {
        var message = $"The shell {Formatting.Number(Math.Abs(t))} thick can't be built: {why}."
                      + (bound > 0 ? $" No shell {Formatting.Number(bound)} thick or more fits; a thinner one may." : " A thinner shell may fit.");
        var error = Diagnostic.Error(OffsetDiagnostics.TooLarge, message);
        if (bound > 0)
            error = error.WithValue(DiagnosticValue.Bound, bound);
        return Failures.Failed([error]);
    }

    // The taper carried on past its ends to span the heights a to b along the extrusion (b > a): above the profile a longer
    // taper of it, below it the profile extruded the other way with the taper reversed, each cut where it runs past
    // The taper carried on past its ends to span the heights a to b along the extrusion (b > a): above the profile the longer
    // taper already built (`above`, `length` long), below it the profile extruded the other way with the taper reversed,
    // each cut where it runs past
    private static Shape Region(Taper taper, double a, double b, Solid above, double length)
    {
        var (profile, up, angle, flip) = (taper.Profile, taper.Up, taper.Angle, taper.FlipInner);
        var pieces = new List<Shape>();
        if (b > 0)
            pieces.Add(above);
        if (a < 0)
            // (a corner rounded above the profile closes below it, the taper reversed, and is sharp there, as the true offset is)
            pieces.Add(SolidExtensions.ExtrudeTaperExactly((Face)profile.Reversed(), a * up, -angle, flip, taper.Rounding));
        var region = pieces.Count == 1 ? pieces[0] : ShapeExtensions.BoolOp([pieces[0]], [pieces[1]], BooleanKind.Fuse);
        // Cut to [a, b] where it runs past: at a above the profile, at b below it, or at b short of the taper's own length
        var (cutBelow, cutAbove) = (a > 0, b < 0 || b > 0 && b < length);
        if (cutBelow || cutAbove)
        {
            var size = 4 * (region.BoxWithWarnings().Diagonal + Math.Abs(a) + Math.Abs(b));
            var origin = taper.Profile.Center();
            var from = cutBelow ? a : b - size;
            var to = cutAbove ? b : from + size;
            var frame = Frame3D.At(origin + from * up, zDirection: up);
            var box = ShapeBuilders.BoxSolid(size, size, to - from, Frame3D.At(frame.Origin - 0.5 * size * frame.XDirection - 0.5 * size * frame.YDirection, frame.XDirection, up));
            region = ShapeExtensions.BoolOp([region], [box], BooleanKind.Common);
        }
        return region;
    }

    // The refusal for a shell whose other side's outline changes shape: in the taper's own terms, the thickness that keeps it
    // the limit. The taper carried on past an end that changed shape spans a length linear in the thickness; the most that
    // fits is the thickness at which it would reach only as far as where it changes
    private static ModelingException Changes(Taper taper, TaperOutline.ShapeChange change, bool above, double t, bool nearOpen, bool farOpen)
    {
        var sine = Math.Sin(taper.Angle * Constants.DegToRad);
        double Length(double thickness) => above ? (farOpen ? taper.Height : taper.Height + thickness) - thickness / sine
                                                 : thickness / sine + (nearOpen ? 0 : thickness);
        var reached = change.Fraction * Length(t);
        var (l0, l1) = (Length(0), Length(1) - Length(0));
        var most = l1 == 0 ? 0 : (reached - l0) / l1;
        var fits = Math.Sign(most) == Math.Sign(t) ? Math.Abs(most) : 0;
        var way = t < 0 ? "in" : "out";
        // The taper carried on narrows where it continues a narrowing taper past its far end, or a widening one past its near
        // end: its narrow end, said so, as which end is "far" is the recognition's choice of cap, not the maker's (the review of
        // e7b02401d: a widening taper's refusal named the far end for the one at its base)
        var narrows = above ? taper.Angle > 0 : taper.Angle < 0;
        var message = $"The shell {Formatting.Number(Math.Abs(t))} thick can't be built: Kerf builds a tapered extrusion's shell exactly, its other "
                      + $"side the taper's own sides moved {way} by the thickness, which are the same taper's sides carried on past its "
                      + $"{(narrows ? "narrow" : "wide")} end and moved along it. Carried on that far, the profile's outline, moved "
                      + $"{(narrows ? "in" : "out")} by {Formatting.Number(change.Moved)}, {change.Why}, so the shell's other side would cross "
                      + (fits > 0 ? $"itself. A shell up to {Formatting.Number(fits)} thick keeps its shape." : "itself.");
        var error = Diagnostic.Error(change.Code, message).WithValue(DiagnosticValue.Limit, fits).WithShapes([(Shape)taper.Profile]);
        return Failures.Failed([error]);
    }
}
