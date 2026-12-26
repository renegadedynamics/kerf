namespace Kerf.Modeling;

/// <summary>
/// A taper's rounded corners (<see cref="TaperCorners.Rounded"/>, decision 2923): the true offset of the outline, in which a
/// corner the taper opens out is an arc about the profile's vertex at the distance moved.
/// </summary>
/// <remarks>
/// <para>
/// Each such corner is taken as an arc of no radius at the profile inserted between its two sides, turning from the one's
/// normal to the other's, its radius growing as the taper moves the outline: offset by s it is the arc about the vertex of
/// radius |s|, tangent to both sides' offsets at their ends. So the rounded outline is the outline of these sides followed
/// as any other (<c>TaperTrace</c>: its changes of shape, its areas and the volume), its sides ruled as any other (decision
/// 2927), the arc's side being the cone from the vertex of half-angle the taper's, tangent to both neighbours along their
/// rulings from the vertex (a side of constant slope is developable, so its tangent plane along that ruling is the cone's).
/// Neither neighbour is trimmed at the round, nor carried on past its end, whatever its curve, so no Boolean is needed and
/// the corner can't fail to meet.
/// </para>
/// <para>
/// A corner the taper opens out is a convex one widening or a concave one narrowing: there the sides' offsets part, and
/// the points at the distance moved from the profile are the arc. A convex corner narrowing or a concave one widening
/// stays sharp, the crossing of the sides' offsets, as in the true offset. A smooth join is no corner.
/// </para>
/// </remarks>
internal sealed partial class TaperOutline
{
    /// <summary>
    /// Which corners of a profile a taper rounds: those at <paramref name="At"/> (points in global coordinates) or, empty,
    /// every corner the taper opens out.
    /// </summary>
    internal sealed record Rounding(IReadOnlyList<Point3D> At);

    // The furthest a corner kept sharp may lie from its round at the far end: the edges' tolerance
    private const double MostSharpReach = EdgeTolerance;

    // Each wire's corners rounded, corner k being where side k of SidesOf ends; null for a wire with none, which is then
    // tapered exactly as with sharp corners
    private readonly bool[]?[] _rounds = [];

    /// <summary>Whether any wire's corners are rounded, so the draft (which keeps them sharp) can't be used.</summary>
    internal bool Rounded => _rounds.Any(r => r is not null);

    /// <summary>Whether wire <paramref name="i"/> has corners rounded.</summary>
    internal bool RoundedWire(int i) => _rounds.Length > i && _rounds[i] is not null;

    // The corners of a wire's sides that the taper rounds, moved by `far`: those it opens out (not smooth, as the ruled build
    // takes a join, turning about the region the way the offset grows), at the points chosen where there are any; null
    // where none is
    private static bool[]? RoundsOf(List<Side> sides, double far, IReadOnlyList<Flat> chosen)
    {
        var n = sides.Count;
        var turning = Turning(sides);
        var rounds = new bool[n];
        var any = false;
        for (int k = 0; k < n; k++)
        {
            var (a, b) = (sides[k], sides[(k + 1) % n]);
            // (the middle of a closed edge split in two is no corner)
            if (a.EndsInside)
                continue;
            var (ta, tb) = (a.Tangent(a.EndParameter), b.Tangent(b.StartParameter));
            var (na, nb) = (a.NormalAt(a.EndParameter), b.NormalAt(b.StartParameter));
            if (ta.Dot(tb) > 0 && (na - nb).Length * Math.Abs(far) <= TrimFit)
                continue;
            // Convex where it turns about the region; opened out where that is the way the outline moves
            if (!(ta.Cross(tb) * turning * far > 0))
                continue;
            var vertex = a.At(a.EndParameter).P;
            if (chosen.Count > 0 && !chosen.Any(p => (p - vertex).Length <= Constants.Tolerance))
                continue;
            // A corner whose sharp corner lies within the edges' tolerance of its round at the far end, |s|·(sec(φ/2) − 1) from
            // it, is kept sharp: there the two are one to that tolerance, and the round may be too small to build (decision
            // 2924). Otherwise it is rounded; where its round is then too small to be built, the taper is refused (BuildSide),
            // never built sharp further from the true offset than the tolerance
            var turn = Math.Abs(Math.Atan2(na.Cross(nb), na.Dot(nb)));
            var reach = Math.Abs(far) * (1 / Math.Cos(turn / 2) - 1);
            if (!(reach > MostSharpReach))
                continue;
            rounds[k] = any = true;
        }
        return any ? rounds : null;
    }

    /// <summary>
    /// For a rounded wire of lines and arcs ruled along the profile's normal (decision 2926): how far the corners and joins of
    /// its solid's far cap lie from the outline's there, worked out by hand (<see cref="MitredOutline"/>), or null where the
    /// solid isn't a face for each side and round and its two caps, the cap isn't that outline (another count of corners, or
    /// another area), or the wire isn't such a one, and the referee
    /// measures it. Its sides are planes and cones built in closed form, each checked on its surface as it was made, trimmed
    /// where their offsets cross exactly; so, as a drafted taper is (<see cref="FarEndWrong"/>), a solid valid between the
    /// profile and a far cap with the outline's corners and area is the taper.
    /// </summary>
    internal Deviation? RoundedFarEnd(int i, RuledPieces pieces)
    {
        if (!RoundedWire(i) || _mitred[i] is not { } mitred)
            return null;
        var (dx, dy, dz) = (Dot(_direction, _plane.XDirection), Dot(_direction, _plane.YDirection), Dot(_direction, _plane.ZDirection));
        if (!(Math.Abs(dx) <= 1e-12 * Math.Abs(dz) && Math.Abs(dy) <= 1e-12 * Math.Abs(dz)))
            return null;
        // Every face where the assembly put it: a side for each of the outline's sides and rounds, and its two caps
        if (pieces.Solid.Faces().Count != SidesFor(i).Count + 2)
            return null;
        var (points, area) = mitred.At(_far[i]);
        var cap = (Face)pieces.FarCap;
        var corners = cap.Vertices().Select(v => _plane.ToLocalCoordinates(v.Point)).ToList();
        if (corners.Count != points.Count)
            return null;
        if (!(Math.Abs(cap.Area - area) <= 1e-9 * Math.Abs(area) + _perimeters[i] * Constants.Tolerance / 100))
            return null;
        double most = 0;
        foreach (var (x, y) in points)
            most = Math.Max(most, corners.Min(c => Math.Sqrt(Sq(c.X - x, c.Y - y))));
        return most <= EdgeTolerance ? new Deviation(most, most, 1) : null;
    }

    // The vertices of wire i's rounded corners, in the profile's plane
    private List<(double X, double Y)> RoundPoints(int i, bool[] rounds)
    {
        var sides = SidesOf(_wires[i]);
        var points = new List<(double X, double Y)>();
        for (int k = 0; k < sides.Count; k++)
            if (rounds[k])
            {
                var p = sides[k].At(sides[k].EndParameter).P;
                points.Add((p.X, p.Y));
            }
        return points;
    }

    // Wire i's sides as the taper follows and rules them: SidesOf's, with a round after each side whose corner is rounded
    private List<Side> SidesFor(int i)
    {
        var sides = SidesOf(_wires[i]);
        if (!RoundedWire(i))
            return sides;
        var rounds = _rounds[i]!;
        var far = _far[i];
        var made = new List<Side>();
        for (int k = 0; k < sides.Count; k++)
        {
            made.Add(sides[k]);
            if (rounds[k])
                made.Add(RoundAfter(sides[k], sides[(k + 1) % sides.Count], far));
        }
        for (int k = 0; k < made.Count; k++)
            made[k].Index = k;
        return made;
    }

    // The round between side a, ending at the vertex, and b, starting there: its angle runs from a's normal to b's as the
    // wire runs (the normals turned outward of the arc's centre: a's and b's own where the corner is convex, widening, and
    // the opposite where it is concave, narrowing), its frame's x axis along the first and its y axis along a's tangent
    private static Side RoundAfter(Side a, Side b, double far)
    {
        var vertex = a.At(a.EndParameter).P;
        var away = far > 0 ? 1 : -1;
        var x = away * a.NormalAt(a.EndParameter);
        var y = a.Tangent(a.EndParameter);
        var end = away * b.NormalAt(b.StartParameter);
        var turn = Math.Atan2(end.Dot(y), end.Dot(x));
        if (!(turn > 0 && turn <= Math.PI))
            throw new RuledFailure("a rounded corner's arc doesn't turn the way its sides do");
        var frame = new Frame3D(new Point3D(vertex.X, vertex.Y, 0), new Direction3D(0, 0, Math.Sign(x.Cross(y))), new Direction3D(x.X, x.Y, 0));
        return new Side
        {
            Index = -1, Edge = default, Curve = null!, Kind = SideKind.Arc, T0 = 0, T1 = turn, Sense = 1,
            Centre = vertex, X = x, Y = y, Radius = 0, Away = away, Normal = 1,
            IsRound = true, RoundOf = SharedVertex(a), RoundFrame = frame,
        };
    }

    // Each wire's rounded corners, for the taper of `rounding`: worked out on the wires' own sides, as the taper reads them;
    // a wire whose sides can't be read exactly can't be rounded, and that is said, never tapered sharp in its place
    private bool[]?[] RoundsFor(Rounding rounding)
    {
        var chosen = rounding.At.Select(p => _plane.ToLocalCoordinates(p)).Select(p => new Flat(p.X, p.Y)).ToList();
        var rounds = new bool[]?[_wires.Count];
        for (int i = 0; i < _wires.Count; i++)
        {
            try
            {
                rounds[i] = RoundsOf(SidesOf(_wires[i]), _far[i], chosen);
            }
            catch (RuledFailure why)
            {
                throw Unroundable(i, why.Message, ruling: false);
            }
        }
        return rounds;
    }

    // A wire asked to be rounded that can't be (its sides can't be read exactly, or can't be ruled): said as the taper not
    // being built, with why, never built with sharp corners in its place or lofted (the loft's far end is the kernel's
    // offset, with sharp corners)
    internal ModelingException Unroundable(int i, string why, bool ruling = true)
    {
        var which = _wires.Count == 1 ? "the profile's outline" : i == 0 ? "the profile's outer outline"
                    : _wires.Count == 2 ? "the profile's hole" : $"hole {i} of the profile's {_wires.Count - 1}";
        var because = ruling
            ? $"{which}'s sides couldn't be ruled exactly, as {why}, and Kerf rounds a taper's corners only on sides it rules exactly"
            : $"on {which}, {why}";
        var message = $"The tapered extrusion of {Number(_taper)}° over {Number(Length)} with rounded corners can't be built: {because}. With sharp "
                      + "corners (TaperCorners.Sharp) it may be built; a straight extrusion needs no offset.";
        var error = Diagnostic.Error(ModelingDiagnostics.TaperNotOffset, message).WithShapes([(Shape)_profile]);
        if (_face is { } index)
            error = error.WithValue(FaceValue, index);
        return Failures.Failed([error]);
    }

    // Whether the area of rounded wire i's outline is a quadratic in the distance moved: every corner that isn't smooth or
    // rounded lies between two lines (a round adds φ·s²/2, a side between fixed ends its length and turn times s and s²/2)
    private bool RoundedQuadratic(int i)
    {
        var sides = SidesOf(_wires[i]);
        var rounds = _rounds[i]!;
        var far = _far[i];
        for (int k = 0; k < sides.Count; k++)
        {
            var (a, b) = (sides[k], sides[(k + 1) % sides.Count]);
            if (rounds[k] || a.EndsInside)
                continue;
            var (ta, tb) = (a.Tangent(a.EndParameter), b.Tangent(b.StartParameter));
            if (ta.Dot(tb) > 0 && (a.NormalAt(a.EndParameter) - b.NormalAt(b.StartParameter)).Length * Math.Abs(far) <= TrimFit)
                continue;
            if (a.Kind != SideKind.Line || b.Kind != SideKind.Line)
                return false;
        }
        return true;
    }
}
