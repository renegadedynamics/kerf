using System.Globalization;

namespace Kerf.Modeling;

/// <summary>
/// The outline a tapered extrusion's sections follow, and the checks that keep a taper right or loud (Swarf's requests 31
/// and 32): each wire of the profile offset in its plane with sharp corners, as far as the taper moves it at each point
/// along the length.
/// </summary>
/// <remarks>
/// <para>
/// A taper's section a distance s along is its profile's outline moved in (or out) by s·tan(taper), each side carried
/// straight on, corners kept sharp: the offset with the intersection join. That holds only while the offset keeps the
/// outline's shape, side for side. Past the point where a side shrinks away, a gap closes or the outline splits, the sides
/// carried straight on cross each other, and no solid with those sides is the taper (the true one is the roof the outline
/// makes, which Kerf doesn't build). So the outline is offset at the far end first, and if it has changed shape there, the
/// length at which it first does is found, and the taper fails saying so (<see cref="ModelingDiagnostics.TaperChangesShape"/>).
/// </para>
/// <para>
/// While it keeps its shape, the volume of the taper is the integral of the offset's area along the length. The solid built
/// (drafted, or lofted to the far end's outline) is checked against it, so a draft or loft that came out wrong is never
/// returned as right (<see cref="ModelingDiagnostics.TaperInexact"/>). Where every corner lies between two straight sides
/// (or there are no corners, a side meeting the next smoothly), the area is a quadratic in the distance moved (Steiner's
/// formula, each corner adding tan of half its turn), so Simpson's rule on the profile, the middle and the far end is exact.
/// For a wire offset by the kernel, where a curve meets a corner, the corner moves along a curve and the area isn't a quadratic: Simpson's rule on 2, 4, 8 and
/// then 16 pieces, until two in turn agree within a tenth of the tolerance (Richardson's estimate of the error).
/// </para>
/// <para>
/// A wire of lines and circular arcs is worked out by hand (<see cref="MitredOutline"/>), with no kernel offset. Any other
/// wire (a B-spline, an ellipse) is followed exactly too (<c>TaperTrace</c>, decision 2937): each edge offset along its own
/// normal, carried on past its ends round its end's circle of curvature where a corner needs it (decision 2936), each
/// corner the crossing of its sides' offsets; a smooth closed curve's area is Steiner's A + P·d + π·d². The kernel's
/// offset is used only where a wire's sides can't be read exactly, and for the far wire of the loft a wire that can't be
/// ruled falls back on.
/// </para>
/// </remarks>
internal sealed partial class TaperOutline
{
    // The pieces Simpson's rule may use at most, so the samples are kept by sixteenths of the length
    private const int MostPieces = 16;

    private readonly Face _profile;
    private readonly Frame3D _plane;
    private readonly Vector3D _direction;
    private readonly double _taper;
    private readonly List<Wire> _wires;     // in the profile's plane
    private readonly double _height;        // the length along the profile's normal, which the volume is taken over
    private readonly double[] _far;         // each wire's offset at the far end, signed as Offset2D takes it
    private readonly MitredOutline?[] _mitred;
    // For a wire that isn't one of those, its corners, area, length and whether every corner is between lines, worked out
    // when the kernel's offsets are used
    private readonly int[] _corners;
    private readonly double[] _areas;
    private readonly bool[] _quadratic;
    private readonly double[] _perimeters;
    private readonly Dictionary<(int Wire, int Sixteenths), Sample> _samples = [];

    /// <summary>What an offset of one wire gave: the same shape, a changed one, or nothing, as the kernel failed.</summary>
    private enum Outcome { Same, Changed, Failed }

    private readonly record struct Sample(Outcome Outcome, Wire? Wire, double Area, string Why, ModelingException? Failure);

    // Which of the faces an Extrude was given this one is, for the diagnostics' value `face`; null from Solid.ExtrudeTaper
    private readonly int? _face;

    /// <summary>
    /// The outline of <paramref name="profile"/> tapered as <c>Solid.ExtrudeTaper</c> takes its arguments;
    /// <paramref name="face"/> is its index among the faces an <c>Extrude</c> was given, which its diagnostics carry.
    /// </summary>
    public TaperOutline(Face profile, Vector3D direction, double taper, bool flipInner, int? face = null, Rounding? rounding = null)
    {
        _face = face;
        _profile = profile;
        _plane = Frame3D.Of(profile);
        _direction = direction;
        _taper = taper;
        var wires = new List<Wire> { profile.OuterWire().ValueOrFailure() };
        wires.AddRange(profile.InnerWires());
        _wires = [.. wires.Select(w => _plane.ToLocalCoordinates(w))];
        // The outer wire moves in for a positive taper, a hole the other way when flipped (out, for mould release)
        var offset = -direction.Magnitude * Math.Tan(taper * Constants.DegToRad);
        _far = [.. _wires.Select((_, i) => (i > 0 && flipInner ? -1 : 1) * offset)];
        _height = Math.Abs(direction.Dot(_plane.ZDirection));
        _mitred = [.. _wires.Select(MitredOutline.Of)];
        var n = _wires.Count;
        // A wire with corners rounded is followed exactly as any wire that isn't of lines and arcs alone, its rounds among
        // its sides (decision 2923); one with none is tapered exactly as with sharp corners
        _rounds = rounding is null ? new bool[]?[n] : RoundsFor(rounding);
        // (a wire of lines and arcs keeps its closed form, its rounds arcs of no radius among its sides)
        for (int i = 0; i < n; i++)
            if (_rounds[i] is { } rounds)
                _mitred[i] = _mitred[i]?.WithRounds(RoundPoints(i, rounds));
        (_corners, _areas, _quadratic, _perimeters) = (new int[n], new double[n], new bool[n], new double[n]);
        for (int i = 0; i < n; i++)
        {
            if (_mitred[i] is { } mitred)
            {
                (_areas[i], _perimeters[i], _quadratic[i]) = (mitred.Area, mitred.Perimeter, mitred.Quadratic);
                continue;
            }
            List<(Point3D At, bool Straight)> corners;
            try
            {
                corners = Corners(_wires[i]);
            }
            // A free-form edge whose curve stops at an end (a Bézier's first control point its start) has no tangent
            // there, so no normal to move it along: refused in words by the shape check, never with the kernel's
            catch (Exception e) when (Failures.IsFailure(e))
            {
                (_stalled ??= new bool[n])[i] = true;
                corners = [];
            }
            _corners[i] = corners.Count;
            _quadratic[i] = _rounds[i] is not null ? RoundedQuadratic(i) : corners.All(c => c.Straight);
            _areas[i] = FaceExtensions.MakeFromWires(_wires[i], null, null).Area;
            _perimeters[i] = _wires[i].Length;
        }
    }

    // Each wire whose free-form edge stops at an end, its speed falling to nothing, or null if none does
    private readonly bool[]? _stalled;

    /// <summary>The wires of the profile: the outer one first, then its holes.</summary>
    public int Count => _wires.Count;

    /// <summary>Whether wire <paramref name="i"/> has a corner where a side that isn't straight meets another.</summary>
    public bool CurvedCorner(int i) => !_quadratic[i];

    /// <summary>The length of the extrusion.</summary>
    public double Length => _direction.Magnitude;

    /// <summary>How far wire <paramref name="i"/> is moved at the far end, outward of its own region.</summary>
    internal double FarOffset(int i) => _far[i];

    /// <summary>
    /// The warning for a taper whose hole meets the outer outline, or another hole, part way along (decision 2937, amended):
    /// built as the wires' tapers cut, it isn't one outline's taper past there, and the words say where.
    /// </summary>
    internal Diagnostic MeetingWarning(ShapeChange meeting)
    {
        var along = meeting.Fraction * Length;
        var which = _wires.Count == 2 ? "its hole" : $"hole {meeting.Wire} of its {_wires.Count - 1}";
        var met = meeting.Other == 0 ? "the outer outline" : $"hole {meeting.Other}";
        var message = $"The tapered extrusion of {Number(_taper)}° over {Number(Length)} is built as its outer outline's taper less its holes', "
                      + $"but {which}, moved by the taper, meets {met} {Number(along)} along, moved by {Number(meeting.Moved)}: past there the "
                      + "solid isn't the taper of the profile's outline, which would have changed shape, and the hole opens through the side. "
                      + "A shorter extrusion, or a smaller taper, keeps them apart."
                      + (meeting.SampledTo is { } spacing
                          ? $" Where they meet is read from the lowest of their crossing's sampled points, so it may be as much as {Number(spacing)} later: Kerf couldn't solve it exactly."
                          : "");
        var warning = Diagnostic.Warning(ModelingDiagnostics.TaperChangesShape, message).WithValue(DiagnosticValue.Bound, along).WithShapes([(Shape)_profile]);
        if (meeting.SampledTo is { } sampled)
            warning = warning.WithValue("sampled", sampled);
        return _face is { } index ? warning.WithValue(FaceValue, index) : warning;
    }

    /// <summary>
    /// The change of shape where wire <paramref name="i"/> meets another wire <paramref name="fraction"/> of the way along, in
    /// <see cref="FirstShapeChange"/>'s terms, its words as the taper's own.
    /// </summary>
    internal ShapeChange Meeting(int i, int other, double fraction, double? sampledTo = null)
    {
        // Where the meeting's height couldn't be solved, it is the lowest sampled point of the sides' section, said so
        var sampled = sampledTo is { } spacing
            ? $" (where it is read from the lowest of the sides' crossing's sampled points, so it may be as much as {Number(spacing)} later: Kerf couldn't solve it exactly)"
            : "";
        var why = (other == 0 ? "meets the outer outline" : "meets another hole") + sampled;
        var sample = new Sample(Outcome.Changed, null, double.NaN, why, null);
        return new ShapeChange(i, fraction, ModelingDiagnostics.TaperChangesShape, $"has a hole that {why}", Failure(i, fraction, sample))
        {
            Moved = Math.Abs(_far[i] * fraction),
            Other = other,
            SampledTo = sampledTo,
        };
    }

    /// <summary>
    /// Nothing, if every wire offset to the far end keeps its shape; otherwise the failure that says where along it first
    /// changes (<see cref="ModelingDiagnostics.TaperChangesShape"/>, with the length as its <see cref="DiagnosticValue.Bound"/>),
    /// or that the kernel couldn't offset it (<see cref="ModelingDiagnostics.TaperNotOffset"/>).
    /// </summary>
    public ModelingException? ShapeFailure() => FirstShapeChange()?.Failure;

    /// <summary>
    /// Where the outline first changes shape, or can't be followed, as <see cref="ShapeFailure"/> says it: the wire, the
    /// fraction of the length, the code, and in words what happens there (what the outline does, or that a corner's sides
    /// stop meeting), for a caller that tapers this outline on another's behalf and says it in its own words (a shell's
    /// inner wall, decision 2940).
    /// </summary>
    internal sealed record ShapeChange(int Wire, double Fraction, DiagnosticCode Code, string Why, ModelingException Failure)
    {
        /// <summary>How far the outline has moved there, in its plane.</summary>
        public double Moved { get; init; }

        /// <summary>The wire it meets, where the change is two wires meeting.</summary>
        public int Other { get; init; }

        /// <summary>Where the meeting's height is only sampled, the spacing it may be late by; null where it was solved.</summary>
        public double? SampledTo { get; init; }
    }

    /// <inheritdoc cref="ShapeChange"/>
    internal ShapeChange? FirstShapeChange()
    {
        ShapeChange? first = null;
        double firstAt = double.PositiveInfinity;
        ShapeChange Change(int i, double fraction, string why, ModelingException failure) =>
            new(i, fraction, failure.Error.Code, why, failure) { Moved = Math.Abs(_far[i] * fraction) };
        const string parts = "has a corner whose sides, carried on past their ends to meet, curve away from each other and no longer meet";
        for (int i = 0; i < _wires.Count; i++)
        {
            double fraction;
            Sample sample;
            if (_stalled?[i] == true)
                return Change(i, 0, "has a free-form edge whose curve stops at a point", Stalled(i));
            if (_mitred[i] is { } mitred)
            {
                // Worked out exactly, with no offset made
                if (mitred.FirstChangeOrParting(_far[i]) is not { } change)
                    continue;
                (fraction, sample) = (change.Distance / _far[i], new(Outcome.Changed, null, double.NaN, change.Why, null));
                if (change.Parted is { } corner && fraction < firstAt)
                {
                    (firstAt, first) = (fraction, Change(i, fraction, parts, Unmet(i, fraction, corner)));
                    continue;
                }
            }
            else if (TraceOf(i) is not null)
            {
                // Followed exactly, with no offset made (decision 2937)
                if (TracedChangeKept(i) is not { } change)
                    continue;
                (fraction, sample) = (change.Distance / _far[i], new(Outcome.Changed, null, double.NaN, change.Why, null));
                if (change.Parted is { } corner && fraction < firstAt)
                {
                    (firstAt, first) = (fraction, Change(i, fraction, parts, Unmet(i, fraction, corner)));
                    continue;
                }
                if (change.Unsolved is { } stuck && fraction < firstAt)
                {
                    (firstAt, first) = (fraction, Change(i, fraction, "can't be followed at a corner", Unsolved(i, fraction, stuck)));
                    continue;
                }
            }
            // A wire whose sides can't be read exactly: judged by the kernel's offset, as before
            else if (At(i, MostPieces).Outcome == Outcome.Same)
                continue;
            else
                (fraction, sample) = FirstChange(i);
            if (fraction < firstAt)
                (firstAt, first) = (fraction, Change(i, fraction, sample.Why, Failure(i, fraction, sample)));
        }
        return first;
    }

    /// <summary>Wire <paramref name="i"/> offset to the far end, placed there, its offset curves fitted with B-splines for a loft.</summary>
    public Wire FarWire(int i)
    {
        var sample = At(i, MostPieces);
        if (sample.Outcome != Outcome.Same)
            throw Failure(i, 1, sample);
        var fitted = OneD.OffsetCurvesToBSplines(sample.Wire!.Value);
        return WireExtensions.MakeWireOrEmpty(_plane.FromLocalCoordinates(fitted).Edges()).Moved(Placement.Translation(_direction));
    }

    /// <summary>
    /// The volume the taper of wire <paramref name="i"/> holds, the integral of its offset's area along the length, and the
    /// most the solid built for it may differ by and still be taken as right.
    /// </summary>
    public (double Volume, double Tolerance) Expected(int i)
    {
        // The volume is a second guard now (decision 2934): the sides measured decide. Its allowance is the sides' area
        // times the tolerance, what a loft right to the tolerance can hold of the taper's volume, the volume's own
        // rounding (a part in 10⁹) added below
        var tolerance = _height * _perimeters[i] * Constants.Tolerance;
        if (_mitred[i] is { } mitred)
        {
            // The outline's exact areas along the length, integrated; where the rule's error can't be made tiny, it is added
            var (exact, error) = mitred.Volume(_far[i], _height);
            return (exact, tolerance + 1e-9 * Math.Abs(exact) + 10 * error);
        }
        if (_corners[i] == 0 && OffsetDoesntFold(i))
        {
            // A smooth closed curve, no corner at all: offset by d it holds A + P·d + π·d² while it keeps its shape (Steiner's
            // formula, its tangent turning once round), exactly, where the kernel's offset of it can be a few parts in 10⁶
            // off (the bumped circle of radius 50 drawn in 5° over 4: 7739.6015 against Steiner's 7739.5865). It keeps its
            // shape where its offset neither folds back (1 + κ·d stays positive along it) nor changes shape otherwise,
            // which the shape's check has judged by the kernel's offset (decision 2929)
            var far = _far[i];
            var exact = _height * (_areas[i] + _perimeters[i] * far / 2 + Math.PI * far * far / 3);
            return (exact, tolerance + 1e-9 * Math.Abs(exact));
        }
        if (TraceOf(i) is not null)
        {
            // The outline followed exactly, its areas integrated (decision 2937)
            try
            {
                var (exact, error) = TracedVolume(i);
                return (exact, tolerance + 1e-9 * Math.Abs(exact) + 10 * error);
            }
            catch (TraceLost lost)
            {
                throw Lost(i, lost);
            }
        }
        var previous = Simpson(i, 2);
        if (_quadratic[i])
            return (previous, tolerance + 1e-9 * Math.Abs(previous));
        for (int pieces = 4; pieces <= MostPieces; pieces *= 2)
        {
            var next = Simpson(i, pieces);
            var error = Math.Abs(next - previous) / 15;
            if (error <= tolerance / 10)
                return (next, tolerance + 1e-9 * Math.Abs(next));
            previous = next;
        }
        // The rule hasn't settled: the error left is added to the tolerance, so a solid within it is taken as right only
        // as far as the estimate can say, never refused for the estimate's own error
        var left = Math.Abs(Simpson(i, MostPieces) - Simpson(i, MostPieces / 2)) / 15;
        return (previous, tolerance + 1e-9 * Math.Abs(previous) + 10 * left);
    }

    /// <summary>
    /// Whether wire <paramref name="i"/>, offset as far as the far end, stays a curve with no cusp: each arc's offset keeps
    /// a positive radius and each free-form edge's 1 + κ·d stays positive along it, κ its curvature (decision 2929).
    /// </summary>
    private bool OffsetDoesntFold(int i)
    {
        try
        {
            foreach (var side in SidesOf(_wires[i]))
            {
                if (side.Kind == SideKind.Arc && !(side.Radius + side.Away * _far[i] > 0))
                    return false;
                if (side.Kind == SideKind.Free)
                    CheckNoFold(side, _far[i]);
            }
            return true;
        }
        catch (RuledFailure)
        {
            return false;
        }
    }

    /// <summary>
    /// The record of wire <paramref name="i"/>'s ruled solid (decision 2930), in terms of <paramref name="wire"/>, the
    /// profile's own wire it was made from, and <paramref name="profile"/>: each edge made its side and its far edge and
    /// became its near edge, each vertex made its corner's edge and its far vertex and became its near vertex, and the
    /// profile, for the outer wire, became the near cap and made the far one. Null if the local wire's edges and vertices
    /// can't be matched to the profile's one for one, so no record answers rather than a wrong one.
    /// </summary>
    public ModelHistory? RuledRecord(int i, RuledPieces pieces, Wire wire, Face profile)
    {
        var (local, given) = (_wires[i].OrderedEdges().ValueOrFailure().ToList(), wire.OrderedEdges().ValueOrFailure().ToList());
        if (local.Count != given.Count)
            return null;
        var match = new Dictionary<Shape, Shape>(ShapeComparer.Same);
        var near = 1e-7 * Math.Max(1, _perimeters[i]);
        for (int k = 0; k < local.Count; k++)
        {
            if (_plane.FromLocalCoordinates(local[k].PositionAt(0.5)).DistanceTo(given[k].PositionAt(0.5)) > near)
                return null;
            match[local[k]] = given[k];
        }
        var vertices = wire.Vertices();
        foreach (var vertex in _wires[i].Vertices())
        {
            var at = _plane.FromLocalCoordinates(vertex.Point);
            var found = vertices.Where(v => v.Point.DistanceTo(at) <= near).ToList();
            if (found.Count != 1)
                return null;
            match[vertex] = found[0];
        }
        Dictionary<Shape, List<Shape>>? Given(Dictionary<Shape, List<Shape>> map)
        {
            var result = new Dictionary<Shape, List<Shape>>(ShapeComparer.Same);
            foreach (var (from, to) in map)
            {
                if (!match.TryGetValue(from, out var mine))
                    return null;
                result[mine] = to;
            }
            return result;
        }
        if (Given(pieces.Modified) is not { } modified || Given(pieces.Generated) is not { } generated)
            return null;
        // The pieces are made here, all of them, and named where they stand for the wire's: the rest is gone
        var record = ModelHistory.FromAlgorithm(s => modified.TryGetValue(s, out var m) ? m : [],
                                                s => generated.TryGetValue(s, out var g) ? g : [], _ => true, [wire], pieces.Solid);
        if (i == 0)
            record = record.WithModified(profile, pieces.NearCap).AddGenerated(profile, pieces.FarCap);
        return record.WithInputs([profile], []);
    }

    /// <summary>
    /// Whether <paramref name="drafted"/>, the profile's prism with its sides drafted, is the taper, judged by its far end
    /// against the outline worked out by hand: null if it is, otherwise why not. Every wire must be one of lines and arcs
    /// (<see cref="MitredOutline"/>), as every drafted one is; where one isn't, the volume decides.
    /// </summary>
    /// <remarks>
    /// The draft puts each side on the surface its edge of the profile makes at the taper's angle (a plane or a cone), so a
    /// valid solid with the profile at one end and, at the other, one planar face of the far end's area whose vertices are
    /// the outline's corners and joins there, one each, and no other faces, is bounded by those surfaces between those two
    /// ends: the taper. This costs no volume, which for a drafted cone is several times the draft's own cost.
    /// </remarks>
    public string? FarEndWrong(Shape drafted)
    {
        if (_mitred.Any(m => m is null))
            return VolumeWrong(drafted);
        var sides = _mitred.Sum(m => m!.SideCount);
        var faces = drafted.Faces();
        if (faces.Count != sides + 2)
            return $"it has {faces.Count} faces where the taper has {sides + 2}";
        var far = _direction.Dot(_plane.ZDirection) > 0 ? _height : -_height;
        var size = Math.Max(1, _perimeters.Max() + _height);
        var near = 1e-7 * size;
        Face? cap = null;
        List<Point3D> corners = [];
        foreach (var face in faces)
        {
            if (face.GeometryKind != GeometryKind.Plane)
                continue;
            var points = face.Vertices().Select(v => _plane.ToLocalCoordinates(v.Center())).ToList();
            if (points.All(p => Math.Abs(p.Z - far) <= near))
                (cap, corners) = (face, points);
        }
        if (cap is not { } top)
            return "it has no face at its far end";
        double expected = 0;
        int count = 0;
        for (int i = 0; i < _wires.Count; i++)
        {
            var (points, area) = _mitred[i]!.At(_far[i]);
            expected += i == 0 ? area : -area;
            count += points.Count;
            foreach (var (x, y) in points)
                if (!corners.Any(c => Math.Abs(c.X - x) <= near && Math.Abs(c.Y - y) <= near))
                    return string.Create(CultureInfo.InvariantCulture, $"its far end has no corner at ({x:G6}, {y:G6}), where the taper has one");
        }
        if (corners.Count != count)
            return $"its far end has {corners.Count} corners where the taper has {count}";
        var made = top.Area;
        if (Math.Abs(made - expected) <= 1e-9 * Math.Abs(expected) + _perimeters.Sum() * Constants.Tolerance / 100)
            return null;
        var (faceArea, wanted) = Apart(made, expected);
        return $"its far end's area is {faceArea}, where the taper's is {wanted}";
    }

    // Why a drafted solid isn't the taper by its volume, or null
    private string? VolumeWrong(Shape drafted)
    {
        double expected = 0, tolerance = 0;
        for (int i = 0; i < _wires.Count; i++)
        {
            var (volume, allowed) = Expected(i);
            expected += i == 0 ? volume : -volume;
            tolerance += allowed;
        }
        var made = drafted.Volume;
        if (Math.Abs(made - expected) <= tolerance)
            return null;
        var (holds, wanted) = Apart(made, expected);
        return $"it holds {holds}, where the taper holds {wanted}";
    }

    /// <summary>
    /// The failure for <paramref name="made"/>, a solid that couldn't be confirmed as the taper (<paramref name="verdict"/>,
    /// "came out wrong" or "couldn't be confirmed"): <see cref="ModelingDiagnostics.TaperInexact"/>, carrying it (decision
    /// 1860), <paramref name="volume"/> and <paramref name="expected"/> as its values, and <paramref name="wire"/> where those
    /// are one wire's loft's rather than the carried solid's (decision 2935). <paramref name="what"/> names what the figures
    /// are: "its solid" where they're the whole profile's, otherwise the piece, so they're never read as the profile's when
    /// they aren't. <paramref name="after"/> follows it: why the whole solid couldn't be made, with its own code. Where
    /// the refused loft's sides were measured, <paramref name="measured"/> gives their largest and mean distances as the
    /// values <c>largest</c> and <c>mean</c>.
    /// </summary>
    public ModelingException Inexact(Shape made, Deviation? measured, string verdict, string what, double volume, double expected, int? wire,
                                     string how, IEnumerable<Diagnostic>? after = null)
    {
        var (holds, wanted) = Apart(volume, expected);
        var whose = what == "its solid" ? "the profile's sides" : "its sides";
        var message = $"The tapered extrusion of {Number(_taper)}° over {Number(Length)} {verdict}: {what} holds {holds}, "
                      + $"where {whose} carried along the taper hold {wanted}. {how}";
        var error = Diagnostic.Error(ModelingDiagnostics.TaperInexact, message)
                              .WithValue(VolumeValue, volume)
                              .WithValue(ExpectedValue, expected);
        if (wire is { } w)
            error = error.WithValue(WireValue, w);
        if (_face is { } f)
            error = error.WithValue(FaceValue, f);
        // How far the refused loft's sides were measured to stray, where they were
        if (measured is { } m)
            error = error.WithValue(LargestValue, m.Largest).WithValue(MeanValue, m.Mean);
        error = error.WithShapes([made]);
        var failure = Failures.Failed([error, .. after ?? []]);
        failure.Invalid = made;
        return failure;
    }

    /// <summary>
    /// The warning for a taper built whose sides stray beyond the tolerance from the taper's, within the limit
    /// (<see cref="ModelingDiagnostics.TaperApproximate"/>): the largest distance, in the solid of wire <paramref name="wire"/>
    /// (its loft, or its sides ruled), that solid's mean, its volume's relative error and the limit, as its values and in
    /// its words (decision 2934). <paramref name="how"/> says truly how that wire was built, and why it was lofted.
    /// </summary>
    public Diagnostic Approximate(Shape made, int wire, Deviation deviation, double volumeError, double limit, string how, bool ruled)
    {
        var noun = ruled ? "ruled solid" : "loft";
        var which = _wires.Count == 1 ? $"its {noun}" : wire == 0 ? $"the {noun} of its outer outline"
                    : _wires.Count == 2 ? $"the {noun} of its hole" : $"the {noun} of hole {wire} of its {_wires.Count - 1}";
        // Whose volume the figure is: a hole's loft's error isn't the profile's solid's (the D's hole's loft held 0.0046%
        // less than its taper's, the letter 0.0054% more), so it's named as the hole's
        var whose = _wires.Count == 1 ? $"The {noun}" : wire == 0 ? $"The outer outline's {noun}"
                    : _wires.Count == 2 ? $"The hole's {noun}" : $"Hole {wire}'s {noun}";
        var approaches = ruled ? "" : ", and a loft only approaches the taper's sides";
        var message = $"The tapered extrusion of {Number(_taper)}° over {Number(Length)} is approximate: {which} strays from the taper's sides by "
                      + $"up to {Distance(deviation)}, within the limit of {Millimetres(limit)} (ModelExtrudeOptions.MaxTaperDeviation). {whose} holds "
                      + $"{Percent(volumeError)} its taper's volume. {char.ToUpperInvariant(how[0])}{how[1..]}{approaches}; a straight extrusion is exact.";
        var warning = Diagnostic.Warning(ModelingDiagnostics.TaperApproximate, message)
                                .WithValue(LargestValue, deviation.Largest)
                                .WithValue(MeanValue, deviation.Mean)
                                .WithValue(ToleranceValue, Constants.Tolerance)
                                .WithValue(LimitValue, limit)
                                .WithValue(VolumeErrorValue, volumeError)
                                .WithValue(WireValue, wire);
        return (_face is { } f ? warning.WithValue(FaceValue, f) : warning).WithShapes([made]);
    }

    /// <summary>
    /// How far a loft strays, in words: the largest distance in millimetres, its ratio to the tolerance, the mean, and how
    /// far along.
    /// </summary>
    public string Distance(Deviation deviation) => string.Create(CultureInfo.InvariantCulture,
        $"{Millimetres(deviation.Largest)}, {deviation.Largest / Constants.Tolerance:N0} times Kerf.Modeling's tolerance of {Millimetres(Constants.Tolerance)} "
        + $"({Millimetres(deviation.Mean)} on average, the furthest {Number(deviation.Along * Length)} along)");

    /// <summary>A distance in millimetres, to three significant figures.</summary>
    public static string Millimetres(double value) => value.ToString("G3", CultureInfo.InvariantCulture) + " mm";

    /// <summary>
    /// A relative error in words: "0.0512% more than" or "1.02% less than"; unsigned, the percentage alone.
    /// </summary>
    public static string Percent(double error, bool signed = true)
    {
        var size = (Math.Abs(error) * 100).ToString("G3", CultureInfo.InvariantCulture) + "%";
        return !signed ? size : error >= 0 ? $"{size} more than" : $"{size} less than";
    }

    /// <summary>
    /// About the area of wire <paramref name="i"/>'s sides as the volume sees it, the length times its mean perimeter: an
    /// outline moved out by d grows by about 2π·d, so over the length by π times the far end's offset (more than a wire
    /// drawn in has, which is what a guard wants).
    /// </summary>
    public double SideArea(int i) => _height * (_perimeters[i] + Math.PI * Math.Abs(_far[i]));

    /// <summary>The name of the values for which wire of the profile (0 the outer, then its holes) a diagnostic's figures are.</summary>
    public const string WireValue = "wire";

    /// <summary>The name of the value for which of the faces an <c>Extrude</c> was given (0-based, in order) a diagnostic concerns.</summary>
    public const string FaceValue = "face";

    /// <summary>The name of <see cref="ModelingDiagnostics.TaperApproximate"/>'s value for its sides' largest distance from the taper's.</summary>
    public const string LargestValue = "largest";

    /// <summary>The name of <see cref="ModelingDiagnostics.TaperApproximate"/>'s value for their mean distance from the taper's.</summary>
    public const string MeanValue = "mean";

    /// <summary>The name of <see cref="ModelingDiagnostics.TaperApproximate"/>'s value for the tolerance they're judged by.</summary>
    public const string ToleranceValue = "tolerance";

    /// <summary>The name of <see cref="ModelingDiagnostics.TaperApproximate"/>'s value for the deviation limit it was built within.</summary>
    public const string LimitValue = "limit";

    /// <summary>The name of <see cref="ModelingDiagnostics.TaperApproximate"/>'s value for the loft's volume's relative error.</summary>
    public const string VolumeErrorValue = "volume-error";

    /// <summary>The name of <see cref="ModelingDiagnostics.TaperInexact"/>'s value for the volume of the solid it carries.</summary>
    public const string VolumeValue = "volume";

    /// <summary>The name of <see cref="ModelingDiagnostics.TaperInexact"/>'s value for the volume its taper holds.</summary>
    public const string ExpectedValue = "expected";

    /// <summary><paramref name="a"/> to as many digits as show it isn't <paramref name="b"/> (six at least).</summary>
    public static string Figure(double a, double b) => Apart(a, b).A;

    // Simpson's rule on the offset's areas over the length, in the given number of pieces (even, dividing 16)
    private double Simpson(int i, int pieces)
    {
        var step = MostPieces / pieces;
        double sum = 0;
        for (int k = 0; k <= pieces; k++)
        {
            var sample = At(i, k * step);
            if (sample.Outcome != Outcome.Same)
                throw Failure(i, (double)k / pieces, sample);
            sum += (k == 0 || k == pieces ? 1 : k % 2 == 1 ? 4 : 2) * sample.Area;
        }
        return _height / (3 * pieces) * sum;
    }

    /// <summary>
    /// The furthest from its distance of the kernel's offsets this outline was measured against that were near it, not exact
    /// (<c>offset.approximated</c>: a polyline stood in for a bend tighter than the offset), or null if none was: the taper
    /// says so once, as its checks were made against them.
    /// </summary>
    public Diagnostic? ApproximateOffset { get; private set; }

    private void KeepApproximate(Diagnostic warning)
    {
        static double Largest(Diagnostic d) => d.Values.FirstOrDefault(v => v.Name == "largest").Value;
        if (ApproximateOffset is not { } kept || Largest(warning) > Largest(kept))
            ApproximateOffset = warning;
    }

    // Wire i offset as far as the taper moves it the given sixteenths of the way along, kept
    private Sample At(int i, int sixteenths)
    {
        if (!_samples.TryGetValue((i, sixteenths), out var sample))
        {
            sample = Offset(i, sixteenths / (double)MostPieces);
            _samples[(i, sixteenths)] = sample;
        }
        return sample;
    }

    private Sample Offset(int i, double fraction)
    {
        var wire = _wires[i];
        if (fraction == 0)
            return new(Outcome.Same, wire, _areas[i], "", null);
        var distance = _far[i] * fraction;
        try
        {
            // Its shape is its corners: the kernel cuts an offset curve where it likes (a B-spline's at its knots), but
            // while the outline keeps its shape, each corner stays one and none is added
            var offset = (Wire)OneD.Offset2D(wire, distance, JoinKind.Intersection, global::Kerf.Modeling.Side.Both, true, null, false, KeepApproximate).AsShape();
            // (a wire worked out by hand has been judged already, and its corners aren't counted)
            var corners = _mitred[i] is null ? Corners(offset).Count : _corners[i];
            if (corners != _corners[i])
                return new(Outcome.Changed, offset, double.NaN, $"has {corners} corners where the profile's has {_corners[i]}", null);
            return new(Outcome.Same, offset, FaceExtensions.MakeFromWires(offset, null, null).Area, "", null);
        }
        catch (ModelingException e)
        {
            // Nothing left is the outline closing up only if it can: drawn in by d, any region keeps at least A − P·d of
            // its area, so short of A / P it can't, and the kernel failed (as it does for a peanut's outline drawn in)
            // And only an outline drawn in can split: moved out, it grows
            if (OneD.PiecesOf(e) is { } pieces && distance < 0 && (pieces.Count > 0 || -distance >= _areas[i] / _perimeters[i]))
                return new(Outcome.Changed, null, double.NaN, pieces.Count == 0 ? "closes up" : $"splits into {pieces.Count} pieces", e);
            return new(Outcome.Failed, null, double.NaN, "", e);
        }
    }

    // How far along wire i first changes shape (or can't be offset), as a fraction of the length, and what it is there.
    // The far end has changed; every second sixteenth of the way (an eighth) is tried first, nearest the profile first, so the
    // first change is found even where a later offset would look the same again, then the step between the last the same
    // and the first not is halved
    private (double Fraction, Sample Sample) FirstChange(int i)
    {
        double same = 0;
        double changed = 1;
        var at = At(i, MostPieces);
        for (int k = 2; k < MostPieces; k += 2)
        {
            var sample = At(i, k);
            if (sample.Outcome != Outcome.Same)
            {
                (changed, at) = (k / (double)MostPieces, sample);
                break;
            }
            same = k / (double)MostPieces;
        }
        // To a millionth of the length, or of 1 if shorter: the offsets of tiny steps are the kernel's to judge
        var resolution = 1e-6 * Math.Max(1, Length) / Length;
        while (changed - same > resolution)
        {
            var middle = (same + changed) / 2;
            var sample = Offset(i, middle);
            if (sample.Outcome == Outcome.Same)
                same = middle;
            else
                (changed, at) = (middle, sample);
        }
        return (changed, at);
    }

    // The failure for a corner whose sides, carried on past their ends to meet (decision 2936, rule C), curve away from each
    // other and stop meeting `fraction` of the way along: named by its point on the profile and the face
    private ModelingException Unmet(int i, double fraction, (double X, double Y) corner)
    {
        var along = fraction * Length;
        var at = _plane.FromLocalCoordinates(new Point3D(corner.X, corner.Y, 0));
        var which = _wires.Count == 1 ? "outline" : i == 0 ? "outer outline"
                    : _wires.Count == 2 ? "hole" : $"hole {i} of {_wires.Count - 1}";
        var whose = _face is { } f ? $"face {f}'s" : "the profile's";
        var message = $"The tapered extrusion of {Number(_taper)}° over {Number(Length)} can't be built: at the corner at "
                      + $"({Number(at.X)}, {Number(at.Y)}, {Number(at.Z)}) of {whose} {which}, the taper opens the corner out, so each "
                      + "side is carried on past its end to meet the other (a line along itself, an arc round its circle, a free-form "
                      + $"curve round its end's circle of curvature), and the two curve away from each other: {Number(along)} along, "
                      + $"moved by {Number(Math.Abs(_far[i] * fraction))}, they no longer meet, so the taper has no sharp corner there. "
                      + "A shorter extrusion or a smaller taper keeps it; with rounded corners (ExtrudeOptions.TaperCorners = TaperCorners.Rounded), "
                      + "the true offset, the corner is rounded about its vertex as it opens and may be tapered.";
        var error = Diagnostic.Error(ModelingDiagnostics.TaperCornerGap, message)
                              .WithValue(DiagnosticValue.Bound, along)
                              .WithShapes([(Shape)_profile]);
        if (_face is { } index)
            error = error.WithValue(FaceValue, index);
        return Failures.Failed([error]);
    }

    // The failure for a corner whose crossing Kerf couldn't solve though its sides' offsets still meet there: not a change
    // of the taper's shape, so no bound, and said as Kerf's failure
    private ModelingException Unsolved(int i, double fraction, (double X, double Y) corner)
    {
        var at = _plane.FromLocalCoordinates(new Point3D(corner.X, corner.Y, 0));
        var which = _wires.Count == 1 ? "outline" : i == 0 ? "outer outline"
                    : _wires.Count == 2 ? "hole" : $"hole {i} of {_wires.Count - 1}";
        var whose = _face is { } f ? $"face {f}'s" : "the profile's";
        var message = $"The tapered extrusion of {Number(_taper)}° over {Number(Length)} can't be built: Kerf couldn't follow the outline at "
                      + $"the corner at ({Number(at.X)}, {Number(at.Y)}, {Number(at.Z)}) of {whose} {which}, {Number(fraction * Length)} along: "
                      + "the crossing of its two sides' offsets couldn't be solved, though they still meet there. This is Kerf's failure, not a "
                      + "change in the taper's shape; a straight extrusion needs no offset.";
        var error = Diagnostic.Error(ModelingDiagnostics.TaperNotOffset, message).WithShapes([(Shape)_profile]);
        if (_face is { } index)
            error = error.WithValue(FaceValue, index);
        return Failures.Failed([error]);
    }

    // The failure for a wire with a free-form edge whose curve stops at a point, where it couldn't be moved along
    private ModelingException Stalled(int i)
    {
        var which = _wires.Count == 1 ? "The profile's outline" : i == 0 ? "The profile's outer outline"
                    : _wires.Count == 2 ? "The profile's hole" : $"Hole {i} of the profile's {_wires.Count - 1}";
        var message = $"The tapered extrusion of {Number(_taper)}° over {Number(Length)} can't be built: {which} has a free-form edge whose curve "
                      + "stops at a point, its speed falling to nothing (as a Bézier's does where a control point sits on its end), and the "
                      + "kernel can't offset it there, as the taper needs. Drawn without the doubled control point it can be tapered; a straight "
                      + "extrusion needs no offset.";
        return Failures.Failed([Diagnostic.Error(ModelingDiagnostics.TaperNotOffset, message).WithShapes([(Shape)_profile])]);
    }

    private ModelingException Failure(int i, double fraction, Sample sample)
    {
        var along = fraction * Length;
        var moved = Math.Abs(_far[i] * fraction);
        var which = _wires.Count == 1 ? "The profile's outline" : i == 0 ? "The profile's outer outline"
                    : _wires.Count == 2 ? "The profile's hole" : $"Hole {i} of the profile's {_wires.Count - 1}";
        var way = _far[i] < 0 ? "in" : "out";
        if (sample.Outcome == Outcome.Changed)
        {
            var message = $"The tapered extrusion of {Number(_taper)}° over {Number(Length)} can't be built: {which}, moved {way} by the taper, "
                          + $"changes shape {Number(along)} along, where moved {way} by {Number(moved)} it {sample.Why}. Past that the sides "
                          + "carried straight on would cross each other. A shorter extrusion, or a smaller taper, keeps its shape.";
            var error = Diagnostic.Error(ModelingDiagnostics.TaperChangesShape, message)
                                  .WithValue(DiagnosticValue.Bound, along)
                                  .WithShapes([(Shape)_profile]);
            return Failures.Failed([error], sample.Failure);
        }
        // A curve that stops at an end has a direction there (decision 3676), and one is offset where the kernel can; where it
        // can't, that is why, and what helps
        if (_wires[i].Edges().Any(StoppedTangent.StopsAtAnEnd))
            return Stalled(i);
        // Tried at the far end first, then nearer, down to a millionth of the length: where it fails all the way, say so
        var nearer = fraction < 1 ? $", nor by {Number(moved)}, {Number(along)} along" : "";
        var notOffset = $"The tapered extrusion of {Number(_taper)}° over {Number(Length)} can't be built: {which} can't be offset in its plane "
                        + $"by {Number(Math.Abs(_far[i]))}, as the taper needs at the far end{nearer}: the kernel's offset of it failed. Kerf "
                        + "tapers a profile by offsetting its outline; a straight extrusion needs no offset.";
        var kernel = sample.Failure is { } failure ? failure.Diagnostics : [];
        return Failures.Failed([Diagnostic.Error(ModelingDiagnostics.TaperNotOffset, notOffset).WithShapes([(Shape)_profile]), .. kernel], sample.Failure);
    }

    // The wire's corners, in order: where one side meets the next at an angle, not smoothly, and whether both are straight
    // (then the offset's area stays a quadratic in the distance; a smooth join is no corner)
    private static List<(Point3D At, bool Straight)> Corners(Wire wire)
    {
        var corners = new List<(Point3D, bool)>();
        var edges = wire.OrderedEdges().ValueOrFailure().ToList();
        for (int k = 0; k < edges.Count; k++)
        {
            var (a, b) = (edges[k], edges[(k + 1) % edges.Count]);
            // Each at the end they share, whichever way round the wire holds them: smooth if their tangents are parallel
            // (one edge alone closes on itself, its end meeting its start)
            var (atA, atB) = (1.0, 0.0);
            var nearest = edges.Count == 1 ? 0 : double.PositiveInfinity;
            foreach (var u in new[] { 0.0, 1.0 })
                foreach (var v in new[] { 0.0, 1.0 })
                {
                    var gap = (a.PositionAt(u) - b.PositionAt(v)).Magnitude;
                    if (gap < nearest && edges.Count > 1)
                        (nearest, atA, atB) = (gap, u, v);
                }
            if (a.TangentAt(atA).Normalized().Cross(b.TangentAt(atB).Normalized()).Magnitude > SmoothJoin)
                corners.Add((a.PositionAt(atA), a.GeometryKind == GeometryKind.Line && b.GeometryKind == GeometryKind.Line));
        }
        return corners;
    }

    // The sine of the angle under which two sides meet smoothly: a font's curves join within it
    private const double SmoothJoin = 1e-6;

    internal static string Number(double value) => value.ToString("G6", CultureInfo.InvariantCulture);

    // Two figures that differ, each to six significant digits, or to as many more as show that they differ (the review of
    // 28e131b86 found "holds 198.25, where … hold 198.25")
    private static (string A, string B) Apart(double a, double b)
    {
        for (int digits = 6; digits < 17; digits++)
        {
            var (x, y) = (a.ToString("G" + digits, CultureInfo.InvariantCulture), b.ToString("G" + digits, CultureInfo.InvariantCulture));
            if (x != y)
                return (x, y);
        }
        return (a.ToString("R", CultureInfo.InvariantCulture), b.ToString("R", CultureInfo.InvariantCulture));
    }
}
