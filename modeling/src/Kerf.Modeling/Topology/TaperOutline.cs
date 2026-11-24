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
/// wire (a B-spline, an ellipse) is offset by the kernel, its curves exact (not fitted with B-splines), each offset made once
/// and kept by sixteenths of the length; a smooth closed curve's area is Steiner's A + P·d + π·d², confirmed by the far
/// end's offset, which its loft needs anyway.
/// </para>
/// </remarks>
internal sealed class TaperOutline
{
    // The pieces Simpson's rule may use at most, so the samples are kept by sixteenths of the length
    private const int MostPieces = 16;

    private readonly Face _profile;
    private readonly Plane _plane;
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
    private readonly bool[] _exact;         // lines and arcs only: the far end's outline needs no B-spline fitted
    private readonly double[] _perimeters;
    private readonly Dictionary<(int Wire, int Sixteenths), Sample> _samples = [];

    /// <summary>What an offset of one wire gave: the same shape, a changed one, or nothing, as the kernel failed.</summary>
    private enum Outcome { Same, Changed, Failed }

    private readonly record struct Sample(Outcome Outcome, Wire? Wire, double Area, string Why, ModelingException? Failure);

    /// <summary>The outline of <paramref name="profile"/> tapered as <c>Solid.ExtrudeTaper</c> takes its arguments.</summary>
    public TaperOutline(Face profile, Vector3D direction, double taper, bool flipInner)
    {
        _profile = profile;
        _plane = new Plane(profile);
        _direction = direction;
        _taper = taper;
        var wires = new List<Wire> { profile.OuterWire() };
        wires.AddRange(profile.InnerWires());
        _wires = [.. wires.Select(w => _plane.ToLocalCoords(w))];
        // The outer wire moves in for a positive taper, a hole the other way when flipped (out, for mould release)
        var offset = -direction.Magnitude * Math.Tan(taper * Constants.DegToRad);
        _far = [.. _wires.Select((_, i) => (i > 0 && flipInner ? -1 : 1) * offset)];
        _height = Math.Abs(direction.Dot(_plane.ZDir));
        _mitred = [.. _wires.Select(MitredOutline.Of)];
        var n = _wires.Count;
        (_corners, _areas, _quadratic, _exact, _perimeters) = (new int[n], new double[n], new bool[n], new bool[n], new double[n]);
        for (int i = 0; i < n; i++)
        {
            if (_mitred[i] is { } mitred)
            {
                (_areas[i], _perimeters[i], _quadratic[i], _exact[i]) = (mitred.Area, mitred.Perimeter, mitred.Quadratic, true);
                continue;
            }
            var corners = Corners(_wires[i]);
            _corners[i] = corners.Count;
            _quadratic[i] = corners.All(c => c.Straight);
            _areas[i] = Face.Make(_wires[i]).Area;
            _exact[i] = _wires[i].Edges().All(e => e.GeomType is GeomType.Line or GeomType.Circle);
            _perimeters[i] = _wires[i].Length;
        }
    }

    /// <summary>The wires of the profile: the outer one first, then its holes.</summary>
    public int Count => _wires.Count;

    /// <summary>Whether wire <paramref name="i"/> has a corner where a side that isn't straight meets another.</summary>
    public bool CurvedCorner(int i) => !_quadratic[i];

    /// <summary>The length of the extrusion.</summary>
    public double Length => _direction.Magnitude;

    /// <summary>
    /// Nothing, if every wire offset to the far end keeps its shape; otherwise the failure that says where along it first
    /// changes (<see cref="ModelingDiagnostics.TaperChangesShape"/>, with the length as its <see cref="DiagnosticValue.Bound"/>),
    /// or that the kernel couldn't offset it (<see cref="ModelingDiagnostics.TaperNotOffset"/>).
    /// </summary>
    public ModelingException? ShapeFailure()
    {
        ModelingException? first = null;
        double firstAt = double.PositiveInfinity;
        for (int i = 0; i < _wires.Count; i++)
        {
            double fraction;
            Sample sample;
            if (_mitred[i] is { } mitred)
            {
                // Worked out exactly, with no offset made
                if (mitred.FirstChange(_far[i]) is not { } change)
                    continue;
                (fraction, sample) = (change.Distance / _far[i], new(Outcome.Changed, null, double.NaN, change.Why, null));
            }
            else if (At(i, MostPieces).Outcome == Outcome.Same)
                continue;
            else
                (fraction, sample) = FirstChange(i);
            if (fraction < firstAt)
                (firstAt, first) = (fraction, Failure(i, fraction, sample));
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
        return Wire.Make(_plane.FromLocalCoords(fitted).Edges()).Moved(new Location(_direction));
    }

    /// <summary>
    /// The volume the taper of wire <paramref name="i"/> holds, the integral of its offset's area along the length, and the
    /// most the solid built for it may differ by and still be taken as right.
    /// </summary>
    public (double Volume, double Tolerance) Expected(int i)
    {
        // Fitting B-splines to offset curves moves the far end's outline up to a tenth of the tolerance; elsewhere the
        // volume's own rounding, a part in 10⁹, with an allowance of the tolerance over the side's area for the kernel's
        // measure of curved faces
        var tolerance = _height * _perimeters[i] * (_exact[i] ? Constants.Tolerance / 100 : Constants.Tolerance / 10);
        if (_mitred[i] is { } mitred)
        {
            // The outline's exact areas along the length, integrated; where the rule's error can't be made tiny, it is added
            var (exact, error) = mitred.Volume(_far[i], _height);
            return (exact, tolerance + 1e-9 * Math.Abs(exact) + 10 * error);
        }
        if (_corners[i] == 0)
        {
            // A smooth closed curve, no corner at all: offset by d it holds A + P·d + π·d² while it keeps its shape (Steiner's
            // formula, its tangent turning once round). The far end's offset, which the loft needs anyway, confirms it: if its
            // area isn't that, the rule below decides
            var at = At(i, MostPieces);
            var far = _far[i];
            var steiner = _areas[i] + _perimeters[i] * far + Math.PI * far * far;
            if (at.Outcome == Outcome.Same
                && Math.Abs(at.Area - steiner) <= _perimeters[i] * Math.Abs(far) * Constants.Tolerance / 100 + 1e-9 * Math.Abs(steiner))
            {
                var exact = _height * (_areas[i] + _perimeters[i] * far / 2 + Math.PI * far * far / 3);
                return (exact, tolerance + 1e-9 * Math.Abs(exact));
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
        var far = _direction.Dot(_plane.ZDir) > 0 ? _height : -_height;
        var size = Math.Max(1, _perimeters.Max() + _height);
        var near = 1e-7 * size;
        Face? cap = null;
        List<Point3D> corners = [];
        foreach (var face in faces)
        {
            if (face.GeomType != GeomType.Plane)
                continue;
            var points = face.Vertices().Select(v => _plane.ToLocalCoords(v.Center())).ToList();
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
    /// The failure for <paramref name="made"/>, a solid whose volume <paramref name="volume"/> isn't the taper's
    /// <paramref name="expected"/>: <see cref="ModelingDiagnostics.TaperInexact"/>, carrying it (decision 1860).
    /// </summary>
    public ModelingException Inexact(Shape made, double volume, double expected, string how)
    {
        var (holds, wanted) = Apart(volume, expected);
        var message = $"The tapered extrusion of {Number(_taper)}° over {Number(Length)} came out wrong: its solid holds {holds}, "
                      + $"where the profile's sides carried along the taper hold {wanted}. {how}";
        var error = Diagnostic.Error(ModelingDiagnostics.TaperInexact, message).WithShapes([made]);
        return Failures.Wrong(made, error);
    }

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
            var offset = (Wire)wire.Offset2D(distance, kind: Kind.Intersection, asBSpline: false).AsShape();
            // (a wire worked out by hand has been judged already, and its corners aren't counted)
            var corners = _mitred[i] is null ? Corners(offset).Count : _corners[i];
            if (corners != _corners[i])
                return new(Outcome.Changed, offset, double.NaN, $"has {corners} corners where the profile's has {_corners[i]}", null);
            return new(Outcome.Same, offset, Face.Make(offset).Area, "", null);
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
        var edges = wire.OrderedEdges().ToList();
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
                corners.Add((a.PositionAt(atA), a.GeomType == GeomType.Line && b.GeomType == GeomType.Line));
        }
        return corners;
    }

    // The sine of the angle under which two sides meet smoothly: a font's curves join within it
    private const double SmoothJoin = 1e-6;

    private static string Number(double value) => value.ToString("G6", CultureInfo.InvariantCulture);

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
