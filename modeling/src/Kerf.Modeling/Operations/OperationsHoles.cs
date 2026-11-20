using Kerf.Measurement;

namespace Kerf.Modeling;

// Holes cut into a part. The hole objects (Hole, CounterBoreHole, CounterSinkHole) are tools of a given depth, as
// build123d's are outside a builder; a hole right through a part needs the part, which build123d took from its builder
// and Kerf, having none, takes here. Each hole is checked before it is cut, so a hole that would come out other than
// asked (starting inside the part, missing it, swallowed by its counterbore, removing the whole part) is a failure, not
// a part returned as if it had been drilled.
public static partial class Operations
{
    /// <summary>
    /// <paramref name="part"/> with a hole of <paramref name="radius"/> at each of <paramref name="at"/>: down each
    /// location's −Z, to <paramref name="depth"/>, or right through the part if <paramref name="depth"/> is null.
    /// </summary>
    /// <remarks>
    /// <para>
    /// Each location is where a hole starts, on the part's surface or outside it, with its Z pointing out of the part
    /// (<c>face.LocationAt(point)</c> on a face of the part gives one). The hole cuts down the location's −Z; it may be at
    /// any angle to the face.
    /// </para>
    /// <para>
    /// <b>Through</b> (no depth) means through all of the part beyond the start along the hole's axis: on through any gap
    /// or cavity and the material past it, to the far side of the part. Nothing behind the start is cut, beyond a
    /// clearance of the hole's widest radius that clears a curved face round the start. A blind hole cuts the same way, to
    /// the depth (measured from the start, the counterbore or countersink included).
    /// </para>
    /// <para>
    /// The holes are cut by one <see cref="Part.Subtract(IEnumerable{Shape})"/>, so the result's
    /// <see cref="ModelShape.History"/> is that cut's: <see cref="Select.Last"/> gives the holes' walls and floors, and
    /// <see cref="Select.New"/> the edges where they meet the part.
    /// </para>
    /// </remarks>
    /// <param name="part">The part to drill.</param>
    /// <param name="at">Where each hole starts, its Z out of the part.</param>
    /// <param name="radius">The hole's radius.</param>
    /// <param name="depth">How deep each hole goes from its start; null for right through the part.</param>
    /// <returns>
    /// The drilled part, or the failure <see cref="ModelingDiagnostics.HoleFailed"/> saying which hole and why: a size
    /// that isn't a positive number, no locations, a hole starting inside the part or pointing into it, a hole that
    /// misses the part, or holes that remove all of it. A failure of the cut itself keeps the kernel's code.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="part"/> or <paramref name="at"/> is null.</exception>
    public static Result<Part> CutHole(Part part, IEnumerable<Location> at, double radius, double? depth = null)
    {
        ArgumentNullException.ThrowIfNull(part);
        ArgumentNullException.ThrowIfNull(at);
        var locations = at.ToList();
        return Failures.Try(() =>
        {
            Positive("radius", radius);
            Depth(depth);
            return Cut(part, locations, "hole", radius, depth, (length, clearance) => Shaft(radius, length, clearance), _ => null);
        });
    }

    /// <summary>
    /// <paramref name="part"/> with a counterbored hole at each of <paramref name="at"/>: a hole of
    /// <paramref name="radius"/> down each location's −Z, to <paramref name="depth"/> or right through the part if it
    /// is null, under a counterbore of <paramref name="counterBoreRadius"/> and <paramref name="counterBoreDepth"/>.
    /// </summary>
    /// <remarks>Where the holes start, what through means and what the result records are as for
    /// <see cref="CutHole"/>.</remarks>
    /// <returns>
    /// The drilled part, or the failure <see cref="ModelingDiagnostics.HoleFailed"/>, as for <see cref="CutHole"/>; and
    /// also for a counterbore no wider than the hole, or as deep as the hole (or, through, as the part reaches).
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="part"/> or <paramref name="at"/> is null.</exception>
    public static Result<Part> CutCounterBoreHole(Part part, IEnumerable<Location> at, double radius, double counterBoreRadius,
                                                  double counterBoreDepth, double? depth = null)
    {
        ArgumentNullException.ThrowIfNull(part);
        ArgumentNullException.ThrowIfNull(at);
        var locations = at.ToList();
        return Failures.Try(() =>
        {
            Positive("radius", radius);
            Positive("counterbore's radius", counterBoreRadius);
            Positive("counterbore's depth", counterBoreDepth);
            Depth(depth);
            if (counterBoreRadius <= radius)
                throw Refused($"The counterbore must be wider than the hole: its radius is {N(counterBoreRadius)} and the hole's {N(radius)}. " +
                              "Give a larger counterbore radius, or cut a plain hole.");
            if (depth is { } d && counterBoreDepth >= d)
                throw Refused($"The hole must be deeper than its counterbore: it is {N(d)} deep and the counterbore {N(counterBoreDepth)}. " +
                              "Give a deeper hole or a shallower counterbore.");
            return Cut(part, locations, "counterbored hole", counterBoreRadius, depth, (length, clearance) =>
                Shaft(radius, length, clearance).Fuse(Shaft(counterBoreRadius, counterBoreDepth, clearance)),
                reach => counterBoreDepth >= reach
                    ? $"its counterbore, {N(counterBoreDepth)} deep, goes as deep as the part reaches ({N(reach)}), so it would be the whole hole. " +
                      "Give a shallower counterbore."
                    : null);
        });
    }

    /// <summary>
    /// <paramref name="part"/> with a countersunk hole at each of <paramref name="at"/>: a hole of
    /// <paramref name="radius"/> down each location's −Z, to <paramref name="depth"/> or right through the part if it
    /// is null, under a countersink of <paramref name="counterSinkRadius"/> at the start and an included angle of
    /// <paramref name="counterSinkAngle"/> degrees.
    /// </summary>
    /// <remarks>Where the holes start, what through means and what the result records are as for
    /// <see cref="CutHole"/>. The countersink is a whole cone, to its tip, as <see cref="CounterSinkHole"/>'s is.</remarks>
    /// <returns>
    /// The drilled part, or the failure <see cref="ModelingDiagnostics.HoleFailed"/>, as for <see cref="CutHole"/>; and
    /// also for a countersink no wider than the hole, an angle not between 0 and 180, or a blind hole shallower than the
    /// countersink's cone, whose tip would poke out below its floor.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="part"/> or <paramref name="at"/> is null.</exception>
    public static Result<Part> CutCounterSinkHole(Part part, IEnumerable<Location> at, double radius, double counterSinkRadius,
                                                  double? depth = null, double counterSinkAngle = 82)
    {
        ArgumentNullException.ThrowIfNull(part);
        ArgumentNullException.ThrowIfNull(at);
        var locations = at.ToList();
        return Failures.Try(() =>
        {
            Positive("radius", radius);
            Positive("countersink's radius", counterSinkRadius);
            Depth(depth);
            if (!(counterSinkAngle > 0 && counterSinkAngle < 180))
                throw Refused($"The countersink's angle must be more than 0° and less than 180°; it is {N(counterSinkAngle)}°.");
            if (counterSinkRadius <= radius)
                throw Refused($"The countersink must be wider than the hole: its radius is {N(counterSinkRadius)} and the hole's {N(radius)}. " +
                              "Give a larger countersink radius, or cut a plain hole.");
            var cone = counterSinkRadius / Math.Tan(counterSinkAngle / 2 * Constants.DegToRad);
            if (depth is { } d && d < cone)
                throw Refused($"The hole must be at least {N(cone)} deep, the depth of the countersink's cone to its tip, or the tip would poke out " +
                              $"below the hole's floor; it is {N(d)} deep. Give a deeper hole, or a smaller countersink.");
            return Cut(part, locations, "countersunk hole", counterSinkRadius, depth, (length, clearance) =>
            {
                var down = new Plane(new Point3D(0, 0, 0), zDir: new Vector3D(0, 0, -1));
                return Shaft(radius, length, clearance)
                    .Fuse(Solid.MakeCone(counterSinkRadius, 0.0, cone, down), Solid.MakeCylinder(counterSinkRadius, clearance));
            }, reach => (counterSinkRadius - radius) / Math.Tan(counterSinkAngle / 2 * Constants.DegToRad) is var flare && flare >= reach
                ? $"its countersink narrows to the hole's radius only {N(flare)} down, and the part reaches {N(reach)}, so the countersink " +
                  "would be the whole hole. Give a smaller countersink or a larger angle."
                : null);
        });
    }

    // A cylinder down the hole's axis (local −Z) from the clearance behind the start to the depth below it
    private static Shape Shaft(double radius, double depth, double clearance) =>
        Solid.MakeCylinder(radius, depth + clearance, new Plane(new Point3D(0, 0, clearance), zDir: new Vector3D(0, 0, -1)));

    // Each hole: where it starts and which way it goes checked, its length worked out (through: as far as the part
    // reaches along its axis, from its bounding box, so a hole that exits through a sloping far face still exits whole),
    // and the tool built at its location; then one cut of them all, so the result's history is that cut's
    private static Part Cut(Part part, List<Location> locations, string kind, double widest, double? depth,
                            Func<double, double, Shape> tool, Func<double, string?> tooDeep)
    {
        if (locations.Count == 0)
            throw Refused($"No locations were given for the {kind}: give one for each hole, where it starts, its Z out of the part.");
        if (part.IsEmpty || !(part.Volume > 0))
            throw Refused($"The part has no volume, so there is nothing to cut a {kind} into.");
        var shape = part.Shape;
        var bounds = shape.Bounds();
        Point3D[] corners = [.. from x in new[] { bounds.Min.X, bounds.Max.X } from y in new[] { bounds.Min.Y, bounds.Max.Y }
                                from z in new[] { bounds.Min.Z, bounds.Max.Z } select new Point3D(x, y, z)];
        var tools = new List<Shape>(locations.Count);
        for (var n = 0; n < locations.Count; n++)
        {
            var at = locations[n] ?? throw new ArgumentException($"Location {n + 1} of the {kind}s is null.", nameof(locations));
            var plane = new Plane(at);
            var (p, z) = (plane.Origin, plane.ZDir);
            var which = locations.Count > 1 ? $"{kind} {n + 1}" : kind;
            var where = $"The {which}, at ({N(p.X)}, {N(p.Y)}, {N(p.Z)}) and cutting towards ({N(-z.X)}, {N(-z.Y)}, {N(-z.Z)}),";

            // Just behind the start must be outside the part: a hole starts on the surface or in the air, its Z out of
            // the part. One inside would cut only from where it starts, half a hole presented as a whole one.
            var step = 0.01 * widest;
            var behind = new Point3D(p.X + step * z.X, p.Y + step * z.Y, p.Z + step * z.Z);
            if (shape.ClassifyPoint(behind, Constants.Tolerance) == Containment.In)
                throw Refused($"{where} starts inside the part, or its location's Z points into it. A hole starts on the part's surface, " +
                              "its Z pointing out of the part (a face's LocationAt gives one), and cuts down its -Z.");

            // Where the hole's axis meets the part's surface from its start on (the start itself when it is on the
            // surface): nothing beyond the start, and the hole would cut nothing, or only graze the part
            var axis = new Axis(p, new Vector3D(-z.X, -z.Y, -z.Z));
            var met = SurfaceIntersection.FindPoints(shape, axis, Constants.Tolerance)
                                         .Select(h => (h.Point.X - p.X) * -z.X + (h.Point.Y - p.Y) * -z.Y + (h.Point.Z - p.Z) * -z.Z)
                                         .Where(d => d > -Constants.Tolerance).ToList();
            if (!met.Any(d => d > Constants.Tolerance))
                throw Refused($"{where} misses the part: its axis meets none of the part ahead of it. Move it onto the face to drill, " +
                              "its Z pointing out of the part.");

            double length;
            if (depth is { } d)
            {
                // A blind hole that ends before it reaches the part would cut nothing
                if (met.Min() >= d)
                    throw Refused($"{where} doesn't reach the part: it is {N(d)} deep, and the part starts {N(met.Min())} along its axis. " +
                                  "Start it on the part's surface, or give a greater depth.");
                length = d;
            }
            else
            {
                if (tooDeep(met.Max()) is { } why)
                    throw Refused($"{where} can't go through the part: {why}");
                // As far as any of the part reaches along the axis, measured from the start (so a part far from the
                // origin loses nothing to rounding), and a little more, so the hole's end isn't on the part's far face
                var reach = corners.Max(c => (c.X - p.X) * -z.X + (c.Y - p.Y) * -z.Y + (c.Z - p.Z) * -z.Z);
                length = reach + Math.Max(0.05 * reach, widest);
            }

            tools.Add(tool(length, widest).Moved(at));
        }

        var cut = Failures.Get(part.Subtract(tools), () => kind);
        if (cut.IsEmpty || !(cut.Volume > 0))
            throw Refused($"The {kind}{(locations.Count > 1 ? "s" : "")} would remove the whole part, leaving nothing. Give a smaller radius.");
        return cut;
    }

    // Six figures, as a maker reads a size; and no minus sign on a zero
    private static string N(double value) => (value == 0 ? 0.0 : value).ToString("G6", System.Globalization.CultureInfo.InvariantCulture);

    private static ModelingException Refused(string message) => Failures.Expected(ModelingDiagnostics.HoleFailed, message);

    private static void Positive(string what, double value)
    {
        if (!(value > 0 && double.IsFinite(value)))
            throw Refused($"The {what} must be a positive number; it is {N(value)}.");
    }

    private static void Depth(double? depth)
    {
        if (depth is { } d && !(d > 0 && double.IsFinite(d)))
            throw Refused($"The depth must be a positive number, or null for a hole right through the part; it is {N(d)}.");
    }
}
