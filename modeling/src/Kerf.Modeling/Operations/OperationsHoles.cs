using Kerf.Measurement;

namespace Kerf.Modeling;

// Holes cut into a part. The hole objects (Hole, CounterBoreHole, CounterSinkHole) are tools of a given depth, as
// build123d's are outside a builder; a hole right through a part needs the part, which build123d took from its builder
// and Kerf, having none, takes here. Each hole is checked before and after it is cut, so a hole that would come out other
// than asked (starting inside the part or in the air, pointing into it, removing nothing, its head with nothing to sit
// on) is a failure, and one that takes away or splits a solid says so, not a part returned as if it had been drilled.
//
// What a hole is (decision 9901): its location gives a start plane, through the location's origin and normal to its Z,
// and an axis down its -Z. Ahead of that plane the hole removes everything inside its outline, to its depth or through
// the part. Behind it, it removes only the piece of the part the start point sits on: the sliver of a tilted or curved
// start face between the plane and the surface, inside the outline. Nothing else behind the plane is touched.
public static partial class Operations
{
    /// <summary>
    /// <paramref name="part"/> with a hole of <paramref name="radius"/> at each of <paramref name="at"/>: down each
    /// location's −Z, to <paramref name="depth"/>, or right through the part if <paramref name="depth"/> is null.
    /// </summary>
    /// <remarks>
    /// <para>
    /// Each location is where a hole starts, on the part's surface, with its Z pointing out of the part
    /// (<c>face.LocationAt(point)</c> on a face of the part gives one). It gives the hole's <b>start plane</b>, through its
    /// origin and square to its Z, and the hole's axis, down its −Z; depths are measured from the start plane. The hole
    /// may be at any angle to the face short of lying along it.
    /// </para>
    /// <para>
    /// <b>Ahead of the start plane</b> the hole removes everything inside its outline, to its depth, or with no depth
    /// through all of the part along its axis: on through any gap or cavity and the material past it, to the far side.
    /// <b>Behind the start plane</b> it removes only the piece of the part the start point is on: the sliver of a tilted
    /// or curved start face that stands between the plane and the face inside the hole's outline. Nothing else behind the
    /// plane is cut: not an opposite wall across a slot, not a boss beside the hole. On a flat face square to the axis the
    /// cut starts cleanly at the face, under a boss beside it as other CAD programs cut. A start on an edge or at a corner
    /// cuts the half or the quarter of the hole that is there.
    /// </para>
    /// <para>
    /// A start in the air is refused unless the hole's outline at the start plane touches the part, as it does in the
    /// mouth of an existing hole, which can be enlarged or counterbored so.
    /// </para>
    /// <para>
    /// The holes are cut by one <see cref="Part.Subtract(IEnumerable{Shape})"/>, so the result's
    /// <see cref="ModelShape.History"/> is that cut's: <see cref="Select.Last"/> gives the holes' walls and floors, and
    /// <see cref="Select.New"/> the edges where they meet the part. If the holes take away a whole solid of the part, or
    /// split one, the result carries the warning <see cref="ModelingDiagnostics.HoleChangedSolids"/>.
    /// </para>
    /// </remarks>
    /// <param name="part">The part to drill.</param>
    /// <param name="at">Where each hole starts, its Z out of the part.</param>
    /// <param name="radius">The hole's radius.</param>
    /// <param name="depth">How deep each hole goes from its start plane; null for right through the part.</param>
    /// <returns>
    /// The drilled part, or the failure <see cref="ModelingDiagnostics.HoleFailed"/> saying which hole and why: a size
    /// that isn't a positive number, no locations, a hole starting inside the part or in the air off it, a Z lying along
    /// the face or pointing into the part, a hole that would remove nothing, or holes that remove all of the part. A
    /// failure of the cut itself keeps the kernel's code.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="part"/>, <paramref name="at"/> or one of its locations is null.</exception>
    public static Result<Part> CutHole(Part part, IEnumerable<Location> at, double radius, double? depth = null)
    {
        var locations = Arguments(part, at);
        return Failures.TryWarned(null, () =>
        {
            Positive("radius", radius);
            Depth(depth);
            return Cut(part, locations, "hole", radius, depth, (length, back) => Shaft(radius, length, back), null);
        });
    }

    /// <summary>
    /// <paramref name="part"/> with a counterbored hole at each of <paramref name="at"/>: a hole of
    /// <paramref name="radius"/> down each location's −Z, to <paramref name="depth"/> or right through the part if it
    /// is null, under a counterbore of <paramref name="counterBoreRadius"/> and <paramref name="counterBoreDepth"/>.
    /// </summary>
    /// <remarks>Where the holes start, what they remove and what the result records are as for <see cref="CutHole"/>,
    /// with the counterbore's radius as the hole's outline. The counterbore's floor must land on material: partly is
    /// enough (near an edge), but a counterbore as deep as the material at its start, or deeper, is refused.</remarks>
    /// <returns>
    /// The drilled part, or the failure <see cref="ModelingDiagnostics.HoleFailed"/>, as for <see cref="CutHole"/>; and
    /// also for a counterbore no wider than the hole, a blind hole no deeper than its counterbore, or a counterbore whose
    /// floor lands on no material.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="part"/>, <paramref name="at"/> or one of its locations is null.</exception>
    public static Result<Part> CutCounterBoreHole(Part part, IEnumerable<Location> at, double radius, double counterBoreRadius,
                                                  double counterBoreDepth, double? depth = null)
    {
        var locations = Arguments(part, at);
        return Failures.TryWarned(null, () =>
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
            return Cut(part, locations, "counterbored hole", counterBoreRadius, depth,
                       (length, back) => Shaft(radius, length, back).Fuse(Shaft(counterBoreRadius, counterBoreDepth, back)),
                       new HeadSeat("counterbore's floor", counterBoreDepth, [radius, counterBoreRadius],
                                    "Give a shallower counterbore, or start the hole where the material is thicker."));
        });
    }

    /// <summary>
    /// <paramref name="part"/> with a countersunk hole at each of <paramref name="at"/>: a hole of
    /// <paramref name="radius"/> down each location's −Z, to <paramref name="depth"/> or right through the part if it
    /// is null, under a countersink of <paramref name="counterSinkRadius"/> at the start plane and an included angle of
    /// <paramref name="counterSinkAngle"/> degrees (82 is usual for imperial screws, 90 for metric ones).
    /// </summary>
    /// <remarks>Where the holes start, what they remove and what the result records are as for <see cref="CutHole"/>,
    /// with the countersink's radius as the hole's outline. The countersink is a whole cone, to its tip, as
    /// <see cref="CounterSinkHole"/>'s is. The ring where it narrows to the hole must land on material: a countersink
    /// that goes right through the material at its start is refused.</remarks>
    /// <returns>
    /// The drilled part, or the failure <see cref="ModelingDiagnostics.HoleFailed"/>, as for <see cref="CutHole"/>; and
    /// also for a countersink no wider than the hole, an angle not between 0 and 180, a blind hole shallower than the
    /// countersink's cone, whose tip would poke out below its floor, or a countersink whose ring lands on no material.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="part"/>, <paramref name="at"/> or one of its locations is null.</exception>
    public static Result<Part> CutCounterSinkHole(Part part, IEnumerable<Location> at, double radius, double counterSinkRadius,
                                                  double counterSinkAngle, double? depth = null)
    {
        var locations = Arguments(part, at);
        return Failures.TryWarned(null, () =>
        {
            Positive("radius", radius);
            Positive("countersink's radius", counterSinkRadius);
            Depth(depth);
            if (!(counterSinkAngle > 0 && counterSinkAngle < 180))
                throw Refused($"The countersink's angle must be more than 0° and less than 180°; it is {N(counterSinkAngle)}°.");
            if (counterSinkRadius <= radius)
                throw Refused($"The countersink must be wider than the hole: its radius is {N(counterSinkRadius)} and the hole's {N(radius)}. " +
                              "Give a larger countersink radius, or cut a plain hole.");
            var slope = Math.Tan(counterSinkAngle / 2 * Constants.DegToRad);
            var cone = counterSinkRadius / slope;
            if (depth is { } d && d < cone)
                throw Refused($"The hole must be at least {N(cone)} deep, the depth of the countersink's cone to its tip, or the tip would poke out " +
                              $"below the hole's floor; it is {N(d)} deep. Give a deeper hole, or a smaller countersink.");
            var down = new Plane(new Point3D(0, 0, 0), zDir: new Vector3D(0, 0, -1));
            return Cut(part, locations, "countersunk hole", counterSinkRadius, depth,
                       (length, back) => back > 0
                           ? Shaft(radius, length, back).Fuse(Solid.MakeCone(counterSinkRadius, 0.0, cone, down), Shaft(counterSinkRadius, 0, back))
                           : Shaft(radius, length, 0).Fuse(Solid.MakeCone(counterSinkRadius, 0.0, cone, down)),
                       new HeadSeat("countersink's ring (where it narrows to the hole)", (counterSinkRadius - radius) / slope, [radius],
                                    "Give a smaller countersink or a larger angle, or start the hole where the material is thicker."));
        });
    }

    // The part and the locations, each checked for null: misuse, so an argument error, as for the rest of Operations
    private static List<Location> Arguments(Part part, IEnumerable<Location> at)
    {
        ArgumentNullException.ThrowIfNull(part);
        ArgumentNullException.ThrowIfNull(at);
        var locations = at.ToList();
        for (var n = 0; n < locations.Count; n++)
            if (locations[n] is null)
                throw new ArgumentNullException(nameof(at), $"Location {n + 1} of {locations.Count} is null.");
        return locations;
    }

    // A cylinder down the hole's axis (local −Z), from `back` behind the start plane to the depth ahead of it
    private static Shape Shaft(double radius, double depth, double back) =>
        Solid.MakeCylinder(radius, depth + back, new Plane(new Point3D(0, 0, back), zDir: new Vector3D(0, 0, -1)));

    // Where a counterbore's or countersink's head must meet material: the circles (radii about the axis) at a depth ahead
    // of the start plane, at least one of which must be an edge of the drilled part
    private sealed record HeadSeat(string What, double Depth, double[] Radii, string Advice);

    // One hole's start (its origin and axes) and how a message names it
    private sealed record Start(string Where, Point3D Origin, Vector3D Z, Vector3D X);

    private static Part Cut(Part part, List<Location> locations, string kind, double widest, double? depth,
                            Func<double, double, Shape> ahead, HeadSeat? head)
    {
        if (locations.Count == 0)
            throw Refused($"No locations were given for the {kind}: give one for each hole, where it starts, its Z out of the part.");
        if (part.IsEmpty || !(part.Volume > 0))
            throw Refused($"The part has no volume, so there is nothing to cut a {kind} into.");
        var shape = part.Shape;
        var bounds = shape.Bounds();
        Point3D[] corners = [.. from x in new[] { bounds.Min.X, bounds.Max.X } from y in new[] { bounds.Min.Y, bounds.Max.Y }
                                from z in new[] { bounds.Min.Z, bounds.Max.Z } select new Point3D(x, y, z)];
        var diagonal = bounds.Diagonal;
        var tolerance = Constants.Tolerance;
        var starts = new List<Start>(locations.Count);
        var tools = new List<Shape>(locations.Count);
        for (var n = 0; n < locations.Count; n++)
        {
            var at = locations[n];
            var plane = new Plane(at);
            var p = plane.Origin;
            var z = new Vector3D(plane.ZDir.X, plane.ZDir.Y, plane.ZDir.Z);
            var minus = new Vector3D(-z.X, -z.Y, -z.Z);
            var which = locations.Count > 1 ? $"{kind} {n + 1}" : kind;
            var where = $"The {which}, at ({N(p.X)}, {N(p.Y)}, {N(p.Z)}) and cutting towards ({N(-z.X)}, {N(-z.Y)}, {N(-z.Z)}),";
            starts.Add(new Start(where, p, z, new Vector3D(plane.XDir.X, plane.XDir.Y, plane.XDir.Z)));

            // How far the part reaches ahead of the start plane and behind it, from its bounding box, measured from the
            // start (so a part far from the origin loses nothing to rounding)
            var reachAhead = corners.Max(c => Along(c, p, minus));
            var reachBehind = corners.Max(c => Along(c, p, z));
            var margin = Math.Max(0.05 * Math.Max(reachAhead, reachBehind), widest);

            var onPart = shape.ClassifyPoint(p, tolerance);
            if (onPart == Containment.In)
                throw Refused($"{where} starts inside the part. A hole starts on the part's surface, its Z pointing out of the part " +
                              "(a face's LocationAt gives one), and cuts down its -Z.");
            if (onPart == Containment.On)
            {
                // Just behind the start, along +Z, must be air. The point tested is halfway from the start to where that line
                // next crosses the part's surface (or far off, if it never does), so no wall, however thin, can lie between
                // the start and it, whatever the part's scale: a fixed step could land past the far face of a thin wall
                switch (Beside(shape, p, z, diagonal, tolerance))
                {
                    case Containment.In:
                        throw Refused($"{where} has its Z pointing into the part: just behind its start is material. A hole's Z points out " +
                                      "of the part (a face's LocationAt gives one), and the hole cuts down its -Z; reverse the Z.");
                    case Containment.On:
                        // Along the face it starts on, or along a wall beside the start in a corner
                        throw Refused($"{where} has its Z lying along a face at its start, so it would cut a groove along the face, not " +
                                      "a hole into it. Give a Z that points out of the part (a face's LocationAt gives one), and start it clear " +
                                      "of any wall beside it.");
                }
            }
            else
            {
                // In the air: the hole's widest outline at the start plane must touch the part, as it does in the mouth of a
                // hole already there; off the part, it would start wherever the part happens to begin along its axis
                var disc = Face.Make(Wire.MakeCircle(widest, plane));
                var gap = shape.DistanceTo(disc);
                if (gap > tolerance)
                    throw Refused($"{where} starts in the air, {N(gap)} from the part: its outline at the start, radius {N(widest)}, " +
                                  "doesn't touch the part. Start it on the face to drill (a face's LocationAt gives a location there).");
            }

            var length = depth ?? Math.Max(reachAhead, 0) + margin;
            var tool = ahead(length, 0).Moved(at);

            // Behind the start plane, only the piece the start point is on: the part within the outline carried back as far
            // as the part reaches, in pieces, of which those the start is on are cut with the hole. On a flat face square to
            // the axis there's none; on a tilted or curved one, the sliver between the plane and the face
            var behind = new List<Shape>();
            var others = false;
            if (reachBehind > tolerance)
            {
                var back = Solid.MakeCylinder(widest, reachBehind + margin, plane);
                var pieces = Failures.Get(part.Common(back), () => $"the part behind the {which}'s start").Solids();
                foreach (var piece in pieces)
                {
                    if (piece.ClassifyPoint(p, tolerance) != Containment.Out)
                        behind.Add(piece);
                    else
                        others = true;
                }
                // From the air (an existing hole's mouth, say) the start is on no piece, so a piece touching the start
                // plane inside the outline can't be told from a boss beside the hole: refused, not guessed
                if (onPart == Containment.Out && others)
                {
                    var disc = Face.Make(Wire.MakeCircle(widest, plane));
                    if (pieces.Any(piece => piece.DistanceTo(disc) <= tolerance))
                        throw Refused($"{where} starts in the air, with some of the part behind its start plane touching its outline there, " +
                                      "which can't be told from the face to drill or something beside the hole. Start it on the face to drill.");
                }
            }
            // Where nothing behind the start but the start's own sliver (if any) lies inside the outline, the tool reaches
            // back past the part whole: it cuts just the sliver there, and starts clear of the face, so the rims where it
            // meets the part are new edges (Select.New), as for a hole cut by hand. Where something else stands behind (a
            // boss, a far wall), the tool starts at the plane, with the sliver pieces beside it
            if (!others)
                tools.Add(ahead(length, Math.Max(reachBehind, 0) + margin).Moved(at));
            else
            {
                tools.Add(tool);
                tools.AddRange(behind);
            }

            // A hole that would remove nothing: decided by what it removes, not by its axis, which may run through an
            // existing hole. Material just ahead of the start, along the axis, proves it removes some; else the cut of the
            // tool with the part is asked for, which a tiny hole in a huge part still has
            if (behind.Count == 0 && !(onPart == Containment.On && Beside(shape, p, minus, diagonal, tolerance) == Containment.In)
                && Failures.Get(part.Common(tool), () => $"the part the {which} would remove").Solids().Count == 0)
                throw Refused($"{where} would remove nothing: inside its outline{(depth is { } d ? $", to its depth of {N(d)}," : "")} ahead " +
                              "of its start there is none of the part. Move it onto the face to drill, its Z pointing out of the part.");
        }

        var cut = Failures.Get(part.Subtract(tools), () => kind);
        if (cut.IsEmpty || !(cut.Volume > 0))
            throw Refused($"The {kind}{(locations.Count > 1 ? "s" : "")} would remove the whole part, leaving nothing. Give a smaller radius.");

        if (head is not null)
            foreach (var start in starts)
                if (!Seated(cut.Shape, start, head, widest))
                    throw Refused($"{start.Where} has nowhere for its head to sit: its {head.What}, {N(head.Depth)} from its start, would land " +
                                  $"on no material, as {Thickness(shape, start, head, widest, diagonal, tolerance)}. {head.Advice}");

        SayChangedSolids(part, cut, kind, locations.Count);
        return cut;
    }

    // What lies just beside p along d: the point halfway from p to where that line next crosses the shape's surface, or
    // `far` along it if it never does. No surface lies between p and that point, so it is on the same side as p's
    // immediate neighbourhood along d, however thin the material there is
    private static Containment Beside(Shape shape, Point3D p, Vector3D d, double far, double tolerance)
    {
        var next = Crossings(shape, p, d, tolerance).FirstOrDefault(double.NaN);
        var s = double.IsNaN(next) ? far : next / 2;
        return shape.ClassifyPoint(new Point3D(p.X + s * d.X, p.Y + s * d.Y, p.Z + s * d.Z), tolerance);
    }

    // How far along d from p the line through them crosses the shape's surface, beyond p, nearest first
    private static List<double> Crossings(Shape shape, Point3D p, Vector3D d, double tolerance) =>
        [.. SurfaceIntersection.FindPoints(shape, new Axis(p, d), tolerance).Select(h => Along(h.Point, p, d))
                                 .Where(t => t > tolerance).Order()];

    private static double Along(Point3D c, Point3D p, Vector3D d) => (c.X - p.X) * d.X + (c.Y - p.Y) * d.Y + (c.Z - p.Z) * d.Z;

    // Whether the head's floor or ring is on the drilled part: an edge of it, whole or in part, on one of the head's
    // circles. A floor that lands on material leaves its rims as edges; one in the air, or on the far face, leaves none
    private static bool Seated(Shape cut, Start start, HeadSeat head, double widest)
    {
        var (p, z) = (start.Origin, start.Z);
        var centre = new Point3D(p.X - head.Depth * z.X, p.Y - head.Depth * z.Y, p.Z - head.Depth * z.Z);
        // Rounding in placing the circle grows with its distance from the origin and its size
        var within = Math.Max(Constants.Tolerance, 1e-9 * (widest + Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z)));
        bool OnCircle(Point3D q, double radius)
        {
            var (dx, dy, dz) = (q.X - centre.X, q.Y - centre.Y, q.Z - centre.Z);
            var height = dx * z.X + dy * z.Y + dz * z.Z;
            var across = Math.Sqrt(Math.Max(0, dx * dx + dy * dy + dz * dz - height * height));
            return Math.Abs(height) <= within && Math.Abs(across - radius) <= within;
        }
        foreach (var edge in cut.Edges())
        {
            if (edge.GeomType != GeomType.Circle)
                continue;
            Point3D[] points = [edge.PositionAt(0), edge.PositionAt(0.5), edge.PositionAt(1)];
            if (head.Radii.Any(r => points.All(q => OnCircle(q, r))))
                return true;
        }
        return false;
    }

    // How thick the material at a hole's start is, for a head with nowhere to sit: along the axis if it starts in
    // material, else along a line through the middle of the head's outline
    private static string Thickness(Shape shape, Start start, HeadSeat head, double widest, double diagonal, double tolerance)
    {
        var (p, z, x) = (start.Origin, start.Z, start.X);
        var minus = new Vector3D(-z.X, -z.Y, -z.Z);
        var middle = (head.Radii[0] + widest) / 2;
        foreach (var (from, words) in new[] { (p, "along its axis"), (new Point3D(p.X + middle * x.X, p.Y + middle * x.Y, p.Z + middle * x.Z), "under its head") })
        {
            if (Beside(shape, from, minus, diagonal, tolerance) != Containment.In)
                continue;
            var through = Crossings(shape, from, minus, tolerance);
            if (through.Count > 0)
                return $"the material at its start is only {N(through[0])} thick {words}";
        }
        return "the head goes right through the material at its start";
    }

    // A cut that takes away a whole solid of the part, or splits one, is said: the maker may have meant it (a hole through
    // a tab to cut it off), but the result shouldn't be taken for a part merely drilled
    private static void SayChangedSolids(Part part, Part cut, string kind, int count)
    {
        var before = part.Solids();
        var history = cut.History;
        var lost = history is null ? 0 : before.Count(s => s.Faces().All(f => history.IsRemoved(f)));
        var after = cut.Solids().Count;
        var holes = count > 1 ? $"The {kind}s" : $"The {kind}";
        if (lost > 0)
            Warnings.Warn(Diagnostic.Warning(ModelingDiagnostics.HoleChangedSolids,
                $"{holes} took away {(lost == 1 ? "a whole solid" : $"{lost} whole solids")} of the part's {before.Count}, leaving {after}. " +
                "If that isn't meant, make the hole smaller or move it."));
        if (after > before.Count - lost)
            Warnings.Warn(Diagnostic.Warning(ModelingDiagnostics.HoleChangedSolids,
                $"{holes} split the part: it had {before.Count} {(before.Count == 1 ? "solid" : "solids")}, and has {after}. " +
                "If that isn't meant, make the hole smaller or move it."));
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
