namespace Kerf.Modeling;

// Holes cut into a part. The hole objects (Hole, CounterBoreHole, CounterSinkHole) are tools of a given depth, as
// build123d's are outside a builder; a hole right through a part needs the part, which build123d took from its builder
// and Kerf, having none, takes here. Each hole is checked before and after it is cut, so a hole that would come out other
// than asked (starting inside the part or in the air, pointing into it, removing nothing, its head with nothing to sit
// on) is a failure, and one that takes away or splits a solid says so, not a part returned as if it had been drilled.
//
// What a hole is (decision 2946): its placement gives a start plane, through the placement's origin and normal to its Z,
// and an axis down its -Z. Ahead of that plane the hole removes everything inside its outline, to its depth or through
// the part. Behind it, it removes only what lies between the plane and the surface of the face it starts on, on the
// material side of that surface, inside the outline: the wedge of a tilted or curved start face. That is decided by the
// face, not by what the start point touches, so nothing standing proud of the face (a boss, a riser, a far wall) is cut.
public static partial class Operations
{
    /// <summary>
    /// <paramref name="part"/> with a hole of <paramref name="radius"/> at each of <paramref name="at"/>: down each
    /// placement's −Z, to <paramref name="depth"/>, or right through the part if <paramref name="depth"/> is null.
    /// </summary>
    /// <remarks>
    /// <para>
    /// Each placement is where a hole starts, on the part's surface, with its Z pointing out of the part
    /// (<c>face.PlacementAt(point)</c> on a face of the part gives one). It gives the hole's <b>start plane</b>, through its
    /// origin and square to its Z, and the hole's axis, down its −Z; depths are measured from the start plane. The hole
    /// may be at any angle to the face short of lying along it.
    /// </para>
    /// <para>
    /// <b>The start face</b> is the face of the part whose surface passes through the start and which the hole's outline
    /// meets there. The start needn't be on the face's material: in the mouth of an existing hole the face's surface still
    /// passes through it, so a hole can be enlarged or counterbored from its own placement, tilted or not. A start through
    /// which no face's surface passes fails.
    /// </para>
    /// <para>
    /// <b>Ahead of the start plane</b> the hole removes everything inside its outline, to its depth, or with no depth
    /// through all of the part along its axis: on through any gap or cavity and the material past it, to the far side.
    /// <b>Behind the start plane</b> it removes only what lies between the plane and the start face's surface, on the
    /// material side of that surface, inside the outline: the wedge of a tilted or curved start face. Whatever stands
    /// proud of the face (a boss or a riser beside the hole, the far wall across a slot or a bore) is on the other side of
    /// that surface and is left alone, as on a flat face square to the axis, where the cut starts cleanly at the face,
    /// under a boss beside it as other CAD programs cut. The wedge is cut at any angle on flat, cylindrical and spherical
    /// faces, and on a cone where nothing but the cone stands behind the start plane. A cylindrical or spherical face
    /// narrower than the outline (a fillet) is cut tilted where behind the plane there is only it and the faces it runs
    /// smoothly into; where something else stands there too, or a face beside it rises beyond its surface inside the
    /// outline, the hole's mouth runs off the face, and it fails. On a torus or a free-form face, what behind the plane
    /// doesn't meet the face (a far arm) is left alone, and a hole with any of the part behind its plane meeting the face
    /// fails, so such a face is cut square to it where it curves away, but not tilted.
    /// </para>
    /// <para>
    /// <b>On an edge or at a corner</b> the faces must meet convexly (the top and a side, or a chamfer), and what is cut
    /// behind the plane is what lies under all of them, so a hole square to the top on its edge cuts the half of the hole
    /// that is there, and at a corner the quarter. A start in a concave corner (the foot of a boss or a riser), or where
    /// one face runs smoothly into another (unless square to both), has no one face, and fails.
    /// </para>
    /// <para>
    /// The holes are cut by one <see cref="Part.Subtract(IEnumerable{IShape})"/>, so the result's
    /// <see cref="ModelShape.History"/> is that cut's: <see cref="Select.Last"/> gives the holes' walls and floors, and
    /// <see cref="Select.New"/> the edges where they meet the part. If the holes take away a whole solid of the part, or
    /// split one, the result carries the warning <see cref="ModelingDiagnostics.HoleChangedSolids"/>.
    /// </para>
    /// </remarks>
    /// <param name="part">The part to drill.</param>
    /// <param name="at">Where each hole starts, its Z out of the part.</param>
    /// <param name="radius">The hole's radius.</param>
    /// <param name="depth">How deep each hole goes from its start plane; null for right through the part.</param>
    /// <param name="options">A blind hole's drill point; null for the defaults, a flat floor. A plain hole has no head to put on the far side.</param>
    /// <returns>
    /// The drilled part, or the failure <see cref="ModelingDiagnostics.HoleFailed"/> saying which hole and why: a size
    /// that isn't a positive number, no placements, a hole starting inside the part or on no face's surface (over a pocket
    /// or an opening wider than its outline, say), in a concave corner, on a curved face narrower than its outline whose
    /// mouth runs off the face, on a torus or a free-form face with some of the part behind its start plane meeting the
    /// face, or from a bore too narrow for it at its angle; a Z lying along the face or pointing into the part, a hole
    /// that would remove nothing, or holes that remove all of the part. A failure of the cut itself keeps the kernel's
    /// code.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="part"/>, <paramref name="at"/> or one of its placements is null.</exception>
    public static Result<Part> CutHole(Part part, IEnumerable<Placement> at, double radius, double? depth = null, ModelHoleOptions? options = null)
    {
        var placements = Arguments(part, at);
        return Failures.Try(() =>
        {
            Positive("radius", radius);
            Depth(depth);
            var point = PointOf(options, radius, depth);
            if (options?.FarSide == true)
                throw Refused("A plain hole has no head to put on the far side: FarSide is for a counterbored or countersunk hole.");
            return Cut(part, placements, "hole", radius, depth, (length, back) => Pointed(radius, length, back, point), null, point);
        });
    }

    /// <summary>
    /// <paramref name="part"/> with a counterbored hole at each of <paramref name="at"/>: a hole of
    /// <paramref name="radius"/> down each placement's −Z, to <paramref name="depth"/> or right through the part if it
    /// is null, under a counterbore of <paramref name="counterBoreRadius"/> and <paramref name="counterBoreDepth"/>.
    /// </summary>
    /// <remarks>Where the holes start, what they remove and what the result records are as for <see cref="CutHole"/>,
    /// with the counterbore's radius as the hole's outline. The counterbore needs a floor to seat a screw's head: a flat face
    /// of the result in the floor's plane, facing the start, within the floor's ring, whole or in part (near an edge). A
    /// counterbore as deep as the material at its start, or deeper, or one whose floor falls in a hole as wide as it
    /// already there, is refused, the message saying which.</remarks>
    /// <returns>
    /// The drilled part, or the failure <see cref="ModelingDiagnostics.HoleFailed"/>, as for <see cref="CutHole"/>; and
    /// also for a counterbore no wider than the hole, a blind hole no deeper than its counterbore, or a counterbore with
    /// no floor.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="part"/>, <paramref name="at"/> or one of its placements is null.</exception>
    public static Result<Part> CutCounterBoreHole(Part part, IEnumerable<Placement> at, double radius, double counterBoreRadius,
                                                  double counterBoreDepth, double? depth = null, ModelHoleOptions? options = null)
    {
        var placements = Arguments(part, at);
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
            var point = PointOf(options, radius, depth);
            var seat = new HeadSeat("counterbore's floor", counterBoreDepth, radius, Cone: false,
                                    "Give a shallower counterbore, or start the hole where the material is thicker.");
            if (OnFarSide(options, depth))
                return CutFromBothSides(part, placements, "counterbored hole", radius, counterBoreRadius, counterBoreDepth,
                                        (length, back) => Shaft(counterBoreRadius, length, back), seat);
            return Cut(part, placements, "counterbored hole", counterBoreRadius, depth,
                       (length, back) => Pointed(radius, length, back, point).Fuse(Shaft(counterBoreRadius, counterBoreDepth, back)), seat, point);
        });
    }

    /// <summary>
    /// <paramref name="part"/> with a countersunk hole at each of <paramref name="at"/>: a hole of
    /// <paramref name="radius"/> down each placement's −Z, to <paramref name="depth"/> or right through the part if it
    /// is null, under a countersink of <paramref name="counterSinkRadius"/> at the start plane and an included angle of
    /// <paramref name="counterSinkAngle"/> degrees (82 is usual for imperial screws, 90 for metric ones).
    /// </summary>
    /// <remarks>Where the holes start, what they remove and what the result records are as for <see cref="CutHole"/>,
    /// with the countersink's radius as the hole's outline. The countersink is a whole cone, to its tip, as
    /// <see cref="CounterSinkHole"/>'s is. The countersink needs a seat: some of its cone's face in the result, with the
    /// hole carrying on below the cone's lower end, its own wall or the wall of a wider hole already there, which the cone
    /// meets. A countersink whose cone ends on the far side of the material, a knife edge, is refused.</remarks>
    /// <returns>
    /// The drilled part, or the failure <see cref="ModelingDiagnostics.HoleFailed"/>, as for <see cref="CutHole"/>; and
    /// also for a countersink no wider than the hole, an angle not between 0 and 180, a blind hole shallower than the
    /// countersink's cone, whose tip would poke out below its floor, or a countersink with no seat.
    /// </returns>
    /// <exception cref="ArgumentNullException"><paramref name="part"/>, <paramref name="at"/> or one of its placements is null.</exception>
    public static Result<Part> CutCounterSinkHole(Part part, IEnumerable<Placement> at, double radius, double counterSinkRadius,
                                                  Angle counterSinkAngle, double? depth = null, ModelHoleOptions? options = null)
    {
        var placements = Arguments(part, at);
        return Failures.Try(() =>
        {
            Positive("radius", radius);
            Positive("countersink's radius", counterSinkRadius);
            Depth(depth);
            if (!(counterSinkAngle.Degrees > 0 && counterSinkAngle.Degrees < 180))
                throw Refused($"The countersink's angle must be more than 0° and less than 180°; it is {N(counterSinkAngle.Degrees)}°.");
            if (counterSinkRadius <= radius)
                throw Refused($"The countersink must be wider than the hole: its radius is {N(counterSinkRadius)} and the hole's {N(radius)}. " +
                              "Give a larger countersink radius, or cut a plain hole.");
            var slope = Math.Tan(counterSinkAngle.Degrees / 2 * Constants.DegToRad);
            var cone = counterSinkRadius / slope;
            if (depth is { } d && d < cone)
                throw Refused($"The hole must be at least {N(cone)} deep, the depth of the countersink's cone to its tip, or the tip would poke out " +
                              $"below the hole's floor; it is {N(d)} deep. Give a deeper hole, or a smaller countersink.");
            var down = Frame3D.At(new Point3D(0, 0, 0), zDirection: new Vector3D(0, 0, -1));
            var point = PointOf(options, radius, depth);
            var seat = new HeadSeat("countersink's ring (where it narrows to the hole)", (counterSinkRadius - radius) / slope, radius, Cone: true,
                                    "Give a smaller countersink or a larger angle, or start the hole where the material is thicker.");
            if (OnFarSide(options, depth))
                return CutFromBothSides(part, placements, "countersunk hole", radius, counterSinkRadius, cone,
                                        (length, back) => back > 0 ? ShapeBuilders.ConeSolid(counterSinkRadius, 0.0, length, down).Fuse(Shaft(counterSinkRadius, 0, back))
                                            : ShapeBuilders.ConeSolid(counterSinkRadius, 0.0, length, down), seat);
            return Cut(part, placements, "countersunk hole", counterSinkRadius, depth,
                       (length, back) => back > 0
                           ? Pointed(radius, length, back, point).Fuse(ShapeBuilders.ConeSolid(counterSinkRadius, 0.0, cone, down), Shaft(counterSinkRadius, 0, back))
                           : Pointed(radius, length, 0, point).Fuse(ShapeBuilders.ConeSolid(counterSinkRadius, 0.0, cone, down)), seat, point);
        });
    }

    // The part and the placements, checked for null: misuse, so an argument error, as for the rest of Operations. A
    // placement is a value, never null
    private static List<Placement> Arguments(Part part, IEnumerable<Placement> at)
    {
        LayerArgumentNullException.ThrowIfNull(part);
        LayerArgumentNullException.ThrowIfNull(at);
        return at.ToList();
    }

    // A cylinder down the hole's axis (local −Z), from `back` behind the start plane to the depth ahead of it
    private static Shape Shaft(double radius, double depth, double back) =>
        ShapeBuilders.CylinderSolid(radius, depth + back, Frame3D.At(new Point3D(0, 0, back), zDirection: new Vector3D(0, 0, -1)));

    // A drill's point: how far its tip reaches past the full width, and the hole's radius there
    private sealed record DrillTip(double Height, double Radius);

    // The point the options ask of a hole, or null for a flat floor
    private static DrillTip? PointOf(ModelHoleOptions? options, double radius, double? depth)
    {
        if (options?.DrillPoint is not { } angle)
            return null;
        if (!(angle.Degrees > 0 && angle.Degrees < 180))
            throw Refused($"The drill point's angle must be more than 0° and less than 180°; it is {N(angle.Degrees)}°. 118° is usual. Leave it out for a flat floor.");
        if (depth is null)
            throw Refused("A hole right through the part has no floor for a drill point: give a depth, or leave the point out.");
        return new DrillTip(radius / Math.Tan(angle.Radians / 2), radius);
    }

    private static bool OnFarSide(ModelHoleOptions? options, double? depth)
    {
        if (options?.FarSide != true)
            return false;
        if (depth is { } d)
            throw Refused($"A head on the far side needs a hole right through the part, and this one is {N(d)} deep: leave the depth out.");
        return true;
    }

    // A shaft with the point its drill leaves beyond its depth, if it has one
    private static Shape Pointed(double radius, double depth, double back, DrillTip? point) => point is null ? Shaft(radius, depth, back)
        : Shaft(radius, depth, back).Fuse(ShapeBuilders.ConeSolid(radius, 0.0, point.Height, Frame3D.At(new Point3D(0, 0, -depth), zDirection: new Vector3D(0, 0, -1))));

    // Where a counterbore's or countersink's head must sit: a counterbore's floor, at its depth from the start plane between
    // the hole's radius and the head's, or a countersink's cone, which narrows to the hole's radius at its ring's depth
    private sealed record HeadSeat(string What, double Depth, double Inner, bool Cone, string Advice);

    // One hole's start (its origin and axes) and how a message names it
    private sealed record Start(string Where, Point3D Origin, Vector3D Z, Vector3D X);

    private static Part Cut(Part part, List<Placement> placements, string kind, double widest, double? depth,
                            Func<double, double, Shape> ahead, HeadSeat? head, DrillTip? point = null)
    {
        var (starts, tools) = (new List<Start>(placements.Count), new List<Shape>(placements.Count));
        if (point is not null)
        {
            // A pointed tool is a Boolean of its own: holes alike share one
            var (made, make) = (new Dictionary<(double, double), Shape>(), ahead);
            ahead = (length, back) => made.TryGetValue((length, back), out var tool) ? tool : made[(length, back)] = make(length, back);
        }
        AddTools(part, placements, kind, widest, depth, ahead, starts, tools);
        if (point is not null)
        {
            var faces = part.Shape.Faces().Select(f => f.BoxWithWarnings()).ToList();
            foreach (var (start, at) in starts.Zip(placements))
                SayPointBreaksThrough(part.Shape, faces, start, at, depth!.Value, point);
        }
        return CutBy(part, kind, placements.Count, starts, tools, head, widest);
    }

    // Holes right through with their heads on the far side (decision 81208): each hole from its start, and each head from where its axis
    // last leaves the part, cutting back towards the start, all in one cut. A head is a blind hole from there, so where it may start, what it
    // removes behind that and whether it has a seat are decided as a near one's are
    private static Part CutFromBothSides(Part part, List<Placement> placements, string kind, double radius, double widest, double headDepth,
                                         Func<double, double, Shape> headTool, HeadSeat seat)
    {
        var (starts, tools) = (new List<Start>(placements.Count), new List<Shape>(2 * placements.Count));
        AddTools(part, placements, kind, radius, null, (length, back) => Shaft(radius, length, back), starts, tools);
        var far = starts.Select(s => FarEnd(part.Shape, s, widest)).ToList();
        var ends = new List<Start>(placements.Count);
        AddTools(part, far, $"{kind}'s far head", widest, headDepth, headTool, ends, tools);
        return CutBy(part, kind, placements.Count, ends, tools, seat, widest);
    }

    // Where a hole's axis last leaves the part, its Z out of it there: on the part's skin, or in the mouth of a hole already there, whose
    // face is flat
    private static Placement FarEnd(Shape shape, Start start, double widest)
    {
        var (p, z) = (start.Origin, start.Z);
        var minus = -z;
        var reached = new List<double>();
        if (Crossings(shape, p, minus, Constants.Tolerance) is { Count: > 0 } crossings)
            reached.Add(crossings[^1]);
        foreach (var face in shape.Faces())
            if (face.TryGetPlane(out _) && face.NormalAt() is var normal && normal.Dot(minus) > 1e-9)
            {
                var t = (face.PositionAt(0.5, 0.5) - p).Dot(normal) / normal.Dot(minus);
                if (t > Constants.Tolerance)
                    reached.Add(t);
            }
        foreach (var t in reached.OrderDescending())
        {
            var plane = Frame3D.At(At(p, minus, t), start.X, minus);
            var within = Math.Max(10 * Constants.Tolerance, 1e-12 * (Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z) + widest));
            if (StartFaces(shape, plane, plane.Origin, widest, false, within).Any(f => f.Normal.Dot(minus) > 1e-9))
                return Placement.FromFrame(plane);
        }
        throw Refused($"{start.Where} has no face on the far side for its head to start from, along its axis.");
    }

    // A warning where only the point of a drill comes out of the part: the floor round it is still there, so the hole looks blind and isn't
    private static void SayPointBreaksThrough(Shape shape, List<BoundingBox> faces, Start start, Placement at, double depth, DrillTip point)
    {
        // With no face near the point it comes out nowhere: a box only ever holds more than its shape
        var tip = ShapeBuilders.ConeSolid(point.Radius, 0.0, point.Height, Frame3D.At(new Point3D(0, 0, -depth), zDirection: new Vector3D(0, 0, -1))).Moved(at);
        var box = tip.BoxWithWarnings();
        if (!faces.Any(f => f.Intersects(box)))
            return;
        var (p, z, x) = (start.Origin, start.Z, start.X);
        var y = z.Cross(x);
        var floor = At(p, z, -depth);
        for (var k = 0; k < 9; k++)
        {
            var (across, angle) = (k == 8 ? 0 : point.Radius * (1 - 1e-6), k * Math.PI / 4);
            if (Failures.Classified(shape, At(At(floor, x, across * Math.Cos(angle)), y, across * Math.Sin(angle)), Constants.Tolerance) != Containment.In)
                return;   // its full width is out, or in a hole already there, which is plain to see
        }
        if (!(TopoUtil.BoolOp([tip], shape.Solids().Select(s => (Shape)s), BooleanKind.Cut).Solids().Sum(s => s.Volume) > 1e-9 * Math.PI * point.Radius * point.Radius * point.Height / 3))
            return;
        var said = Diagnostic.Warning(ModelingDiagnostics.HolePointBreaksThrough, $"{start.Where} is blind to its full width, but its drill point, {N(point.Height)} longer, comes "
            + "out of the part or into a hole in it.");
        var leaves = Crossings(shape, p, -z, Constants.Tolerance).Where(t => t > depth).FirstOrDefault(double.NaN);
        // Along its axis only: said as a limit where the whole point is in the part at that depth
        var most = leaves - point.Height;
        if (most > 0 && most < depth && TopoUtil.BoolOp([((Shape)tip).Moved(Placement.Translation(z * (depth - most)))], shape.Solids().Select(s => (Shape)s), BooleanKind.Cut)
                                                .Solids().Sum(s => s.Volume) <= 1e-9 * Math.PI * point.Radius * point.Radius * point.Height / 3)
            said = (said with { Message = $"{said.Message} Along its axis the most depth that keeps the point in is {N(most)}." })
                .WithValue(DiagnosticValue.Limit, most);
        WarningLog.Raise(said);
    }

    // The tools for the holes at the placements, each hole's start checked
    private static void AddTools(Part part, List<Placement> placements, string kind, double widest, double? depth, Func<double, double, Shape> ahead,
                                 List<Start> starts, List<Shape> tools)
    {
        if (placements.Count == 0)
            throw Refused($"No placements were given for the {kind}: give one for each hole, where it starts, its Z out of the part.");
        if (part.IsEmpty || !(part.Volume > 0))
            throw Refused($"The part has no volume, so there is nothing to cut a {kind} into.");
        var shape = part.Shape;
        var bounds = shape.BoxWithWarnings();
        Point3D[] corners = [.. from x in new[] { bounds.Minimum.X, bounds.Maximum.X } from y in new[] { bounds.Minimum.Y, bounds.Maximum.Y }
                                from z in new[] { bounds.Minimum.Z, bounds.Maximum.Z } select new Point3D(x, y, z)];
        var diagonal = bounds.Diagonal;
        var tolerance = Constants.Tolerance;
        for (var n = 0; n < placements.Count; n++)
        {
            var at = placements[n];
            var plane = at.Frame;
            var p = plane.Origin;
            var z = new Vector3D(plane.ZDirection.X, plane.ZDirection.Y, plane.ZDirection.Z);
            var minus = new Vector3D(-z.X, -z.Y, -z.Z);
            var which = placements.Count > 1 ? $"{kind} {n + 1}" : kind;
            var where = $"The {which}, at ({N(p.X)}, {N(p.Y)}, {N(p.Z)}) and cutting towards ({N(-z.X)}, {N(-z.Y)}, {N(-z.Z)}),";
            starts.Add(new Start(where, p, z, new Vector3D(plane.XDirection.X, plane.XDirection.Y, plane.XDirection.Z)));

            // How far the part reaches ahead of the start plane and behind it, from its bounding box, measured from the
            // start (so a part far from the origin loses nothing to rounding)
            var reachAhead = corners.Max(c => Along(c, p, minus));
            var reachBehind = corners.Max(c => Along(c, p, z));
            var margin = Math.Max(0.05 * Math.Max(reachAhead, reachBehind), widest);

            var onPart = Failures.Classified(shape, p, tolerance);
            if (onPart == Containment.In)
                throw Refused($"{where} starts inside the part. A hole starts on the part's surface, its Z pointing out of the part " +
                              "(a face's PlacementAt gives one), and cuts down its -Z.");
            if (onPart == Containment.On)
            {
                // Just behind the start, along +Z, must be air. The point tested is halfway from the start to where that line
                // next crosses the part's surface (or far off, if it never does), so no wall, however thin, can lie between
                // the start and it, whatever the part's scale: a fixed step could land past the far face of a thin wall
                switch (Beside(shape, p, z, diagonal, tolerance))
                {
                    case Containment.In:
                        throw IntoThePart(where, "just behind its start is material");
                    case Containment.On:
                        throw AlongAFace(where);
                }
            }

            // The face the hole starts on: on the part, the faces the start is on; in the air (an existing hole's mouth),
            // the faces whose surfaces pass through the start and which its outline meets. More than one only on an edge
            // or at a corner, which must be convex
            var within = Math.Max(10 * tolerance, 1e-12 * (Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z) + widest));
            var faces = StartFaces(shape, plane, p, widest, onPart == Containment.On, within);
            // On the part by its classifier's tolerance but on no face by the faces' own: the faces through the start
            if (faces.Count == 0 && onPart == Containment.On)
                faces = StartFaces(shape, plane, p, widest, false, within);
            if (faces.Count == 0 && onPart == Containment.On)
                throw Refused($"{where} starts on the part's surface, but no face of the part could be found through its start. Start it " +
                              "on a face, clear of its edges (a face's PlacementAt gives a placement there).");
            if (faces.Count == 0)
                throw Refused($"{where} starts in the air, {N(shape.DistanceTo(p))} from the part, on no face of it: no face's surface passes " +
                              $"through its start with its outline (radius {N(widest)}) meeting the face there. A hole starts on a face, on its " +
                              "material or in the mouth of a hole already in it; a face's PlacementAt gives a placement there.");
            if (onPart == Containment.Out)
            {
                // Off the material, there is nothing just behind the start to test, so the Z is tested against the faces
                // themselves: it must point out of at least one of them
                var outwards = faces.Select(f => f.Normal.Dot(z)).ToList();
                if (outwards.All(d => d < -1e-9))
                    throw IntoThePart(where, "the face it starts on faces the other way");
                if (outwards.All(d => d <= 1e-9))
                    throw AlongAFace(where);
            }
            // Where every face there is square to the axis and nothing of any stands behind the plane (a flat face running
            // smoothly into a fillet, the start on the line where they meet), how they meet doesn't matter: there's no wedge
            if (!faces.All(f => Flush(f, z, widest, tolerance)))
                faces = Convex(faces, p, widest, within, where);

            var length = depth ?? Math.Max(reachAhead, 0) + margin;
            var tool = ahead(length, 0).Moved(at);

            // Behind the start plane the hole removes only what lies between that plane and the start face's surface, on the
            // material side of the surface, inside the outline: the wedge, so that nothing standing proud of the face (a boss,
            // a riser, a far wall) is cut. On a flat face square to the axis, or a face square to it that curves away from it,
            // there is none, and the cut begins cleanly at the plane
            Shape? wedge = null;
            var whole = true;
            var pieces = 0;
            if (reachBehind > tolerance)
            {
                var back = ShapeBuilders.CylinderSolid(widest, reachBehind + margin, plane);
                var behind = Failures.Get(part.Intersect(back), () => $"the part behind the {which}'s start").Solids();
                pieces = behind.Count;
                if (pieces > 0)
                {
                    var flush = faces.Any(f => Flush(f, z, widest, tolerance));
                    var quadric = faces.All(f => f.Kind is SurfaceKind.Plane or SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere);
                    if (!flush && !quadric)
                    {
                        // On a torus or a free-form face a line along the axis can cross the surface more than twice, so a piece
                        // behind the plane bounded by the face and nothing else may still be the far side of the same face (the
                        // other side of a torus's ring), and what is wedge can't be told from what stands proud. A piece that
                        // doesn't meet the start face at all is no part of its wedge, which the face bounds, and is left alone,
                        // as behind a flat face (a far arm, a separate boss); any that meets it can't be decided, and fails
                        var odd = faces.First(f => !(f.Kind is SurfaceKind.Plane or SurfaceKind.Cylinder or SurfaceKind.Cone or SurfaceKind.Sphere));
                        if (behind.Any(piece => faces.Any(f => piece.DistanceTo(f.Face.AsShape()) <= within)))
                            throw Refused($"{where} starts on {Kind(odd.Kind)} face, and some of the part behind its start plane inside its outline " +
                                          "meets that face. On a face of that kind a line can cross the surface more than twice, so what lies between " +
                                          "the plane and the face can't be told soundly from what stands beyond it, and none of it is cut. Start the " +
                                          "hole square to the face where it curves away from the start, or on a flat, cylindrical, conical or spherical face.");
                        whole = false;
                    }
                    else
                    {
                        // What the part has behind the plane is all wedge if every face of it lies on the start face's surface, the
                        // plane or the tool's own wall: a line along the axis crosses such a surface at most twice, so a piece
                        // bounded by nothing else is what lies between the plane and the face, on its material side. Then the tool
                        // reaches back past the part whole, cutting just the wedge there and starting clear of the face, so the
                        // rims where it meets the part are new edges (Select.New), as for a hole cut by hand. If anything else
                        // stands there, the tool starts at the plane, with the wedge built from the surface beside it
                        List<Face> known = [.. faces.Select(f => f.Face)];
                        bool Proud() => behind.Any(piece => piece.Faces().Any(face => !Bounding(face, known, p, z, widest, within)));
                        var proud = flush || Proud();
                        if (proud && !flush)
                        {
                            if (!faces.All(f => f.Kind is SurfaceKind.Plane or SurfaceKind.Cylinder or SurfaceKind.Sphere))
                                throw Refused($"{where} starts on a conical face, tilted to it, and something other than the face itself stands behind " +
                                              "its start plane inside its outline. What lies between the plane and a cone can't be built soundly, so " +
                                              "nothing there is cut. Start the hole square to the face, clear of what stands beside it, or on a flat, " +
                                              "cylindrical or spherical face.");
                            // A curved start face narrower than the outline (a fillet) doesn't cover the hole's mouth: the wedge built
                            // from its surface alone would leave the material of the faces it runs into standing in the mouth. Then
                            // the pieces are the wedge only if they are bounded by those faces too, and the tool reaches back whole;
                            // otherwise the hole fails
                            if (Blends(shape, faces, back, reachBehind + margin + widest, widest, within, where) is ({ } narrow, { } blends))
                            {
                                known.AddRange(blends);
                                if (Proud())
                                    throw RunsOff(where, narrow, widest,
                                                  "it runs smoothly on into the faces beside it, and something else of the part stands behind the plane " +
                                                  "inside the outline too, so what lies between the plane and those faces can't be cut soundly from this " +
                                                  "face's surface, and none of it is cut");
                                proud = false;
                            }
                        }
                        if (proud)
                        {
                            if (!flush)
                                wedge = Wedge(back, faces, p, z, widest, reachBehind + margin + widest, where);
                            whole = false;
                        }
                    }
                }
            }
            if (whole)
                tools.Add(ahead(length, Math.Max(reachBehind, 0) + margin).Moved(at));
            else
            {
                tools.Add(tool);
                if (wedge is not null)
                    tools.Add(wedge.Value);
            }

            // A hole that would remove nothing: decided by what it removes, not by its axis, which may run through an
            // existing hole. Material behind the plane that is all wedge, or just ahead of the start along the axis, proves it
            // removes some; else the cut of the tool (and the wedge) with the part is asked for, which a tiny hole in a huge
            // part still has
            if (!(whole && pieces > 0) && !(onPart == Containment.On && Beside(shape, p, minus, diagonal, tolerance) == Containment.In)
                && Failures.Get(part.Intersect(tool), () => $"the part the {which} would remove").Solids().Count == 0
                && (wedge is null || Failures.Get(part.Intersect(wedge.Value), () => $"the part the {which} would remove").Solids().Count == 0))
                throw Refused($"{where} would remove nothing: inside its outline{(depth is { } d ? $", to its depth of {N(d)}," : "")} ahead " +
                              "of its start there is none of the part. Move it onto the face to drill, its Z pointing out of the part.");
        }
    }

    // The part less the tools of all the holes, in one cut, checked
    private static Part CutBy(Part part, string kind, int count, List<Start> starts, List<Shape> tools, HeadSeat? head, double widest)
    {
        var (shape, tolerance) = (part.Shape, Constants.Tolerance);
        var diagonal = shape.BoxWithWarnings().Diagonal;
        var cut = Failures.Get(part.Subtract(tools), () => kind);
        if (cut.IsEmpty || !(cut.Volume > 0))
            throw Refused($"The {kind}{(count > 1 ? "s" : "")} would remove the whole part, leaving nothing. Give a smaller radius.");

        if (head is not null)
            foreach (var start in starts)
                if (!Seated(cut.Shape, start, head, widest))
                    throw Refused($"{start.Where} has nowhere for its head to sit: its {head.What}, {N(head.Depth)} from its start, would land " +
                                  $"on no material, as {NoSeat(shape, start, head, widest, diagonal, tolerance)}. {head.Advice}");

        SayChangedSolids(part, cut, kind, count);
        return cut;
    }

    // What lies just beside p along d: the point halfway from p to where that line next crosses the shape's surface, or
    // `far` along it if it never does. No surface lies between p and that point, so it is on the same side as p's
    // immediate neighbourhood along d, however thin the material there is
    private static Containment Beside(Shape shape, Point3D p, Vector3D d, double far, double tolerance)
    {
        var next = Crossings(shape, p, d, tolerance).FirstOrDefault(double.NaN);
        var s = double.IsNaN(next) ? far : next / 2;
        return Failures.Classified(shape, new Point3D(p.X + s * d.X, p.Y + s * d.Y, p.Z + s * d.Z), tolerance);
    }

    // How far along d from p the line through them crosses the shape's surface, beyond p, nearest first
    private static List<double> Crossings(Shape shape, Point3D p, Vector3D d, double tolerance) =>
        [.. SurfaceIntersection.FindPoints(shape, Axis3D.Through(p, d), tolerance).Select(h => Along(h.Point, p, d))
                                 .Where(t => t > tolerance).Order()];

    private static double Along(Point3D c, Point3D p, Vector3D d) => (c.X - p.X) * d.X + (c.Y - p.Y) * d.Y + (c.Z - p.Z) * d.Z;

    // Whether the head has somewhere to sit on the drilled part. A counterbore's seat is a face: a flat face of the result in
    // the floor's plane, facing the start, some of it within the floor's ring. A countersink's is some of its cone's face,
    // ending lower down where the hole carries on (a coaxial wall, the hole's own or a wider one already there), not on
    // the outside of the part, which would leave a knife edge. An edge on the head's circle is not enough: a counterbore as
    // deep as the plate leaves one on the far face, and so does the seam where it meets a hole from the other side
    private static bool Seated(Shape cut, Start start, HeadSeat head, double widest)
    {
        var (p, z) = (start.Origin, start.Z);
        // Rounding in placing the head grows with its distance from the origin and its size
        var within = Math.Max(Constants.Tolerance, 1e-9 * (widest + Math.Abs(p.X) + Math.Abs(p.Y) + Math.Abs(p.Z)));
        var faces = cut.Faces();
        if (!head.Cone)
        {
            var centre = At(p, z, -head.Depth);
            Shape? ring = null;
            foreach (var face in faces)
            {
                var surface = face.ToSurface().ValueOrFailure();
                if (surface.Kind != SurfaceKind.Plane || !surface.TryGetPlane(out var flat) || Math.Abs(flat.SignedDistanceTo(centre)) > within)
                    continue;
                if (face.NormalAt().Dot(z) < 1 - 1e-9)
                    continue;
                // Points across the ring, all round it, nearly always find the floor; only where none is on the face is the
                // face's part within the ring measured, so that a sliver of floor between the points still counts
                var y = z.Cross(start.X);
                for (var i = 0; i < 4; i++)
                    for (var k = 0; k < 32; k++)
                    {
                        var across = head.Inner + (widest - head.Inner) * (2 * i + 1) / 8;
                        var angle = k * Math.PI / 16;
                        if (face.IsInside(At(At(centre, start.X, across * Math.Cos(angle)), y, across * Math.Sin(angle)), within))
                            return true;
                    }
                // The ring as a thin solid, so that the face's part within it is a common of a face and a solid
                ring ??= Failures.Get(new Part(ShapeBuilders.CylinderSolid(widest, 2 * within, Frame3D.At(At(centre, z, within), start.X, -z)))
                                     .Subtract(ShapeBuilders.CylinderSolid(head.Inner, 4 * within, Frame3D.At(At(centre, z, 2 * within), start.X, -z))),
                                      () => "the counterbore's floor").Shape;
                var area = face.AsShape().Intersect([ring.Value]).Faces().Sum(f => f.Area);
                if (area > 1e-9 * Math.PI * widest * widest)
                    return true;
            }
            return false;
        }

        var slope = (widest - head.Inner) / head.Depth;
        bool OnCone(Point3D q)
        {
            var h = -Along(q, p, z);
            var across = Distance(q, p, z);
            return Math.Abs(across - (widest - h * slope)) <= 1e3 * within;
        }
        bool Coaxial(Face face)
        {
            var surface = face.ToSurface().ValueOrFailure();
            Axis3D axis;
            if (surface.TryGetCylinder(out var cylinder))
                axis = cylinder.Axis;
            else if (surface.TryGetCone(out var cone))
                axis = cone.Axis;
            else
                return false;
            var a = new Vector3D(axis.Direction.X, axis.Direction.Y, axis.Direction.Z);
            return Math.Abs(a.Dot(z)) >= 1 - 1e-9 && Distance(axis.Origin, p, z) <= 1e3 * within;
        }
        foreach (var cone in faces)
        {
            if (cone.ToSurface().ValueOrFailure().Kind != SurfaceKind.Cone || !new[] { 0.25, 0.5, 0.75 }.All(v => OnCone(cone.PositionAt(0.5, v))))
                continue;
            foreach (var edge in cone.Edges())
            {
                if (edge.GeometryKind != GeometryKind.Circle || edge.Radius >= widest - 1e3 * within)
                    continue;
                foreach (var other in faces)
                    if (!other.IsSame(cone) && other.Edges().Any(e => e.IsSame(edge)) && Coaxial(other))
                        return true;
            }
        }
        return false;
    }

    // Why a head has nowhere to sit, in words that are true: the material at the start is too thin, along the axis or under
    // the head; or, under the head, the part is already cut away at the head's depth (an existing hole as wide as it, or a
    // gap)
    private static string NoSeat(Shape shape, Start start, HeadSeat head, double widest, double diagonal, double tolerance)
    {
        var (p, z, x) = (start.Origin, start.Z, start.X);
        var minus = -z;
        var y = z.Cross(x);
        var depth = head.Depth;
        var slack = Math.Max(tolerance, 1e-9 * depth);
        if (Beside(shape, p, minus, diagonal, tolerance) == Containment.In && Crossings(shape, p, minus, tolerance) is { Count: > 0 } along
            && along[0] <= depth + slack)
            return $"the material at its start is only {N(along[0])} thick along its axis";
        // Lines along the axis through the middle of the head's ring, all round it
        var middle = (head.Inner + widest) / 2;
        double thickest = 0;
        var thin = true;
        double? begins = null;
        for (var k = 0; k < 8; k++)
        {
            var angle = k * Math.PI / 4;
            var from = At(At(p, x, middle * Math.Cos(angle)), y, middle * Math.Sin(angle));
            var crossings = Crossings(shape, from, minus, tolerance);
            var inside = Beside(shape, from, minus, diagonal, tolerance) == Containment.In;
            // The first stretch of material along the line, from the start plane
            double start0 = inside ? 0 : crossings.Count > 0 ? crossings[0] : double.PositiveInfinity;
            var next = crossings.Where(t => t > start0 + slack).ToList();
            double end0 = double.IsPositiveInfinity(start0) ? start0 : inside ? (crossings.Count > 0 ? crossings[0] : double.PositiveInfinity)
                                                                              : (next.Count > 0 ? next[0] : double.PositiveInfinity);
            if (start0 <= slack)
            {
                thickest = Math.Max(thickest, end0);
                if (end0 > depth + slack)
                    thin = false;
            }
            else
            {
                thin = false;
                if (start0 > depth - slack)
                    begins = Math.Min(begins ?? double.PositiveInfinity, start0);
            }
        }
        if (thin)
            return $"the material at its start is only {N(thickest)} thick under its head";
        if (begins is { } b)
            return "under its head the part is already cut away at that depth, as by a hole as wide as the head already there: " +
                   (double.IsPositiveInfinity(b) ? "there is no material under the head at all" : $"the material under the head begins only {N(b)} from its start");
        return "nothing is left at that depth for it to sit on";
    }

    // ---- The face a hole starts on ----

    // A face the hole starts on: its kind of surface and its outward normal at the start; for a cylinder or a sphere, its
    // centre (on the axis, level with the start), axis and radius, and whether the material is inside it (Convex)
    private sealed record StartFace(Face Face, SurfaceKind Kind, Vector3D Normal, Point3D Centre, Vector3D Axis, double Radius, bool Convex);

    // The faces the hole starts on. On the part, those the start is on. In the air (in an existing hole's mouth), those whose
    // surfaces pass through the start and which the hole's outline meets there
    private static List<StartFace> StartFaces(Shape shape, Frame3D plane, Point3D p, double widest, bool on, double within)
    {
        Face? disc = null;
        var found = new List<StartFace>();
        foreach (var face in shape.Faces())
        {
            var box = face.BoxWithWarnings();
            var gap = Math.Sqrt(Sq(Outside(p.X, box.Minimum.X, box.Maximum.X)) + Sq(Outside(p.Y, box.Minimum.Y, box.Maximum.Y)) + Sq(Outside(p.Z, box.Minimum.Z, box.Maximum.Z)));
            if (gap > (on ? within : widest + within))
                continue;
            if (Through(face, p, within) is not { } start)
                continue;
            if (on ? !face.IsInside(p, within) : face.DistanceTo(disc ??= FaceExtensions.MakeFromWires(ShapeBuilders.CircleWire(widest, plane), null, null)) > within)
                continue;
            found.Add(start);
        }
        return found;
    }

    // The face as a start face, if its surface passes through p
    private static StartFace? Through(Face face, Point3D p, double within)
    {
        var surface = face.ToSurface().ValueOrFailure();
        switch (surface.Kind)
        {
            case SurfaceKind.Plane:
            {
                surface.TryGetPlane(out var flat);
                return Math.Abs(flat.SignedDistanceTo(p)) > within ? null : new StartFace(face, SurfaceKind.Plane, face.NormalAt(), p, default, 0, true);
            }
            case SurfaceKind.Cylinder:
            case SurfaceKind.Sphere:
            {
                Point3D origin;
                double radius;
                Vector3D axis = default;
                var cylinder = surface.Kind == SurfaceKind.Cylinder;
                if (cylinder)
                {
                    surface.TryGetCylinder(out var c);
                    origin = c.Axis.Origin;
                    axis = new Vector3D(c.Axis.Direction.X, c.Axis.Direction.Y, c.Axis.Direction.Z);
                    radius = c.Radius;
                }
                else
                {
                    surface.TryGetSphere(out var s);
                    origin = s.Origin;
                    radius = s.Radius;
                }
                Vector3D Radial(Point3D q) => cylinder ? Perpendicular(Between(origin, q), axis) : Between(origin, q);
                var outwards = Radial(p);
                if (Math.Abs(outwards.Magnitude - radius) > within)
                    return null;
                // Which side the material is on, from the face's own normal in its middle, clear of a sphere's poles
                var convex = face.NormalAt(0.5, 0.5).Dot(Radial(face.PositionAt(0.5, 0.5))) > 0;
                var centre = cylinder ? At(origin, axis, Between(origin, p).Dot(axis)) : origin;
                return new StartFace(face, surface.Kind, outwards / outwards.Magnitude * (convex ? 1 : -1), centre, axis, radius, convex);
            }
            default:
            {
                if (!face.AsSurface().TryProjectNearest(p, out var nearest) || nearest.Distance > within)
                    return null;
                Vector3D normal;
                try
                {
                    normal = face.NormalAt(nearest.Point);
                }
                catch (Exception e) when (e is ArgumentException or InvalidOperationException)
                {
                    throw Refused($"The hole starts at ({N(p.X)}, {N(p.Y)}, {N(p.Z)}), where its face has no normal (the tip of a cone, say). " +
                                  "Start it clear of that point.");
                }
                // A cone's material is inside it (convex) where its normal points away from its axis
                var convex = false;
                if (surface.TryGetCone(out var cone))
                {
                    var axis = new Vector3D(cone.Axis.Direction.X, cone.Axis.Direction.Y, cone.Axis.Direction.Z);
                    convex = normal.Dot(Perpendicular(Between(cone.Axis.Origin, nearest.Point), axis)) > 0;
                }
                return new StartFace(face, surface.Kind, normal, nearest.Point, default, 0, convex);
            }
        }
    }

    // Whether a face of the part behind the start plane bounds only the wedge: it lies on the start plane, on the back
    // cylinder's wall, or on the surface of one of `known` (the start faces, and those a narrow one runs into). Decided from
    // the surfaces themselves, as a face lies on one surface throughout
    private static bool Bounding(Face face, IReadOnlyList<Face> known, Point3D p, Vector3D z, double widest, double within)
    {
        var surface = face.ToSurface().ValueOrFailure();
        if (surface.TryGetPlane(out var flat) && Parallel(Unit(flat.Axis.Direction), z) && Math.Abs(flat.SignedDistanceTo(p)) <= within)
            return true;
        if (surface.TryGetCylinder(out var wall) && Parallel(Unit(wall.Axis.Direction), z) && Distance(wall.Axis.Origin, p, z) <= within
            && Math.Abs(wall.Radius - widest) <= within)
            return true;
        return known.Any(k => SameSurface(face, k, within));
    }

    // Whether two faces lie on one surface: planes that are one plane, cylinders with one axis and radius, spheres with one
    // centre and radius, cones with one axis, apex and angle. Of different kinds, they are taken to differ (so a face is
    // counted as standing proud, which is never the quieter mistake), but for two kinds with no such test, compared by points
    private static bool SameSurface(Face a, Face b, double within)
    {
        var (s, t) = (a.ToSurface().ValueOrFailure(), b.ToSurface().ValueOrFailure());
        if (s.TryGetPlane(out var m))
            return t.TryGetPlane(out var n) && Parallel(Unit(m.Axis.Direction), Unit(n.Axis.Direction)) && Math.Abs(n.SignedDistanceTo(m.Origin)) <= within;
        if (s.TryGetCylinder(out var c))
            return t.TryGetCylinder(out var d) && Parallel(Unit(c.Axis.Direction), Unit(d.Axis.Direction))
                   && Distance(c.Axis.Origin, d.Axis.Origin, Unit(d.Axis.Direction)) <= within && Math.Abs(c.Radius - d.Radius) <= within;
        if (s.TryGetSphere(out var e))
            return t.TryGetSphere(out var f) && Between(e.Origin, f.Origin).Magnitude <= within && Math.Abs(e.Radius - f.Radius) <= within;
        if (s.TryGetCone(out var g))
            return t.TryGetCone(out var h) && Parallel(Unit(g.Axis.Direction), Unit(h.Axis.Direction)) && Between(g.Apex, h.Apex).Magnitude <= within
                   && Math.Abs(Math.Abs(g.SemiAngle.Radians) - Math.Abs(h.SemiAngle.Radians)) <= 1e-9;
        if (t.Kind is SurfaceKind.Plane or SurfaceKind.Cylinder or SurfaceKind.Sphere or SurfaceKind.Cone)
            return false;
        // Five points of a, not in a line in its parameters, each on b's surface. That shows a meets b's surface at those
        // points, not that it lies on it throughout: a face of another surface through the same five points would pass. It
        // is used only for surfaces with no exact test (a torus, a free-form face), which the wedge is never built from
        foreach (var (u, v) in new[] { (0.5, 0.5), (0.2, 0.2), (0.8, 0.3), (0.3, 0.8), (0.75, 0.7) })
        {
            var q = a.PositionAt(u, v);
            if (!b.AsSurface().TryProjectNearest(q, out var nearest) || nearest.Distance > within)
                return false;
        }
        return true;
    }

    // ---- A curved start face narrower than the hole's mouth ----

    // A cylindrical or spherical start face covers the hole's mouth behind the start plane unless a face across its boundary
    // reaches, inside the back cylinder, onto its air side: outside a rod's or a ball's surface, or inside a bore's or a
    // hollow's. That is decided exactly, by the area of each such face within that region (a Boolean of the face and a
    // solid), not by sampling. A face meeting it at a convex edge (a rod's end, the wall of a hole already in a bore) stays
    // on its material side and doesn't reach. One that does is where the face runs smoothly into another (a fillet into
    // the faces it rounds), whose material the wedge built from the face's surface would leave standing in the mouth, or the
    // foot of something standing proud of it. Null if every curved start face covers the mouth; else the face that doesn't
    // and the faces it runs smoothly into (tangent to it, by their surfaces). A face that reaches without running smoothly
    // on, where what is the face's own and what stands proud can't be told, fails
    private static (StartFace Narrow, List<Face> Blends)? Blends(Shape shape, List<StartFace> faces, Shape back, double reach, double widest,
                                                                double within, string where)
    {
        (StartFace, List<Face>)? found = null;
        var all = shape.Faces();
        foreach (var f in faces.Where(f => f.Kind is SurfaceKind.Cylinder or SurfaceKind.Sphere))
        {
            var edges = f.Face.Edges();
            var size = 2 * (reach + f.Radius);
            var air = Failures.Get(f.Convex ? new Part(back).Subtract(Round(f, size)) : new Part(back).Intersect(Round(f, size)),
                                   () => "what lies behind the hole's start, beyond its face's surface");
            if (air.IsEmpty)
                continue;
            foreach (var g in all)
            {
                if (g.IsSame(f.Face) || !g.Edges().Any(e => edges.Any(fe => fe.IsSame(e))))
                    continue;
                var area = g.AsShape().Intersect([air.Shape]).Faces().Sum(a => a.Area);
                if (!(area > 1e-9 * Math.PI * widest * widest))
                    continue;
                found ??= (f, []);
                if (faces.Any(s => s.Face.IsSame(g)))
                    continue;
                if (!Tangent(f, g, within))
                    throw RunsOff(where, f, widest,
                                  "a face beside it rises beyond its surface there, and what of the part in the hole's mouth is the face's own " +
                                  "and what stands proud of it can't be told from this face's surface, so none of it is cut");
                found.Value.Item2.Add(g);
            }
        }
        return found;
    }

    // Whether a face runs smoothly on from a cylindrical or spherical start face, by their surfaces: a plane parallel to a
    // cylinder's axis at its radius from it, or at a sphere's radius from its centre; a cylinder parallel to another at the
    // sum or difference of their radii; a sphere and a cylinder of one radius, its centre on the axis
    private static bool Tangent(StartFace f, Face g, double within)
    {
        var s = g.ToSurface().ValueOrFailure();
        var cylinder = f.Kind == SurfaceKind.Cylinder;
        if (s.TryGetPlane(out var m))
            return (!cylinder || Math.Abs(Unit(m.Axis.Direction).Dot(f.Axis)) <= 1e-9) && Math.Abs(Math.Abs(m.SignedDistanceTo(f.Centre)) - f.Radius) <= within;
        if (s.TryGetCylinder(out var c))
        {
            var axis = Unit(c.Axis.Direction);
            if (!cylinder)
                return Distance(f.Centre, c.Axis.Origin, axis) <= within && Math.Abs(c.Radius - f.Radius) <= within;
            if (!Parallel(axis, f.Axis))
                return false;
            var apart = Distance(c.Axis.Origin, f.Centre, f.Axis);
            return Math.Abs(apart - (c.Radius + f.Radius)) <= within || Math.Abs(apart - Math.Abs(c.Radius - f.Radius)) <= within;
        }
        if (s.TryGetSphere(out var b))
            return cylinder ? Distance(b.Origin, f.Centre, f.Axis) <= within && Math.Abs(b.Radius - f.Radius) <= within
                            : Between(b.Origin, f.Centre).Magnitude <= within && Math.Abs(b.Radius - f.Radius) <= within;
        return false;
    }

    private static ModelingException RunsOff(string where, StartFace f, double widest, string why) =>
        Refused($"{where} starts on a {(f.Kind == SurfaceKind.Cylinder ? "cylindrical" : "spherical")} face of radius {N(f.Radius)} (a fillet, say), " +
                $"and behind its start plane the hole's mouth (radius {N(widest)}) runs off that face: {why}. Start the hole on the larger face " +
                "beside it, or square to this one.");

    // How far q is from a start face's surface, positive on the air side, negative on the material side; NaN if it can't be
    // told
    private static double Side(StartFace f, Point3D q)
    {
        switch (f.Kind)
        {
            case SurfaceKind.Plane:
                return Between(f.Centre, q).Dot(f.Normal);
            case SurfaceKind.Cylinder:
            case SurfaceKind.Sphere:
            {
                var across = (f.Kind == SurfaceKind.Cylinder ? Perpendicular(Between(f.Centre, q), f.Axis) : Between(f.Centre, q)).Magnitude;
                return f.Convex ? across - f.Radius : f.Radius - across;
            }
            default:
                try
                {
                    if (!f.Face.AsSurface().TryProjectNearest(q, out var nearest))
                        return double.NaN;
                    return Between(nearest.Point, q).Dot(f.Face.NormalAt(nearest.Point));
                }
                catch (Exception e) when (e is ArgumentException or InvalidOperationException)
                {
                    return double.NaN;
                }
        }
    }

    // On an edge or at a corner, the faces must meet convexly, each lying on the material side of the others, so that the
    // material is under all of them and the wedge is what lies under all; in a concave corner (the foot of a boss or a
    // riser) or a smooth join, the start has no one face, and fails. Each face is sampled near the start, within the
    // outline, nearest first; faces of one surface (a face split in two) count once
    private static List<StartFace> Convex(List<StartFace> faces, Point3D p, double widest, double within, string where)
    {
        if (faces.Count < 2)
            return faces;
        var repeats = new HashSet<int>();
        for (var i = 0; i < faces.Count; i++)
            for (var j = 0; j < faces.Count; j++)
            {
                if (i == j)
                    continue;
                switch (Against(faces[i], faces[j], p, widest, within))
                {
                    case Meeting.Concave:
                        throw Refused($"{where} starts where faces of the part meet in a corner that isn't convex (the foot of a wall or a boss, " +
                                      "or where one face runs smoothly into another), with material behind both, so it has no one face to start on. " +
                                      "Start it on one face or the other, clear of where they meet.");
                    case Meeting.Unknown:
                        throw Refused($"{where} starts where faces of the part meet, and whether they meet convexly or in a corner couldn't be " +
                                      "told. Start it on one face, clear of where they meet.");
                    case Meeting.Same when j < i:
                        repeats.Add(i);
                        break;
                }
            }
        return [.. faces.Where((_, i) => !repeats.Contains(i))];
    }

    private enum Meeting { Convex, Concave, Same, Unknown }

    // How face i lies against face j's surface, from points of face i near the start
    private static Meeting Against(StartFace i, StartFace j, Point3D p, double widest, double within)
    {
        var n = i.Normal;
        var e1 = Perpendicular(Math.Abs(n.X) < 0.9 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0), n);
        e1 /= e1.Magnitude;
        var e2 = n.Cross(e1);
        var found = false;
        foreach (var fraction in new[] { 1.0 / 64, 1.0 / 16, 0.25, 0.5, 1.0 })
        {
            var off = false;
            for (var k = 0; k < 24; k++)
            {
                var angle = k * Math.PI / 12;
                var q = At(At(p, e1, fraction * widest * Math.Cos(angle)), e2, fraction * widest * Math.Sin(angle));
                if (i.Kind != SurfaceKind.Plane)
                {
                    if (!i.Face.AsSurface().TryProjectNearest(q, out var nearest))
                        continue;
                    q = nearest.Point;
                }
                if (!i.Face.IsInside(q, within))
                    continue;
                found = true;
                var side = Side(j, q);
                if (double.IsNaN(side))
                    return Meeting.Unknown;
                if (side > within)
                    return Meeting.Concave;
                if (side < -within)
                    off = true;
            }
            if (off)
                return Meeting.Convex;
        }
        return found ? Meeting.Same : Meeting.Unknown;
    }

    // Whether nothing of a start face stands behind the start plane: the face is square to the axis there and flat, or curves
    // away from the plane (a rod's, a ball's or a cone's outside), so the wedge is empty
    private static bool Flush(StartFace f, Vector3D z, double widest, double tolerance)
    {
        var dot = f.Normal.Dot(z);
        if (!(dot > 0) || widest * Math.Sqrt(Math.Max(0, 1 - dot * dot)) > tolerance)
            return false;
        return f.Kind == SurfaceKind.Plane || (f.Kind is SurfaceKind.Cylinder or SurfaceKind.Sphere or SurfaceKind.Cone && f.Convex);
    }

    // What lies behind the start plane inside the outline (`back`) and on the material side of every start face, between the
    // plane and the face: for a plane, under it; for a cylinder or sphere with the material inside (a rod, a ball), inside
    // it; with the material outside (a bore), outside it but short of the line through its middle, so that the wall across
    // the bore is not taken. Null if there is none. `reach` bounds how far from the start anything of `back` lies
    private static Shape? Wedge(Shape back, List<StartFace> faces, Point3D p, Vector3D z, double widest, double reach, string where)
    {
        var running = new Part(back);
        foreach (var f in faces)
        {
            Result<Part> next;
            switch (f.Kind)
            {
                case SurfaceKind.Plane:
                    next = running.Intersect(HalfSpace(f.Centre, f.Normal, 2 * reach));
                    break;
                case SurfaceKind.Cylinder or SurfaceKind.Sphere when f.Convex:
                    next = running.Intersect(Round(f, 2 * (reach + f.Radius)));
                    break;
                default:
                {
                    // Lines along the axis from the start plane enter the bore and leave it; what lies before they enter is
                    // between the plane and the face, and the middle of each line's chord is on the plane through the bore's
                    // middle square to the axis's slant across it. Every line must cross the bore, or what lies "between" is
                    // not defined
                    var cylinder = f.Kind == SurfaceKind.Cylinder;
                    var slant = cylinder ? Perpendicular(z, f.Axis) : z;
                    if (slant.Magnitude < 1e-9)
                        throw TooWide(where, f, widest);
                    var e = slant / slant.Magnitude;
                    var offset = cylinder ? Math.Abs(Between(f.Centre, p).Dot(f.Axis.Cross(e))) : Perpendicular(Between(f.Centre, p), z).Magnitude;
                    if (offset + widest >= f.Radius * (1 - 1e-9))
                        throw TooWide(where, f, widest);
                    var size = 2 * (reach + f.Radius);
                    next = running.Intersect(HalfSpace(f.Centre, e, size));
                    if (next.IsSuccess && !next.Value.IsEmpty)
                        next = next.Value.Subtract(Round(f, size));
                    break;
                }
            }
            running = Failures.Get(next, () => "what lies behind the hole's start, under its face");
            if (running.IsEmpty || running.Solids().Count == 0)
                return null;
        }
        return running.Shape;
    }

    private static ModelingException TooWide(string where, StartFace f, double widest) =>
        Refused($"{where} starts on the inside of a {(f.Kind == SurfaceKind.Cylinder ? "bore" : "spherical hollow")} of radius {N(f.Radius)}, " +
                $"which its outline (radius {N(widest)}) is too wide for, at this angle and place: some of the hole would start beyond the bore's " +
                "side, where what lies between its start and the face isn't defined. Give a smaller radius, or start it square to the face.");

    // A box standing on the plane through o, square to n, on the side away from n, reaching `size` from o every way
    private static Solid HalfSpace(Point3D o, Vector3D n, double size)
    {
        var x = Perpendicular(Math.Abs(n.X) < 0.9 ? new Vector3D(1, 0, 0) : new Vector3D(0, 1, 0), n);
        x /= x.Magnitude;
        var y = n.Cross(x);
        var corner = At(At(At(o, x, -size), y, -size), n, -size);
        return ShapeBuilders.BoxSolid(2 * size, 2 * size, size, Frame3D.At(corner, x, n));
    }

    // A start face's cylinder or sphere as a solid, reaching `size` along a cylinder's axis either side of the start
    private static Solid Round(StartFace f, double size) =>
        f.Kind == SurfaceKind.Cylinder
            ? ShapeBuilders.CylinderSolid(f.Radius, 2 * size, Frame3D.At(At(f.Centre, f.Axis, -size), zDirection: f.Axis))
            : ShapeBuilders.SphereSolid(f.Radius, Frame3D.At(f.Centre));

    // A kind of face, with its article
    private static string Kind(SurfaceKind kind) => kind switch
    {
        SurfaceKind.Cone => "a conical",
        SurfaceKind.Torus => "a toroidal",
        SurfaceKind.SurfaceOfRevolution => "a revolved",
        SurfaceKind.SurfaceOfExtrusion => "an extruded",
        _ => "a free-form",
    };

    private static ModelingException IntoThePart(string where, string why) =>
        Refused($"{where} has its Z pointing into the part: {why}. A hole's Z points out " +
                "of the part (a face's PlacementAt gives one), and the hole cuts down its -Z; reverse the Z.");

    // Along the face it starts on, or along a wall beside the start in a corner
    private static ModelingException AlongAFace(string where) =>
        Refused($"{where} has its Z lying along a face at its start, so it would cut a groove along the face, not " +
                "a hole into it. Give a Z that points out of the part (a face's PlacementAt gives one), and start it clear " +
                "of any wall beside it.");

    // ---- Small vector sums ----

    private static Point3D At(Point3D p, Vector3D d, double s) => new(p.X + s * d.X, p.Y + s * d.Y, p.Z + s * d.Z);

    private static Vector3D Between(Point3D from, Point3D to) => new(to.X - from.X, to.Y - from.Y, to.Z - from.Z);

    private static Vector3D Unit(Direction3D d) => new(d.X, d.Y, d.Z);

    // Two unit vectors along one line, either way
    private static bool Parallel(Vector3D a, Vector3D b) => a.Cross(b).Magnitude <= 1e-9;

    // The part of v square to the unit vector a
    private static Vector3D Perpendicular(Vector3D v, Vector3D a) => v - a * v.Dot(a);

    // How far q is from the line through p along the unit vector z
    private static double Distance(Point3D q, Point3D p, Vector3D z) => Perpendicular(Between(p, q), z).Magnitude;

    private static double Outside(double v, double min, double max) => v < min ? min - v : v > max ? v - max : 0;

    private static double Sq(double v) => v * v;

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
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.HoleChangedSolids,
                $"{holes} took away {(lost == 1 ? "a whole solid" : $"{lost} whole solids")} of the part's {before.Count}, leaving {after}. " +
                "If that isn't meant, make the hole smaller or move it."));
        if (after > before.Count - lost)
            WarningLog.Raise(Diagnostic.Warning(ModelingDiagnostics.HoleChangedSolids,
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
