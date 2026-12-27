using System.Globalization;

namespace Kerf.Modeling;

/// <summary>An extrusion of a face up to a target, stopping at the first or last face each part of it meets (decisions 81213, 81214 and 81219).</summary>
internal static class ExtrudeUntil
{
    // The profile extruded up to the target: each part of it to the first (or last) face it meets (decision 81213). endOffset: how far past
    // the surface reached to end, along the extrusion (negative short of it). extend: where the target covers only part of the profile, end on the
    // face reached carried on past its edges; where it covers all of it, that changes nothing. Several solids where the parts only meet along a line
    internal static Shape Of(Face profile, Shape target, Vector3D direction, Until until, double endOffset = 0, bool extend = false)
    {
        var ways = new List<Flow>();
        var ended = Ended(profile, target, direction, until, endOffset, extend, way =>
        {
            ways.Add(way);
            return way;
        });
        ways.Find(w => w.Sampled)?.Warn(target);
        return ended;
    }

    private static Shape Ended(Face profile, Shape target, Vector3D direction, Until until, double endOffset, bool extend, Func<Flow, Flow> noted)
    {
        if (until is Until.Previous or Until.First)
        {
            direction = -direction;
            until = until == Until.Previous ? Until.Next : Until.Last;
        }
        // The surface reached, as it was always found: the same solid, faces and record. It is the answer where that one surface stops all of
        // the profile with nothing in front of it, which mostly the boxes of the target's other faces say at once
        var maxDimension = TopologyUtils.FindMaxDimension([profile, target]);
        IShape2D? limit = null;
        Solid? reached = null;
        ModelingException? refused = null;
        var others = new List<Shape>();
        try
        {
            var extrusion = Failures.Doing(() => "extrude", () => (Solid)TopoUtil.Extrude(profile, direction * maxDimension));
            limit = SurfaceLimiting(extrusion, target, profile, until, others);
            reached = PieceStoppedAt(extrusion, limit.AsShape(), profile, out var parts);
            // The surface parts the extrusion, so its pieces are the whole of it, and valid (decision 87202)
            if (Math.Abs(parts.Sum(p => p.Volume) - extrusion.Volume) > 1e-7 * (extrusion.Volume + extrusion.Area) || !reached.Value.IsValid)
                reached = null;
            else if (endOffset == 0 && Plainly(reached.Value, parts, extrusion.Volume))
                return reached.Value;
        }
        catch (ModelingException e)
        {
            refused = e;   // no one surface, though each part of the profile may be stopped
        }

        // An extrusion twice as long as the profile and target are far apart, to tell what runs past the target from what it stops
        var length = 2 * maxDimension + Math.Max(0, endOffset);
        var body = Failures.Doing(() => "extrude", () => (Solid)TopoUtil.Extrude(profile, direction * length));
        var end = (Face)((Shape)profile).Moved(Placement.Translation(direction * length));
        var reach = 2 * length * direction.Magnitude;
        var flow = noted(new Flow.Along(direction, reach));
        Cells.Stop? stop;
        try
        {
            stop = Cells.UpTo(body, target, profile, end, flow, noted(new Flow.Along(-direction, reach)), until == Until.Last);
        }
        catch (Flow.Untold e)
        {
            throw Failures.Expected(ModelingDiagnostics.ExtrudeFailed, $"Where the extrusion stops at the target can't be told: {e.Message}. Extrude up to one of its faces, or by an amount.", shapes: target);
        }
        if (stop is { Whole: false })
            return extend ? CarriedOn() : throw Partly(stop.Free, stop.Hidden);

        if (refused is not null && (stop is null || stop.Inside))
            return extend ? CarriedOn() : throw refused;
        if (stop is null)
        {
            // Partly inside the target and partly out: up to the surface nearest, as long as it stops all of it
            reached = PieceStoppedAt(body, limit!.AsShape(), profile, out _);
            if (Cells.On(reached.Value, end) > 0)
                return extend ? CarriedOn() : throw Partly([reached.Value]);
            return Offset(body, limit!.AsShape(), length, Covers);
        }
        var volume = stop.Kept.Sum(p => p.Volume);
        if (!stop.Hidden && reached is { } one && Math.Abs(one.Volume - volume) <= 1e-7 * volume)
            return endOffset == 0 ? one : Offset(body, limit!.AsShape(), length, Covers);
        if (endOffset != 0)
            throw Failures.Expected(ModelingDiagnostics.ExtrudeFailed, "The profile is stopped by faces of the target that don't join into one, so there is no one surface to end "
                                    + $"{N(endOffset)} from. Leave EndOffset out, or extrude up to one face.", shapes: target);
        try
        {
            return Cells.Joined(stop.Kept);
        }
        catch (Flow.Untold e)
        {
            throw Failures.Expected(ModelingDiagnostics.ExtrudeFailed, $"The extrusion up to the target came out wrong: {e.Message}. Extrude up to one of its faces, or by an amount.", shapes: target);
        }

        static string N(double value) => value.ToString("G6", CultureInfo.InvariantCulture);

        // Whether what one surface stopped is plainly all the profile reaches: it holds the profile and not the far end, no other face of the target
        // comes into it (or for the last face, beyond it), and none of its own faces is the back of an obstacle
        bool Plainly(Solid piece, List<Solid> parts, double whole)
        {
            if (!profile.TryGetPlane(out _))
                return false;
            var tip = (Face)((Shape)profile).Moved(Placement.Translation(direction * maxDimension));
            if (Cells.On(piece, tip) > 0 || Math.Abs(Cells.On(piece, profile) - profile.Area) > 1e-9 * profile.Area)
                return false;
            var frame = Frame3D.Of(profile);
            BoundingBox Box(Shape shape, bool tight = true) => frame.ToLocalCoordinates(shape).BoxWithWarnings(optimal: tight);
            var within = 1e-6 + 1e-9 * piece.BoxWithWarnings(optimal: false).Diagonal;
            if (until == Until.Last)
            {
                // Askew, the way goes on to the side of the piece's box as well
                if (limit!.AsShape().Faces().Any(f => !f.TryGetPlane(out _)) || frame.ZDirection.ToVector().Cross(direction.Normalized()).Magnitude > 1e-9)
                    return PlainlyBeyond();
                var (box, stops) = (Box(piece), Box(limit!.AsShape()));
                if (stops.Maximum.Z - stops.Minimum.Z > within)
                    return PlainlyBeyond();
                // Beyond a flat surface square to the way there are no backs
                return !Met(_ => box.Maximum.Z > within ? (new Point3D(box.Minimum.X, box.Minimum.Y, stops.Minimum.Z), new Point3D(box.Maximum.X, box.Maximum.Y, double.PositiveInfinity))
                    : (new Point3D(box.Minimum.X, box.Minimum.Y, double.NegativeInfinity), new Point3D(box.Maximum.X, box.Maximum.Y, stops.Maximum.Z)));
            }
            return !Met(tight => Box(piece, tight) is var b ? (b.Minimum, b.Maximum) : default) && !Hidden(noted(new Flow.Along(direction, 1)), piece, profile);

            // Whether another face of the target comes into a region, by their boxes: by loose ones first, as the tight box of a round face takes a while
            bool Met(Func<bool, (Point3D Low, Point3D High)> region)
            {
                bool By(bool tight)
                {
                    var (low, high) = region(tight);
                    return others.Select(o => Box(o, tight)).Any(o => o.Maximum.X > low.X + within && o.Minimum.X < high.X - within && o.Maximum.Y > low.Y + within && o.Minimum.Y < high.Y - within
                                                                      && o.Maximum.Z > low.Z + within && o.Minimum.Z < high.Z - within);
                }
                return others.Count > 0 && By(false) && By(true);
            }

            static bool Hidden(Flow way, Solid piece, Face start)
            {
                try
                {
                    return way.Obstructed(piece, start);
                }
                catch (Flow.Untold)
                {
                    return true;
                }
            }

            // A last face that isn't flat: it cuts the extrusion in two and no more, all of the far end goes back to it with no other face of the target on the
            // way, and what is left is the answer. A target closed about the extrusion (a ball as wide as the profile) leaves three pieces, and is taken the long way
            bool PlainlyBeyond()
            {
                if (parts.Count != 2 || Math.Abs(parts.Sum(p => p.Volume) - whole) > 1e-9 * whole)
                    return false;
                var beyond = parts.Find(p => Cells.On(p, tip) > 0);
                return !beyond.IsEmpty && Math.Abs(Cells.On(beyond, tip) - profile.Area) <= 1e-9 * profile.Area && Cells.On(beyond, profile) == 0
                    && !Met(tight => Box(beyond, tight) is var b ? (b.Minimum, b.Maximum) : default) && !Hidden(noted(new Flow.Along(-direction, 1)), beyond, tip);
            }
        }

        // On the face reached, carried on past its edges: only the side of a round one that the way meets
        Shape CarriedOn()
        {
            var long_ = 10 * length;
            var far = Failures.Doing(() => "extrude", () => (Solid)TopoUtil.Extrude(profile, direction * long_));
            try
            {
                var (face, sides) = ReachedFace(stop, target, profile, end, flow, until == Until.Last);
                for (int i = 0; ; i++)
                {
                    var side = Extended(face, profile, direction, maxDimension, flow, sides[i]);
                    // A face given alone that the profile passes by has two sides: the second ends it only where it meets nothing of the first
                    if (i + 1 < sides.Length && !Meets(side))
                        continue;
                    try
                    {
                        return Offset(far, side, long_, (piece, past) => { if (past) throw NotCarried(); });
                    }
                    catch (ModelingException e) when (e.Error.Code == ModelingDiagnostics.ExtentNotReached && endOffset == 0 && !face.TryGetPlane(out _) && Meets(side))
                    {
                        throw NotCarried();   // it goes only part of the way across
                    }
                }
            }
            catch (Flow.Untold e)
            {
                throw Failures.Expected(ModelingDiagnostics.ExtrudeFailed, $"Where the extrusion stops at the target's face carried on can't be told: {e.Message}.", shapes: target);
            }
        }

        bool Meets(Shape surface)
        {
            using var measuring = WarningLog.Trying();
            return TopoUtil.BoolOp([Failures.Doing(() => "extrude", () => TopoUtil.Extrude(profile, direction * (10 * length)))], [surface], BooleanKind.Common).Faces().Count > 0;
        }

        ModelingException NotCarried() => Failures.Expected(ModelingDiagnostics.ExtentNotReached, "The target covers only part of the profile, and its face carried on past its "
            + "edges doesn't cover the rest either. Extrude up to something that covers the whole profile, or by an amount.", shapes: target);

        ModelingException Partly(List<Solid> free, bool obstructed = false) => Failures.Expected(ModelingDiagnostics.ExtentNotReached,
            until == Until.Next && !obstructed && free.All(p => Cells.On(p, end) >= profile.Area * (1 - 1e-9))
                ? "The extrusion doesn't reach the target: it passes beside it or runs away from it."
                : "The target covers only part of the profile: the rest passes beside it, or through a hole in it, with nothing to end on. Set ExtendTarget in the options "
                  + "to end on the target's face carried on past its edges, or extrude up to something that covers the whole profile, or by an amount.", shapes: target);

        void Covers(Solid piece, bool far)
        {
            if (far)
                throw Partly([piece]);
        }

        // The extrusion up to a surface that stops all of it, moved along by the offset
        Solid Offset(Solid extrusion, Shape surface, double span, Action<Solid, bool> covers)
        {
            var tip = (Face)((Shape)profile).Moved(Placement.Translation(direction * span));
            var onto = PieceStoppedAt(extrusion, surface, profile, out _);
            covers(onto, Cells.On(onto, tip) > 0);
            if (endOffset == 0)
                return onto;
            // Short of the surface, no further than the profile. The box is about the surface that stops it, so the room found is never more than there is
            if (endOffset < 0 && profile.TryGetPlane(out _))
            {
                var frame = Frame3D.Of(profile);
                var along = direction.Normalized().Dot(frame.ZDirection.ToVector());
                var stops = onto.Faces().Where(f => Math.Abs(f.NormalAt().Dot(direction.Normalized())) > 1e-9 && !Cells.Lies(f, profile)).Select(f => (Shape)f).ToList();
                var box = frame.ToLocalCoordinates(TopoUtil.MakeCompound(stops)).BoxWithWarnings();
                var room = (along > 0 ? box.Minimum.Z : -box.Maximum.Z) / Math.Abs(along);
                if (-endOffset >= room)
                    throw Failures.Failed([Diagnostic.Error(ModelingDiagnostics.ExtentNotReached,
                        $"The extrusion can't end {N(-endOffset)} short of the target: the target is only {N(room)} from the profile "
                        + $"at its nearest. An EndOffset above {N(-room)} builds.").WithShapes([target]).WithValue(DiagnosticValue.Limit, -room)]);
            }
            // The surface moved along the extrusion still spans it, so what it stops is longer by the offset all over: its volume says so
            var moved = PieceStoppedAt(extrusion, surface.Moved(Placement.Translation(direction.Normalized() * endOffset)), profile, out _);
            covers(moved, Cells.On(moved, tip) > 0);
            var expected = onto.Volume + endOffset * extrusion.Volume / (span * direction.Magnitude);
            if (!(Math.Abs(moved.Volume - expected) <= 1e-6 * Math.Max(expected, onto.Volume)))
                throw Failures.Expected(ModelingDiagnostics.ExtrudeFailed, $"The extrusion ending {N(endOffset)} from the target came out wrong: it holds "
                                        + $"{N(moved.Volume)}, and should hold {N(expected)}.", shapes: target);
            return moved;
        }
    }

    // The surface of the target nearest the profile along the extrusion, or farthest: its faces the extrusion runs through, joined into one
    // shell for each surface passed
    private static IShape2D SurfaceLimiting(Solid extrusion, Shape target, Face profile, Until until, List<Shape> others)
    {
        // The target's faces the extrusion modified. Non-destructive, so the target's tolerances are left alone
        var intersectOp = Failures.Get(TopoUtil.Boolean(BooleanKind.Common, [target], [extrusion]), () => "intersect");
        if (!intersectOp.Shape.SubShapes<Face>().Any())
            throw Failures.Expected(ModelingDiagnostics.ExtentNotReached,
                                    "The extrusion doesn't reach the target: it passes beside it or runs away from it.", shapes: target);
        var history = intersectOp.History;
        var modifiedTargetFaces = new List<Shape>();
        foreach (var targetFace in target.SubShapes<Face>())
        {
            var parts = history.Modified(targetFace).Select(m => (Shape)(Face)m).ToList();
            modifiedTargetFaces.AddRange(parts);
            if (parts.Count == 0)
                others.Add(targetFace);   // whole within the extrusion, or beside it
        }

        // Sewn into one shell per surface passed through, sorted by distance from the profile
        var sewn = TopoUtil.SewFaces(modifiedTargetFaces);
        var surfaces = TopoUtil.TopLevelShapes(sewn).Select(s =>
            s.IsFace() ? (IShape2D)(Face)s
            : s.IsShell() ? (Shell)s
            : throw Failures.Expected(ModelingDiagnostics.ExtrudeFailed,
                                     $"Where the extrusion meets the target it made a {TopoUtil.TypeName(s)}, not faces it could stop at.", shapes: s)).ToList();
        var reached = SurfaceReached(surfaces, profile, until == Until.Next);
        others.AddRange(surfaces.Where(o => !ReferenceEquals(o, reached)).Select(o => o.AsShape()));
        return reached;
    }

    // The one face of the target an extrusion ends on where it meets it, to be carried on: any of several in one surface. And which sides of its surface
    // may stop it: those the way leaves a body bounded by the surface through (true) or enters it (false), in the order they are met
    private static (Face Face, bool[] Sides) ReachedFace(Cells.Stop? stop, Shape target, Face profile, Face end, Flow flow, bool last)
    {
        var only = target.Faces() is { Count: 1 } one ? one[0] : (Face?)null;
        if (stop is null && only is { } lone)
            return (lone, Both(lone));
        if (stop is null)
            throw Failures.Expected(ModelingDiagnostics.ExtentNotReached, "The profile lies partly inside the target, so which of its faces to carry on isn't told. Give the face itself as the target.", shapes: target);
        // What was reached ends on the target, but for the profile, the far end and its sides, which run along the way
        var met = new List<Face>();
        using var measuring = WarningLog.Trying();
        foreach (var piece in stop.Free)
            foreach (var face in piece.Faces())
                if (!Cells.Lies(face, profile) && !Cells.Lies(face, end)
                    && target.Faces().Any(t => t.DistanceTo(face) <= 1e-6 && SameSurface(t, face)) && !RunsAlong(face))
                    met.Add(face);
        if (met.Count == 0 && only is { } missed)
            return (missed, Both(missed));
        if (met.Count == 0)
            throw Failures.Expected(ModelingDiagnostics.ExtentNotReached, "The extrusion doesn't reach the target: it passes beside it or runs away from it. To end on one of its faces carried on, give the face itself as the target.", shapes: target);
        if (met.Find(f => !CarriesOn(f)) is { IsEmpty: false } other)
            return (other, [false]);   // to be refused by its kind
        if (met.Skip(1).Any(f => !SameSurface(met[0], f)))
            throw Failures.Expected(ModelingDiagnostics.ExtentNotReached, "The profile meets faces of the target that don't lie in one surface, so which to carry on isn't told. Give the one to end on as the target.", shapes: target);
        if (met[0].TryGetPlane(out _))
            return (met[0], [false]);
        // Every face met is met from the one side of its surface, or which side to carry on isn't told
        var through = met.Select(f => (Out: Outward(f), Way: flow.Through(f))).Where(f => f.Way.Enters || f.Way.Leaves).ToList();
        var leaving = through.Select(f => f.Out == f.Way.Leaves).Distinct().ToList();
        if (leaving.Count != 1 || through.Any(f => f.Way.Enters && f.Way.Leaves))
            throw Failures.Expected(ModelingDiagnostics.ExtentNotReached, "The profile meets both sides of one round surface of the target, so which to carry on isn't told. Give something that covers the whole profile.", shapes: target);
        return (met[0], [leaving[0]]);

        // A face the way crosses only one way, as a groove's or half a rod's, is itself the side to carry on (decision 87203)
        bool[] Both(Face face) => face.TryGetPlane(out _) || !CarriesOn(face) ? [false]
            : flow.Through(face) is var way && way.Enters != way.Leaves ? [Outward(face) == way.Leaves] : [last, !last];

        // Whether a face is a side of the extrusion, which could only touch the target
        bool RunsAlong(Face face)
        {
            var way = (end.PositionAt(0.5, 0.5) - profile.PositionAt(0.5, 0.5)).Normalized();
            return new[] { 0.2, 0.5, 0.8 }.All(u => new[] { 0.2, 0.5, 0.8 }.All(v => Math.Abs(face.NormalAt(u, v).Dot(way)) < 1e-9));
        }
    }

    internal static bool SameSurface(Face a, Face b)
    {
        if (a.TryGetPlane(out var p))
            return b.TryGetPlane(out var q) && p.ZDirection.ToVector().Cross(q.ZDirection.ToVector()).Magnitude <= 1e-9 && Math.Abs((q.Origin - p.Origin).Dot(p.ZDirection.ToVector())) <= 1e-6;
        var (s, t) = (a.ToSurface().ValueOrFailure(), b.ToSurface().ValueOrFailure());
        bool OneAxis(Axis3D m, Axis3D n) => m.Direction.ToVector().Cross(n.Direction.ToVector()).Magnitude <= 1e-9 && (n.Origin - m.Origin).Cross(m.Direction.ToVector()).Magnitude <= 1e-6;
        if (s.TryGetCylinder(out var c))
            return t.TryGetCylinder(out var d) && Math.Abs(c.Radius - d.Radius) <= 1e-6 && OneAxis(c.Axis, d.Axis);
        if (s.TryGetSphere(out var e))
            return t.TryGetSphere(out var f) && Math.Abs(e.Radius - f.Radius) <= 1e-6 && e.CoordinateSystem.Origin.DistanceTo(f.CoordinateSystem.Origin) <= 1e-6;
        if (s.TryGetCone(out var g))
            return t.TryGetCone(out var h) && g.Apex.DistanceTo(h.Apex) <= 1e-6 && OneAxis(g.Axis, h.Axis) && Math.Abs(Math.Abs(g.SemiAngle.Radians) - Math.Abs(h.SemiAngle.Radians)) <= 1e-9;
        // Of any other surface: where points of the one lie on the other
        return new[] { 0.23, 0.5, 0.71 }.All(u => new[] { 0.31, 0.5, 0.83 }.All(v => b.PositionAt(u, v) is var p && (b.DistanceTo(p) > 1e-9 || a.DistanceTo(p) <= 1e-6)));
    }

    internal static bool CarriesOn(Face face) =>
        face.TryGetPlane(out _) || face.ToSurface().ValueOrFailure() is var s && (s.TryGetCylinder(out _) || s.TryGetSphere(out _) || s.TryGetCone(out _));

    // Whether a face of a cylinder, cone or sphere faces away from its axis or center
    private static bool Outward(Face face)
    {
        var (p, normal) = (face.PositionAt(0.5, 0.5), face.NormalAt(0.5, 0.5));
        var surface = face.ToSurface().ValueOrFailure();
        var from = surface.TryGetSphere(out var sphere) ? sphere.CoordinateSystem.Origin
            : surface.TryGetCylinder(out var cylinder) ? Foot(cylinder.Axis) : surface.TryGetCone(out var cone) ? Foot(cone.Axis) : throw new LayerFaultException("Only a round face has an outside.");
        return normal.Dot(p - from) > 0;

        Point3D Foot(Axis3D axis) => axis.Origin + axis.Direction.ToVector() * (p - axis.Origin).Dot(axis.Direction.ToVector());
    }

    // A face carried on past its edges, as far as an extrusion of the profile could need: all of its plane, cylinder, cone (to its tip) or sphere, and of a round one
    // only the side the way leaves the round body through (leaving) or enters it: a way that ends in a groove would else end at the groove's missing half
    private static Shape Extended(Face face, Face profile, Vector3D direction, double size, Flow flow, bool leaving)
    {
        var far = 100 * (size + face.BoxWithWarnings().Diagonal);
        if (face.TryGetPlane(out var plane))
        {
            // About where the profile's middle meets it
            var (d, n, c) = (direction.Normalized(), plane.ZDirection.ToVector(), profile.Center());
            if (Math.Abs(d.Dot(n)) < 1e-9)
                throw Failures.Expected(ModelingDiagnostics.ExtentNotReached, "The target's face runs along the extrusion, so carried on it still ends nothing.", shapes: face);
            return ShapeBuilders.RectangleFace(far, far, Frame3D.At(c + d * ((plane.Origin - c).Dot(n) / d.Dot(n)), plane.XDirection, plane.ZDirection));
        }
        var surface = face.ToSurface().ValueOrFailure();
        Solid whole;
        if (surface.TryGetCylinder(out var cylinder))
            whole = ShapeBuilders.CylinderSolid(cylinder.Radius, 2 * far, Frame3D.At(cylinder.Axis.Origin - cylinder.Axis.Direction.ToVector() * far, zDirection: cylinder.Axis.Direction.ToVector()));
        else if (surface.TryGetSphere(out var sphere))
            whole = ShapeBuilders.SphereSolid(sphere.Radius, Frame3D.At(sphere.CoordinateSystem.Origin));
        else if (surface.TryGetCone(out var cone))
        {
            // The side of the tip the face is on
            var axis = cone.Axis.Direction.ToVector();
            var out_ = axis * Math.Sign((face.PositionAt(0.5, 0.5) - cone.Apex).Dot(axis));
            whole = ShapeBuilders.ConeSolid(0, far * Math.Tan(Math.Abs(cone.SemiAngle.Radians)), far, Frame3D.At(cone.Apex, zDirection: out_));
        }
        else
            throw Failures.Expected(ModelingDiagnostics.ExtentNotReached, $"The target's face is a {face.GeometryKind} surface, which isn't carried on past its edges: only planes, cylinders, cones and spheres are. "
                                    + "Extrude up to something that covers the whole profile.", shapes: face);
        var side = flow.Half(whole.Faces().First(f => !f.TryGetPlane(out _)), leaving);
        return side.Count > 0 ? side.Count == 1 ? side[0] : TopoUtil.MakeCompound([.. side.Select(f => (Shape)f)])
            : throw Failures.Expected(ModelingDiagnostics.ExtentNotReached, "The target's face runs along the extrusion, or away from it, so carried on it still ends nothing.", shapes: face);
    }

    // The piece of an extrusion that holds the profile once split by the surface that stops it
    private static Solid PieceStoppedAt(Solid extrusion, Shape limit, Face profile, out List<Solid> parts)
    {
        // 4: split the extrusion by that surface
        var pieces = extrusion.Split(limit, Keep.All);
        parts = [.. pieces.Select(p => (Solid)p)];
        if (pieces.Count < 2)
            throw Failures.Expected(ModelingDiagnostics.ExtentNotReached,
                                    "The surface the extrusion reaches doesn't cut it: the profile lies in it, or only touches it.", shapes: limit);

        // 5: the profile is the extrusion's own base face and survives the split, so return the piece that holds it, its
        // record the extrusion's then the split's
        foreach (var piece in pieces)
            if (piece.Faces().Any(f => f.IsSame(profile)))
                return ((Solid)piece).AfterSteps([extrusion]);
        // A kernel that never writes its inputs (Kerf) gives the extrusion a copy of a profile it has to add pcurves
        // to, so then the piece holding the profile is found by place: the face at the profile's centre, of its area
        var center = profile.Center();
        foreach (var piece in pieces)
            if (piece.Faces().Any(f => Math.Abs(f.Area - profile.Area) <= Constants.Tolerance * Math.Max(1, profile.Area)
                                       && (f.Center() - center).Magnitude <= Constants.Tolerance))
                return ((Solid)piece).AfterSteps([extrusion]);
        throw Failures.Expected(ModelingDiagnostics.ExtrudeFailed, "The extrusion up to the target is empty: no piece of it holds the profile.", shapes: profile);
    }

    /// <summary>
    /// The surface nearest the profile, or the one farthest. An exact distance to a surface bounded by intersection curves
    /// is costly (300 ms in Bento's example), and usually the surfaces are clearly apart along the extrusion, so the exact
    /// distances are only taken if bounds can't settle it: a surface is at least as far as its box, and at most as far as
    /// its nearest vertex.
    /// </summary>
    private static IShape2D SurfaceReached(List<IShape2D> surfaces, Face profile, bool nearest)
    {
        if (surfaces.Count == 1)
            return surfaces[0];
        var profileBox = profile.BoxWithWarnings();
        var bounds = surfaces.Select(s => (Surface: s,
                                           Least: GapBetween(s.BoxWithWarnings(), profileBox),
                                           Most: s.Vertices().Select(v => v.DistanceTo(profile)).DefaultIfEmpty(double.PositiveInfinity).Min())).ToList();
        foreach (var candidate in bounds)
        {
            var clear = bounds.All(other => ReferenceEquals(other.Surface, candidate.Surface)
                                            || (nearest ? candidate.Most + Constants.Tolerance < other.Least
                                                        : other.Most + Constants.Tolerance < candidate.Least));
            if (clear)
                return candidate.Surface;
        }
        var sorted = surfaces.OrderBy(s => s.DistanceTo(profile)).ToList();
        return nearest ? sorted[0] : sorted[^1];
    }

    private static double GapBetween(in BoundingBox a, in BoundingBox b)
    {
        double x = Math.Max(0, Math.Max(a.Minimum.X - b.Maximum.X, b.Minimum.X - a.Maximum.X));
        double y = Math.Max(0, Math.Max(a.Minimum.Y - b.Maximum.Y, b.Minimum.Y - a.Maximum.Y));
        double z = Math.Max(0, Math.Max(a.Minimum.Z - b.Maximum.Z, b.Minimum.Z - a.Maximum.Z));
        return Math.Sqrt(x * x + y * y + z * z);
    }
}
