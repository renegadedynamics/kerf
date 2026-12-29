// Copyright (c) 2026 The Kerf Contributors. LGPL 2.1 with the Open CASCADE exception (see LICENSE).

using System.Globalization;
using Kerf.Booleans;
using Kerf.Engine;
using Kerf.Engine.Booleans;
using Kerf.Engine.Booleans.Data;
using Kerf.Engine.Classification;
using Kerf.Engine.Construction.Api;
using Kerf.Engine.Foundation;
using Kerf.Engine.Geometry.Api;
using Kerf.Engine.Intersection.Tools;
using Kerf.Engine.Topology;
using Kerf.Engine.Topology.Adaptors;
using Kerf.Engine.Topology.Brep;
using Kerf.Engine.Topology.Tools;
using Kerf.Fillets;
using Kerf.Geometry;
using Kerf.Measurement;
using Kerf.Topology;

namespace Kerf.Offsets;

/// <summary>
/// Whether a shape whose faces have been moved (<c>OffsetFaces</c>) crosses or touches itself where it didn't before
/// (decision 3737): the validity check looks at each face by itself and never at two together, so a pocket's floor moved
/// out through a plate's bottom was valid, with a volume that counts the part past the bottom as taken away.
/// </summary>
/// <remarks>
/// <para>Two faces of the moved solid are asked where at least one of them changed (it moved, a round was put back on it, or it
/// has an edge with a face that did) and their boxes, true bounds, meet. Two that share no vertex must lie further apart than
/// their tolerances, by the kernel's proved distance; two that share one are always 0 apart, so they are asked of the
/// Booleans' self-interference check (<see cref="CheckerSI"/>), which knows what they share. A changed face is asked of itself
/// too. Every face of the moved solid is asked against every one of the shape's other solids whose box its own meets, and
/// where no two faces meet, whether either solid lies inside the other.</para>
/// <para>What the shape did before it was moved isn't the move's doing. Two faces that already met are refused only if they now
/// cross and didn't; where they still meet no more than they did, a warning says that they do. Two solids that already met (a
/// part standing on another) are refused where they share a volume they didn't, by their Boolean. Whatever can't be
/// decided is a warning, <c>offset.unverified</c>, naming the faces.</para>
/// </remarks>
internal static class MovedFacesMeet
{
    /// <summary>How two faces of a shape lie, beyond the edges and vertices they share.</summary>
    internal enum Meeting { Apart, Unknown, Touching, Crossing }

    /// <summary>The error for a shape that now meets itself, or the warning for one that couldn't be told, or null.</summary>
    /// <param name="input">The shape before.</param>
    /// <param name="moving">The solid of it whose faces moved.</param>
    /// <param name="moved">Those faces.</param>
    /// <param name="distance">How far they moved.</param>
    /// <param name="result">The moved solid.</param>
    /// <param name="history">The history from <paramref name="moving"/> to <paramref name="result"/>.</param>
    /// <param name="cancellationToken">Stops the check.</param>
    /// <param name="limits">Whether an error is to carry how far the faces can go, by the distances between them: true but for
    /// features that open, close or slide past each other on the way, which the caller tries.</param>
    /// <param name="quick">For a draft: two faces with no corner in common that no cheap proof parts are asked of the Booleans' check alone, not their
    /// distance, which can take tens of seconds; and two that met before and still do are nothing to tell.</param>
    public static Diagnostic? Problem(Shape input, Solid moving, Face[] moved, double distance, Shape result, ShapeHistory history,
                                      CancellationToken cancellationToken, bool limits = true, bool quick = false)
    {
        // Each face of the result, with the face of the solid it was
        Face[] before = [.. moving.AllFaces()], after = [.. result.AllFaces()];
        var was = new Dictionary<Shape, Face>(ShapeComparer<Shape>.Same);
        foreach (Face face in before)
        {
            foreach (Shape made in history.Modified(face).Concat(history.Generated(face)))
            {
                if (made.Type == ShapeKind.Face)
                {
                    was.TryAdd(made, face);
                }
            }
        }
        foreach (Face face in after)
        {
            if (!was.ContainsKey(face) && before.FirstOrDefault(f => f.IsSame(face)) is { IsDefault: false } itself)
            {
                was.Add(face, itself);
            }
        }

        Face? Was(Face face) => was.TryGetValue(face, out Face f) ? f : null;
        bool IsMoved(Face face) => Was(face) is { } f && moved.Any(m => m.IsSame(f));

        // The faces that changed: those moved, those with no face before, those a round was put back as, and those sharing a vertex
        // with one of these, before or after. Any other lies on the surface it lay on, between edges with faces that do too
        var first = after.Where(f => IsMoved(f) || Was(f) is not { } w || !history.Modified(w).Any(m => m.IsSame(f)) && !w.IsSame(f)).ToList();
        var roots = new HashSet<Shape>(first.SelectMany(static f => f.AllVertices()).Select(static v => (Shape)v)
                                            .Concat(first.Select(Was).OfType<Face>().Concat(moved).SelectMany(static f => f.AllVertices()).Select(static v => (Shape)v)),
                                       ShapeComparer<Shape>.Same);
        bool[] changed = [.. after.Select(f => f.AllVertices().Any(v => roots.Contains(v)) || Was(f) is { } w && w.AllVertices().Any(v => roots.Contains(v)))];

        Diagnostic? unsure = null;
        var found = new List<(Face A, Face B)>();
        BoundingBox[] boxes = [.. after.Select(BoxOf)];
        for (int i = 0; i < after.Length; i++)
        {
            Cancellation.ThrowIfRequested(cancellationToken);
            for (int j = i; j < after.Length; j++)
            {
                if (!(changed[i] || changed[j]) || i != j && !boxes[i].Intersects(boxes[j]))
                {
                    continue;
                }
                Meeting now = i == j ? Itself(after[i]) : Between(after[i], after[j], quick);
                if (now == Meeting.Apart)
                {
                    continue;
                }
                Meeting then = Was(after[i]) is { } a && Was(after[j]) is { } b ? a.IsSame(b) ? Itself(a) : Between(a, b, quick) : Meeting.Apart;
                if (then == Meeting.Apart && i != j && Was(after[i]) is { } one && Was(after[j]) is { } two && !one.IsSame(two)
                    && SharesVertex(one, two) && !SharesVertex(after[i], after[j]))
                {
                    // They met at a vertex they shared, and meet still, at a vertex each
                    then = Meeting.Touching;
                }
                if (now > then && now != Meeting.Unknown && then != Meeting.Unknown)
                {
                    found.Add(changed[i] && !changed[j] || IsMoved(after[i]) && !IsMoved(after[j]) ? (after[i], after[j]) : (after[j], after[i]));
                }
                else if (!quick || now == Meeting.Unknown || then == Meeting.Unknown)
                {
                    unsure ??= Unsure(then == now && now != Meeting.Unknown
                                          ? "two of its faces met before they were moved, and still do"
                                          : "whether two of its faces meet couldn't be decided", [after[i], after[j]]);
                }
            }
        }
        List<(Face A, Face B)> pinched = Pinched(result, out (Face A, Face B)? joined);
        if (joined is { } near)
        {
            unsure ??= Unsure("whether two of its faces meet couldn't be decided", [near.A, near.B]);
        }
        if (pinched.Count > 0)
        {
            List<(Face A, Face B)> already = Pinched(moving, out _);
            found.AddRange(pinched.Where(p => !(Was(p.A) is { } a && Was(p.B) is { } b && already.Any(q => q.A.IsSame(a) && q.B.IsSame(b) || q.A.IsSame(b) && q.B.IsSame(a)))));
        }
        var refusals = new List<Diagnostic>();
        if (found.Count > 0)
        {
            refusals.Add(Refused(found, moving, Was, moved, distance, limits));
        }

        // The shape's other solids, every one: how far the faces can go is known only where it is for each they reach
        foreach (Solid other in input.AllSolids())
        {
            if (!other.IsSame(moving) && WithSolid(moving, moved, distance, result, other, Was, limits, ref unsure) is { } met)
            {
                refusals.Add(met);
            }
        }
        if (refusals.Count > 0)
        {
            return refusals.MinBy(static r => r.Values.IsDefaultOrEmpty ? double.NegativeInfinity : r.Values[0].Value);
        }
        return unsure;
    }

    private static Diagnostic Unsure(string why, IEnumerable<Face> faces) =>
        Diagnostic.Warning(OffsetDiagnostics.Unverified, $"The faces' offset couldn't be checked for whether it passes through itself: {why}.").WithShapes([.. faces.Select(static f => (Shape)f)]);

    // The moved solid against another of the shape's
    private static Diagnostic? WithSolid(Solid moving, Face[] moved, double distance, Shape result, Solid other, Func<Face, Face?> was, bool limits, ref Diagnostic? unsure)
    {
        List<(Face A, Face B)> now = Meetings(result, other, out bool unknown);
        bool? inside = now.Count > 0 ? false : Inside(result, other);
        if (now.Count == 0 && inside == false && !unknown)
        {
            return null;
        }
        bool met = Meetings(moving, other, out bool unknownBefore).Count > 0 || unknownBefore || Inside(moving, other) != false;
        if (!met && now.Count == 0 && inside == false)
        {
            // Apart before, and now too near to tell
            unsure ??= Unsure("whether it meets another solid of the shape couldn't be decided", [.. other.AllFaces().Take(1)]);
            return null;
        }
        if (!met && inside is { } proved)
        {
            return proved
                ? FacesMeet(distance, "one of the shape's solids then lies inside another", [moved[0], .. other.AllFaces().Take(1)])
                : Refused([.. now], moving, was, moved, distance, limits);
        }
        // They met before (one stands on the other), or whether they do isn't known: by the volume they share
        double? shared = Shared(result, other), sharedBefore = Shared(moving, other);
        if (shared is not { } v || sharedBefore is not { } w)
        {
            unsure ??= Unsure("whether it shares a volume with another solid of the shape couldn't be decided", [.. other.AllFaces().Take(1)]);
            return null;
        }
        return v > w * (1 + 1e-6) + 1e-12
            ? FacesMeet(distance, $"the solid then goes into another of the shape's, sharing a volume of {Number(v)} with it", now.Count > 0 ? [was(now[0].A) ?? now[0].A, now[0].B] : [moved[0], .. other.AllFaces().Take(1)])
            : null;
    }

    // The faces of one solid and of another that meet
    private static List<(Face A, Face B)> Meetings(Shape one, Shape two, out bool unknown)
    {
        unknown = false;
        var met = new List<(Face A, Face B)>();
        (Face Face, BoundingBox Box)[] twos = [.. two.AllFaces().Select(static f => (f, BoxOf(f)))];
        foreach (Face a in one.AllFaces())
        {
            BoundingBox box = BoxOf(a);
            foreach ((Face b, BoundingBox other) in twos)
            {
                if (!box.Intersects(other))
                {
                    continue;
                }
                Meeting meeting = SharesVertex(a, b) ? Meeting.Touching : Between(a, b);
                unknown |= meeting == Meeting.Unknown;
                if (meeting > Meeting.Unknown)
                {
                    met.Add((a, b));
                }
            }
        }
        return met;
    }

    // Whether one of two solids whose faces don't meet lies inside the other: by a vertex of each of its shells
    private static bool? Inside(Shape one, Shape two)
    {
        try
        {
            return VertexIn(one, two) || VertexIn(two, one);
        }
        catch (Exception e) when (e is UndecidedPointException || Refusal.IsFailure(e))
        {
            return null;
        }
        static bool VertexIn(Shape inner, Shape outer)
        {
            BoundingBox box = outer.BoundsOrThrow(optimal: false);
            return inner.AllShells().Any(s => s.AllVertices() is { Length: > 0 } v && box.Contains(v[0].Point)
                                              && KeptClassifiers.Decided(outer, v[0].Point, Tolerances.Linear) == Containment.In);
        }
    }

    // The volume two solids share, by their Boolean; null where it failed
    private static double? Shared(Shape one, Shape two)
    {
        try
        {
            return one.Intersect(two).TryGetValue(out ShapeWithHistory<Shape>? common)
                ? common.Shape.IsDefault || common.Shape.AllSolids().Length == 0 ? 0 : Math.Abs(MeasureOperations.IntegrateVolumeOrThrow(common.Shape, new MassOptions { Tolerance = 1e-9 }))
                : null;
        }
        catch (Exception e) when (Refusal.IsFailure(e) || ExpectedFailures.Is(e))
        {
            return null;
        }
    }

    internal static bool SharesVertex(Shape a, Shape b)
    {
        var vertices = b.AllVertices();
        return a.AllVertices().Any(v => vertices.Any(w => w.IsSame(v)));
    }

    internal static BoundingBox BoxOf(Face face) => OffsetReach.Crossings.BoxOf(face, new FaceSurfaceAdaptor(face), Math.Max(Tolerances.Linear, Tool.Tolerance(face)));

    /// <summary>How two faces lie beyond what they share.</summary>
    internal static Meeting Between(Face a, Face b, bool quick = false)
    {
        if (SharesVertex(a, b))
        {
            return Interfering([a, b]);
        }
        double reach = Tool.Tolerance(a) + Tool.Tolerance(b);
        try
        {
            if (Apart(a, b, reach) || FacesApart.Proved(a, b, reach))
            {
                return Meeting.Apart;
            }
            if (quick)
            {
                return Interfering([a, b]);
            }
            Result<DistanceResult> between = MeasureOperations.DistanceBetween(a, b);
            if (!between.TryGetValue(out DistanceResult? d))
            {
                return Meeting.Unknown;
            }
            if (d.Value <= reach)
            {
                return Interfering([a, b]) == Meeting.Crossing ? Meeting.Crossing : d.Value > Contact ? Meeting.Unknown : Meeting.Touching;
            }
            // Points that far apart were found, and no nearer ones; where a search wasn't finished, a plane between them proves it
            return !between.Diagnostics.Any(x => x.Code == MeasurementDiagnostics.DistanceUnproven && x.Values.Any(v => v.Name == "lower" && v.Value <= reach))
                   || ApartAcross(a, b, d.Solutions[0].PointOnA, d.Solutions[0].PointOnB, reach)
                ? Meeting.Apart
                : Meeting.Unknown;
        }
        catch (Exception e) when (e is UndecidedPointException || Refusal.IsFailure(e) || ExpectedFailures.Is(e))
        {
            return Meeting.Unknown;
        }
    }

    // Whether a plane parallel to a flat face of the two, or square to the way between their middles, has one either side, past
    // their tolerances: proved, and far cheaper than their distance where they come near each other
    private static bool Apart(Face a, Face b, double reach)
    {
        BoundingBox ofA = a.BoundsOrThrow(optimal: false), ofB = b.BoundsOrThrow(optimal: false);
        if (ofA.IsEmpty || ofB.IsEmpty)
        {
            return false;
        }
        Point3D midA = Middle(ofA), midB = Middle(ofB);
        foreach ((Face flat, Face other, Point3D middle) in new[] { (a, b, midB), (b, a, midA) })
        {
            var surface = new FaceSurfaceAdaptor(flat);
            if (surface.GetType() == SurfaceKind.Plane)
            {
                Plane3D plane = surface.Plane();
                var normal = new Vector3D(plane.CoordinateSystem.XDirection.Cross(plane.CoordinateSystem.YDirection));
                if (new Vector3D(plane.Origin, middle).Dot(normal) < 0)
                {
                    normal = normal * -1;
                }
                if (Beyond(other, plane.Origin + normal * (2 * reach), normal))
                {
                    return true;
                }
            }
        }
        if (Clear(a, b, midB, reach) || Clear(b, a, midA, reach))
        {
            return true;
        }
        var way = new Vector3D(midA, midB);
        Vector3D? axisA = Axis(a), axisB = Axis(b);
        if (axisA is { } axis && axisB is { } same && axis.Cross(same).Magnitude < 1e-9)
        {
            way -= axis * way.Dot(axis);
        }
        if (!(way.Magnitude > reach))
        {
            return false;
        }
        way = way / way.Magnitude;
        double top = Furthest(a, way, midA), bottom = -Furthest(b, way * -1, midA);
        return bottom - top > 2 * reach;

        static Point3D Middle(BoundingBox box) => box.Minimum + 0.5 * new Vector3D(box.Minimum, box.Maximum);
        static Vector3D? Axis(Face face)
        {
            var surface = new FaceSurfaceAdaptor(face);
            return surface.GetType() switch
            {
                SurfaceKind.Cylinder => new Vector3D(surface.Cylinder().Axis.Direction),
                SurfaceKind.Cone => new Vector3D(surface.Cone().Axis.Direction),
                SurfaceKind.Torus => new Vector3D(surface.Torus().Axis.Direction),
                _ => null,
            };
        }
    }

    // Whether the other face lies wholly inside or wholly outside the cylinder, cone or sphere a face is on, past their tolerances:
    // proved, by its box about the axis, and the only cheap proof where a wall goes round the other face and no plane parts them.
    // How far a point is off the surface, signed, changes no faster than the point moves, and is greatest at a corner of the box
    private static bool Clear(Face round, Face other, Point3D middle, double reach)
    {
        var surface = new FaceSurfaceAdaptor(round);
        (CoordinateSystem frame, double radius, double angle, bool ball) = surface.GetType() switch
        {
            SurfaceKind.Cylinder => (surface.Cylinder().CoordinateSystem, surface.Cylinder().Radius, 0.0, false),
            SurfaceKind.Cone => (surface.Cone().CoordinateSystem, surface.Cone().ReferenceRadius, surface.Cone().SemiAngle.Radians, false),
            SurfaceKind.Sphere => (surface.Sphere().CoordinateSystem, surface.Sphere().Radius, 0.0, true),
            _ => (default, double.NaN, 0.0, false),
        };
        if (double.IsNaN(radius))
        {
            return false;
        }
        var axis = new Vector3D(frame.ZDirection);
        // The box turned to lie along the other face where it is flat, or else towards it, for the tightest
        var towards = new FaceSurfaceAdaptor(other) is var its && its.GetType() == SurfaceKind.Plane
            ? new Vector3D(its.Plane().CoordinateSystem.XDirection.Cross(its.Plane().CoordinateSystem.YDirection)) : new Vector3D(frame.Origin, middle);
        towards -= axis * towards.Dot(axis);
        if (!(towards.Magnitude > 1e-6))
        {
            towards = new Vector3D(frame.XDirection);
        }
        Transform3D turn = Turning(axis, frame.Origin);
        Vector3D x = towards.Transformed(turn);
        turn = Transform3D.Rotation(Axis3D.ZAxis, Angle.FromRadians(-Math.Atan2(x.Y, x.X))) * turn;
        BoundingBox box = ((Shape)other).Moved(turn).BoundsOrThrow(optimal: false);
        // A cone's face, all of it, on the side of the apex its radius is given for
        if (box.IsEmpty || angle != 0 && ((Shape)round).Moved(turn).BoundsOrThrow(optimal: false) is var own
                                         && !(radius + Math.Min(own.Minimum.Z * Math.Tan(angle), own.Maximum.Z * Math.Tan(angle)) >= 0))
        {
            return false;
        }
        (double x0, double y0, double z0) = (Nearest(box.Minimum.X, box.Maximum.X), Nearest(box.Minimum.Y, box.Maximum.Y), ball ? Nearest(box.Minimum.Z, box.Maximum.Z) : 0);
        (double x1, double y1, double z1) = (Furthest(box.Minimum.X, box.Maximum.X), Furthest(box.Minimum.Y, box.Maximum.Y), ball ? Furthest(box.Minimum.Z, box.Maximum.Z) : 0);
        double near = Math.Sqrt(x0 * x0 + y0 * y0 + z0 * z0), far = Math.Sqrt(x1 * x1 + y1 * y1 + z1 * z1);
        (double sin, double cos) = Math.SinCos(angle);
        double low = box.Minimum.Z * sin, high = box.Maximum.Z * sin;
        double least = (near - radius) * cos - Math.Max(low, high), most = (far - radius) * cos - Math.Min(low, high);
        return least > 2 * reach || most < -2 * reach || Within(p =>
        {
            var from = new Vector3D(frame.Origin, p);
            double z = from.Dot(axis);
            return ((ball ? from : from - axis * z).Magnitude - radius) * cos - (ball ? 0 : z * sin);
        }, other, -2 * reach);

        static double Nearest(double from, double to) => from > 0 ? from : to < 0 ? -to : 0;
        static double Furthest(double from, double to) => Math.Max(Math.Abs(from), Math.Abs(to));
    }

    // Whether a function that changes no faster than its point moves, and is no more between two points of a line than at the higher of them, is
    // below a limit all over a face: one made of straight lines between its edges, so by its edges, and those by points of them. It proves a
    // slanting bore's wall inside the round wall about it, which no box does, and their distance takes seconds to
    private static bool Within(Func<Point3D, double> off, Face face, double limit)
    {
        if (new FaceSurfaceAdaptor(face).GetType() is not (SurfaceKind.Plane or SurfaceKind.Cylinder or SurfaceKind.Cone))
        {
            return false;
        }
        foreach (Edge edge in face.AllEdges())
        {
            double room = limit - Tool.Tolerance(edge);
            if (edge.IsDegenerate)
            {
                if (edge.AllVertices().Any(v => !(off(v.Point) < room - Tool.Tolerance(v))))
                {
                    return false;
                }
                continue;
            }
            var curve = new EdgeCurveAdaptor(edge);
            double first = curve.FirstParameter(), last = curve.LastParameter();
            int parts = 1;
            switch (curve.GetType())
            {
                case CurveKind.Line:
                    break;
                case CurveKind.Circle or CurveKind.Ellipse:
                    // Between two points of it, it strays from the line by no more than its greatest second derivative times the square of the way over 8
                    parts = 64;
                    double most = curve.GetType() == CurveKind.Circle ? curve.Circle().Radius : curve.Ellipse().MajorRadius, step = (last - first) / parts;
                    room -= most * step * step / 8;
                    break;
                case CurveKind.BSplineCurve when curve.BSpline() is { } spline:
                    // It lies within its poles
                    if (spline.ControlPoints.Any(p => !(off(p) < room)))
                    {
                        return false;
                    }
                    continue;
                default:
                    return false;
            }
            for (int i = 0; i <= parts; i++)
            {
                if (!(off(curve.Value(first + (last - first) * i / parts)) < room))
                {
                    return false;
                }
            }
        }
        return true;
    }

    // How far a face reaches at most along a way from a point, by its box turned that way; a torus's by its
    // whole turn, over the part of its tube the face has
    private static double Furthest(Face face, Vector3D way, Point3D from)
    {
        var surface = new FaceSurfaceAdaptor(face);
        if (surface.GetType() == SurfaceKind.Torus)
        {
            Torus3D ring = surface.Torus();
            double along = way.Dot(new Vector3D(ring.Axis.Direction));
            return new Vector3D(from, ring.Origin).Dot(way) + Tube() + Tool.Tolerance(face);

            double Tube()
            {
                double across = Math.Sqrt(Math.Max(0, 1 - along * along));
                BrepTools.ReachedUVBounds(face, out _, out _, out double first, out double last);
                double At(double v) => across * (ring.MajorRadius + ring.MinorRadius * Math.Cos(v)) + along * ring.MinorRadius * Math.Sin(v);
                double top = Math.Atan2(along, across);
                top += Math.Ceiling((first - top) / (2 * Math.PI)) * 2 * Math.PI;
                return top <= last ? At(top) : Math.Max(At(first), At(last));
            }
        }
        return ((Face)((Shape)face).Moved(Turning(way, from))).BoundsOrThrow(optimal: false).Maximum.Z;
    }

    // Whether two faces lie either side of a plane halfway between their nearest points, square to the way between them
    private static bool ApartAcross(Face a, Face b, Point3D onA, Point3D onB, double reach)
    {
        var way = new Vector3D(onA, onB);
        double gap = way.Magnitude;
        way = way / gap;
        Point3D middle = onA + way * (gap / 2);
        return gap > 4 * reach && Beyond(b, middle + way * reach, way) && Beyond(a, middle + way * -reach, way * -1);
    }

    // Whether the whole of a face, proved, lies past the plane through a point, the way given
    private static bool Beyond(Face face, Point3D at, Vector3D way)
    {
        if (new FaceSurfaceAdaptor(face).GetType() == SurfaceKind.Torus)
        {
            return Furthest(face, way * -1, at) <= 0;
        }
        const double far = 1e100;
        Shape turned = ((Shape)face).Moved(Turning(way * -1, at));
        var limit = new BoundingBox(new Point3D(-far, -far, -far), new Point3D(far, far, 0));
        return ProvedBoxes.Within(ProvedBoxes.Enclosing(turned, limit), limit);
    }

    // The move that takes a point to the origin and a way from it to Z
    private static Transform3D Turning(Vector3D way, Point3D from) =>
        Transform3D.Rotation(new Direction3D(way), Direction3D.UnitZ) * Transform3D.Translation(from, new Point3D(0, 0, 0));

    /// <summary>Whether a face meets itself.</summary>
    internal static Meeting Itself(Face face) => Interfering([face]);

    // By the Booleans' self-interference check, on a compound of the faces, so that what they share is known to it
    private static Meeting Interfering(Face[] faces) => Interfering(faces, amongMany: false, out _);

    /// <summary>How any two faces of a whole shape meet, at worst, and the sub-shapes that do (decision 88806): as for two, but
    /// each pair found is judged by its own two faces.</summary>
    internal static Meeting Among(Face[] faces, out Shape[] where) => Interfering(faces, amongMany: true, out where);

    private static Meeting Interfering(Face[] faces, bool amongMany, out Shape[] where)
    {
        where = [];
        // The curves the check fits are its own, and a crossing counts only where the faces hold it, so a fit past its tolerance is
        // no fault of the result's; a check that fails decides nothing
        using InexactFits.Scope fits = InexactFits.Watch();
        try
        {
            return Interfered(faces, amongMany, ref where);
        }
        catch (Exception e) when (ExpectedFailures.Is(e) || Refusal.IsFailure(e))
        {
            return Meeting.Unknown;
        }
    }

    private static Meeting Interfered(Face[] faces, bool amongMany, ref Shape[] where)
    {
        var builder = new BrepBuilder();
        var compound = new Compound();
        builder.MakeCompound(ref compound);
        foreach (Face face in faces)
        {
            builder.Add(compound, face);
        }
        var arguments = new NCollection_List<Shape>();
        arguments.Append(compound);
        var checker = new CheckerSI();
        checker.SetArguments(arguments);
        checker.SetLevelOfCheck(5);
        checker.Perform();
        if (checker.HasErrors)
        {
            return Meeting.Unknown;
        }
        DS ds = checker.DS();
        Meeting worst = Meeting.Apart;
        for (var pairs = new MapOfPair.Iterator(ds.Interferences()); pairs.More(); pairs.Next())
        {
            pairs.Value().Indices(out int one, out int two);
            if (ds.IsNewShape(one) || ds.IsNewShape(two))
            {
                continue;
            }
            Meeting here = ds.Shape(one).Type != ShapeKind.Face || ds.Shape(two).Type != ShapeKind.Face
                ? ApartAtContact(ds, one, two) > Contact ? Meeting.Unknown : Meeting.Touching
                : Crossed(ds, one, two, amongMany ? [.. new[] { one, two }.Distinct().Select(i => faces.First(f => f.IsSame(ds.Shape(i))))] : faces);
            if (here > worst)
            {
                worst = here;
                where = [ds.Shape(one), ds.Shape(two)];
            }
            if (worst == Meeting.Crossing)
            {
                return worst;
            }
        }
        return worst;
    }

    // How near geometry must come to be a contact, and not only within tolerances of one: nearer than the tolerances the
    // faces may or may not meet, which is said, not refused
    private const double Contact = 0.1 * Tolerances.Linear;

    // How far apart the curves, surfaces and points of two shapes lie where the check found them within their tolerances; 0 where
    // that isn't known
    private static double ApartAtContact(DS ds, int one, int two)
    {
        Shape a = ds.Shape(one), b = ds.Shape(two);
        if (a.Type == ShapeKind.Edge && b.Type == ShapeKind.Edge)
        {
            double least = double.PositiveInfinity;
            foreach (InterfEE met in ds.InterfEE())
            {
                met.Indices(out int first, out int second);
                if (Math.Min(first, second) != Math.Min(one, two) || Math.Max(first, second) != Math.Max(one, two))
                {
                    continue;
                }
                CommonPrt part = met.CommonPart();
                part.Range1(out double from, out double to);
                Point3D at = new EdgeCurveAdaptor(part.Edge1()).Value(part.Type() == ShapeKind.Vertex ? part.VertexParameter1() : (from + to) / 2);
                least = Math.Min(least, new ProjectPointOnCurve(at, Tool.Curve(part.Edge2(), out _, out _)!) is { } foot && foot.NbPoints() > 0 ? foot.LowerDistance() : 0);
            }
            return double.IsInfinity(least) ? 0 : least;
        }
        return !SharesVertex(a, b) && MeasureOperations.DistanceBetween(a, b).TryGetValue(out DistanceResult? d) ? d.Value : 0;
    }

    // The least distance from points of a face to another said to run along it, square to the other and over it; 0 where no point is
    private static double ApartAlong(Face one, Face two)
    {
        if (Tool.Surface(one) is not { } surface || Tool.Surface(two) is not { } other)
        {
            return 0;
        }
        BrepTools.UVBounds(one, out double u0, out double u1, out double v0, out double v1);
        double least = double.PositiveInfinity;
        for (int i = 0; i < 25; i++)
        {
            Point3D p = surface.Value(u0 + (u1 - u0) * (i % 5 + 0.5) / 5, v0 + (v1 - v0) * (i / 5 + 0.5) / 5);
            var project = new ProjectPointOnSurface(p, other);
            if (project.IsDone && project.NbPoints() > 0 && project.LowerDistance() < least
                && LooseFaces.IsOn(one, p, Tolerances.Linear) == true && LooseFaces.IsOn(two, project.NearestPoint(), Tolerances.Linear) == true)
            {
                least = project.LowerDistance();
            }
        }
        return double.IsInfinity(least) ? 0 : least;
    }

    // Whether two faces said to cross do so away from the edges they share: two faces of splines that meet at an edge are cut
    // along it by a curve fitted near it, which the check doesn't know for the edge. A curve that leaves those edges counts
    // where a point of it is on both faces
    private static Meeting Crossed(DS ds, int one, int two, Face[] faces)
    {
        var curves = new List<(Curve3D Curve, double First, double Last)>();
        if (one == two)
        {
            var itself = new FaceSelfIntersect();
            itself.SetFace(faces.Single(f => f.IsSame(ds.Shape(one))));
            itself.Perform();
            foreach (IntersectionCurve line in itself.Lines())
            {
                if (line.Curve() is { } curve)
                {
                    curves.Add((curve, curve.FirstParameter, curve.LastParameter));
                }
            }
        }
        else
        {
            foreach (InterfFF pair in ds.InterfFF())
            {
                pair.Indices(out int a, out int b);
                if (Math.Min(a, b) != Math.Min(one, two) || Math.Max(a, b) != Math.Max(one, two))
                {
                    continue;
                }
                if (pair.TangentFaces())
                {
                    return ApartAlong(faces[0], faces[^1]) > Contact ? Meeting.Unknown : Meeting.Crossing;
                }
                foreach (SectionCurve section in pair.Curves())
                {
                    foreach (PaveBlock block in section.PaveBlocks())
                    {
                        block.Range(out double first, out double last);
                        if (section.Curve().Curve() is { } curve)
                        {
                            curves.Add((curve, first, last));
                        }
                    }
                }
            }
        }
        Edge[] shared = [.. faces[0].AllEdges().Where(e => !e.IsDegenerate && faces[^1].AllEdges().Any(f => f.IsSame(e)))];
        Vertex[] corners = [.. faces[0].AllVertices().Where(v => faces[^1].AllVertices().Any(w => w.IsSame(v)))];
        foreach ((Curve3D curve, double first, double last) in curves)
        {
            for (int i = 1; i < 16; i++)
            {
                Point3D p = curve.Value(first + (last - first) * i / 16);
                if (corners.All(v => v.Point.DistanceTo(p) > OffShared) && shared.All(e => Off(e, p))
                    && faces.All(f => LooseFaces.IsOn(f, p, 10 * Tolerances.Linear) != false))
                {
                    return Meeting.Crossing;
                }
            }
        }
        return Meeting.Apart;

        static bool Off(Edge edge, Point3D point) =>
            !MeasureOperations.DistanceBetween(edge, new MakeVertex(point).Vertex()).TryGetValue(out DistanceResult? d) || d.Value > OffShared;
    }

    // How far a curve two faces are cut along must leave the edges they share to be a crossing and not those edges
    private const double OffShared = 1e-5;

    // The pairs of faces that meet at a vertex or along an edge and nowhere round it from one to the other: a solid that touches
    // itself there, the moved faces' edges having been joined where they came together
    // Where the edges joined at a vertex end apart, within its tolerance only, whether the faces meet isn't known: such a pair is given apart
    private static List<(Face A, Face B)> Pinched(Shape shape, out (Face A, Face B)? joined)
    {
        joined = null;
        var pinched = new List<(Face A, Face B)>();
        var neighbours = new FilletLimits.Neighbours(shape);
        foreach (Edge edge in shape.AllEdges())
        {
            if (neighbours.Faces(edge) is { Count: > 2 } around)
            {
                pinched.AddRange(from i in Enumerable.Range(0, around.Count) from j in Enumerable.Range(i + 1, around.Count - i - 1) select (around[i], around[j]));
            }
        }
        foreach (Vertex vertex in shape.AllVertices())
        {
            var left = new List<Face>(neighbours.Faces(vertex));
            var groups = new List<List<Face>>();
            while (left.Count > 0)
            {
                var group = new List<Face> { left[0] };
                left.RemoveAt(0);
                for (int i = 0; i < group.Count; i++)
                {
                    foreach (Face beside in neighbours.Edges(group[i]).Where(e => e.AllVertices().Any(v => v.IsSame(vertex))).SelectMany(neighbours.Faces))
                    {
                        if (left.FindIndex(f => f.IsSame(beside)) is >= 0 and var at)
                        {
                            group.Add(left[at]);
                            left.RemoveAt(at);
                        }
                    }
                }
                groups.Add(group);
            }
            // Where the faces' edges end at the vertex, by their curves
            Point3D[] Ends(List<Face> group) => [.. group.SelectMany(neighbours.Edges).Where(e => !e.IsDegenerate).SelectMany(e =>
            {
                Exploration.Vertices(e, out Vertex from, out Vertex to);
                var curve = new EdgeCurveAdaptor(e);
                return new[] { (At: from, T: curve.FirstParameter()), (At: to, T: curve.LastParameter()) }.Where(p => p.At.IsSame(vertex)).Select(p => curve.Value(p.T));
            })];
            for (int i = 1; i < groups.Count; i++)
            {
                if (Ends(groups[0]).SelectMany(p => Ends(groups[i]).Select(q => p.DistanceTo(q))).DefaultIfEmpty(0).Min() > Contact)
                {
                    joined ??= (groups[0][0], groups[i][0]);
                }
                else
                {
                    pinched.AddRange(from a in groups[0] from b in groups[i] select (a, b));
                }
            }
        }
        return pinched;
    }

    private static Diagnostic FacesMeet(double distance, string why, IEnumerable<Face> faces) =>
        Diagnostic.Error(OffsetDiagnostics.FacesMeet, $"The faces couldn't be offset by {distance:G6}: {why}.").WithShapes([.. faces.Select(static f => (Shape)f)]);

    private static string Number(double value) => value.ToString("G6", CultureInfo.CurrentCulture);

    // The refusal, naming the face moved and the face reached as they were, the pair that meets first where that is known; and how
    // far the faces can move, where that is proved
    private static Diagnostic Refused(List<(Face A, Face B)> found, Solid moving, Func<Face, Face?> was, Face[] moved, double distance, bool limits)
    {
        (double Least, Face By, Face Reached)? least = !limits ? null : Least(found, moving, was, moved, distance);
        if (least is { } first && first.Least <= Math.Abs(distance) + 1e-6)
        {
            string how = moved.Any(m => m.IsSame(first.Reached)) ? "they meet each other" : $"they reach {OffsetReach.Describe(first.Reached)}, which isn't beside them,";
            Diagnostic error = FacesMeet(distance, $"{how} at {first.Least.ToString("G12", CultureInfo.CurrentCulture)}, so the most that fits is just under that", [first.By, first.Reached]);
            return error.WithValue(DiagnosticValue.Limit, first.Least);
        }
        // Named after a face that moved, where one meets something itself
        (Face a, Face b) = found.OrderByDescending(p => was(p.A) is { } f && moved.Any(m => m.IsSame(f))).First();
        Face by = was(a) ?? a, reached = was(b) ?? b;
        bool itself = moved.Any(m => m.IsSame(by));
        return FacesMeet(distance, by.IsSame(reached) ? $"{(itself ? "a moved face" : "a face beside them")} then meets itself, {OffsetReach.Describe(by)}"
                                                      : $"{(itself ? "a moved face" : "a face beside them")} then meets {OffsetReach.Describe(reached)}", [by, reached]);
    }

    // How far the faces move before the first pair of those found meets, and that pair: the least distance from a moved face to
    // a face reached, or half that to one moved towards it. Everything a move of t adds or takes away lies within t of the
    // moved faces where every face beside one runs straight along its normal, so nothing is met before; and it is met there
    // where the least distance is along the normal. Null where either isn't so, or a distance isn't proved
    private static (double Least, Face By, Face Reached)? Least(List<(Face A, Face B)> found, Solid moving, Func<Face, Face?> was, Face[] moved, double distance)
    {
        var neighbours = new FilletLimits.Neighbours(moving);
        for (int i = 0; i < moved.Length; i++)
        {
            if (!Straight(moved[i], neighbours) || moved.Skip(i + 1).Any(m => SharesVertex(m, moved[i])))
            {
                return null;
            }
        }
        (double Least, Face By, Face Reached)? least = null;
        double lower = double.PositiveInfinity;
        foreach (Face m in moved)
        {
            foreach (Face to in found.SelectMany(p => new[] { was(p.A) ?? p.A, was(p.B) ?? p.B }).Concat(moved).Distinct(ShapeComparer<Face>.Same))
            {
                if (SharesVertex(m, to))
                {
                    continue;
                }
                Result<DistanceResult> between = MeasureOperations.DistanceBetween(m, to);
                if (!between.TryGetValue(out DistanceResult? d) || between.Diagnostics.Length > 0 || !(d.Value > 1e-3))
                {
                    return null;
                }
                bool both = moved.Any(o => o.IsSame(to));
                double at = both ? d.Value / 2 : d.Value;
                lower = Math.Min(lower, at - d.Uncertainty);
                if ((least is not { } l || at < l.Least)
                    && d.Solutions.Any(p => p.PointOnA.DistanceTo(p.PointOnB) <= d.Value + 1e-7 && Along(m, p.PointOnA, p.PointOnB, distance) && (!both || Along(to, p.PointOnB, p.PointOnA, distance))))
                {
                    least = (at, m, to);
                }
            }
        }
        return least is { } first && lower >= first.Least - 1e-6 ? least : null;

        // Whether the way from a point of a face to another is the way the face moves there
        static bool Along(Face face, Point3D from, Point3D to, double distance)
        {
            var way = new Vector3D(from, to);
            return Outward(face, from) is { } n && way.Dot(n) * Math.Sign(distance) >= way.Magnitude * (1 - 1e-10);
        }
    }

    /// <summary>A flat face's normal out of the solid; null for any other face.</summary>
    internal static Vector3D? FlatNormal(Face face) => new FaceSurfaceAdaptor(face).GetType() == SurfaceKind.Plane ? Outward(face, default) : null;

    // A face's normal out of the solid at a point of it, for a plane, cylinder or sphere; null for any other
    internal static Vector3D? Outward(Face face, Point3D at)
    {
        var surface = new FaceSurfaceAdaptor(face);
        Vector3D? normal = null;
        bool direct = true;
        switch (surface.GetType())
        {
            case SurfaceKind.Plane:
                CoordinateSystem plane = surface.Plane().CoordinateSystem;
                return new Vector3D(plane.XDirection.Cross(plane.YDirection)) * (face.Orientation == Orientation.Reversed ? -1 : 1);
            case SurfaceKind.Cylinder:
                var axis = new Vector3D(surface.Cylinder().Axis.Direction);
                var out1 = new Vector3D(surface.Cylinder().Axis.Origin, at);
                normal = out1 - axis * out1.Dot(axis);
                direct = surface.Cylinder().CoordinateSystem.IsRightHanded;
                break;
            case SurfaceKind.Sphere:
                normal = new Vector3D(surface.Sphere().CoordinateSystem.Origin, at);
                direct = surface.Sphere().CoordinateSystem.IsRightHanded;
                break;
        }
        return normal is { } n && n.Magnitude > 1e-9 ? n * ((face.Orientation == Orientation.Reversed) == direct ? -1 : 1) / n.Magnitude : null;
    }

    // Whether every face beside a moved one runs straight along its normals, so that moved it keeps its outline: a plane
    // holding the normals along their edge, or beside a plane a cylinder about one of them
    internal static bool Straight(Face face, FilletLimits.Neighbours neighbours)
    {
        foreach (Edge edge in neighbours.Edges(face))
        {
            if (edge.IsDegenerate)
            {
                continue;
            }
            var curve = new EdgeCurveAdaptor(edge);
            double first = curve.FirstParameter(), last = curve.LastParameter();
            foreach (Face beside in neighbours.Faces(edge))
            {
                if (beside.IsSame(face))
                {
                    continue;
                }
                var surface = new FaceSurfaceAdaptor(beside);
                SurfaceKind kind = surface.GetType();
                foreach (double part in new[] { 0.1, 0.5, 0.8 })
                {
                    if (Outward(face, curve.Value(first + (last - first) * part)) is not { } normal
                        || !(kind == SurfaceKind.Plane && Math.Abs(normal.Dot(Outward(beside, default)!.Value)) < 1e-9
                             || kind == SurfaceKind.Cylinder && new FaceSurfaceAdaptor(face).GetType() == SurfaceKind.Plane
                                && normal.Cross(new Vector3D(surface.Cylinder().Axis.Direction)).Magnitude < 1e-9))
                    {
                        return false;
                    }
                }
            }
        }
        return true;
    }
}
